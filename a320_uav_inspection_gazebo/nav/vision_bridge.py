#!/usr/bin/env python3
"""GPS-denied pose bridge: VIO + ArUco fixes  ->  MAVLink ODOMETRY  ->  PX4 EKF2.

Runs on the companion computer (Jetson / Raspberry Pi) next to the flight
controller - and, unchanged, in the Gazebo simulation:

                 VIO pose (drifts)            ArUco fix (absolute, aircraft frame)
                        \\                          /
                         -> FiducialCorrector (aircraft <- VIO transform)
                                        |
                         MAVLink ODOMETRY 30 Hz (NED/FRD) -> PX4 EKF2 (EKF2_EV_CTRL=15,
                                                                      EKF2_GPS_CTRL=0)

Sources
  --source gz        simulation: true pose from Gazebo + VIO error model (drift)
  --source udp-json  field: your VIO driver (RealSense/ZED/VOXL/OpenVINS/ORB-SLAM3 ...)
                     sends {"p":[x,y,z], "q":[w,x,y,z], "v":[vx,vy,vz]} (ENU / body FLU,
                     VIO frame) as UDP JSON to --vio-port
Fixes
  --fix aruco        detect surveyed floor markers in the nadir camera (real code path;
                     in simulation the Gazebo camera images are used)
  --fix sim          simulation shortcut: truth + 3 cm noise whenever a marker is in view
  --fix none         pure VIO (shows the drift - do not fly like this near an aircraft)

Examples
  python3 nav/vision_bridge.py --source gz --fix aruco                       # SITL
  python3 nav/vision_bridge.py --source udp-json --fix aruco \\
         --camera 0 --fc /dev/ttyTHS1,921600                                  # real drone
"""
import argparse
import csv
import json
import math
import os
import socket
import sys
import threading
import time

import numpy as np

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
sys.path.insert(0, ROOT)
from uavinsp.camera_model import load_camera  # noqa: E402
from uavinsp.surface_model import AircraftSurface  # noqa: E402
from uavinsp.vio import (FiducialCorrector, OdometrySender, VioErrorModel,  # noqa: E402
                         default_fiducials, fiducials_in_view, quat_to_rot, yaw_of)


def euler_rp(R):
    """roll, pitch (FLU, ZYX) of a body->world rotation."""
    return math.atan2(R[2, 1], R[2, 2]), -math.asin(max(-1.0, min(1.0, R[2, 0])))


class ArucoFixer(threading.Thread):
    """Background thread: newest camera frame -> ArUco pose fix."""

    def __init__(self, localizer, grab, attitude):
        super().__init__(daemon=True)
        self.loc, self.grab, self.attitude = localizer, grab, attitude
        self.latest = None            # (time, fix dict)
        self.frames = self.hits = 0
        self.debug = None

    def run(self):
        while True:
            img = self.grab()
            if img is None:
                time.sleep(0.02)
                continue
            self.frames += 1
            rp = self.attitude()
            fix = self.loc.locate(img, roll_pitch=rp)
            if fix is not None and fix["reproj_px"] < 2.0:
                self.hits += 1
                self.latest = (time.time(), fix)
                if self.debug is not None:
                    self.debug(img, fix)


def gz_camera_grabber(topic):
    """Returns grab() giving each new nadir camera frame from Gazebo (BGR)."""
    from gz.transport13 import Node
    from gz.msgs10.image_pb2 import Image
    node = Node()
    state = {"img": None, "n": 0, "taken": 0}
    lock = threading.Lock()

    def cb(m):
        a = np.frombuffer(m.data, np.uint8)
        ch = len(a) // (m.width * m.height)
        img = a.reshape(m.height, m.width, ch)[:, :, :3][:, :, ::-1].copy()   # RGB -> BGR
        with lock:
            state["img"], state["n"] = img, state["n"] + 1

    if not node.subscribe(Image, topic, cb):
        raise RuntimeError(f"cannot subscribe {topic}")

    def grab():
        with lock:
            if state["n"] == state["taken"]:
                return None
            state["taken"] = state["n"]
            return state["img"]
    grab.node = node                  # keep the node alive
    return grab


def cv_camera_grabber(index):
    import cv2
    cap = cv2.VideoCapture(int(index) if str(index).isdigit() else index)

    def grab():
        ok, img = cap.read()
        return img if ok else None
    return grab


class UdpJsonVio(threading.Thread):
    """Field VIO input: JSON datagrams {"p":[..], "q":[w,x,y,z], "v":[..]} in ENU/FLU."""

    def __init__(self, port):
        super().__init__(daemon=True)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("0.0.0.0", port))
        self.sample = None

    def run(self):
        while True:
            data, _ = self.sock.recvfrom(4096)
            try:
                d = json.loads(data)
                self.sample = (time.time(), np.array(d["p"], float), quat_to_rot(*d["q"]),
                               np.array(d.get("v", [0, 0, 0]), float))
            except (ValueError, KeyError):
                continue


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--source", choices=["gz", "udp-json"], default="gz")
    ap.add_argument("--fix", choices=["aruco", "sim", "none"], default="aruco")
    ap.add_argument("--fc", default="udpout:127.0.0.1:14280",
                    help="flight controller link (SITL: udpout:127.0.0.1:14280; Jetson UART: /dev/ttyTHS1,921600)")
    ap.add_argument("--rate", type=float, default=30.0)
    ap.add_argument("--drift", type=float, default=1.0, help="[sim] VIO drift, %% of distance flown")
    ap.add_argument("--camera-topic", default="/inspection_camera", help="[sim] Gazebo nadir camera topic")
    ap.add_argument("--camera", default="0", help="[field] OpenCV camera index / device / GStreamer pipeline")
    ap.add_argument("--vio-port", type=int, default=5800, help="[field] UDP port of the VIO JSON stream")
    ap.add_argument("--start-pose", default=None,
                    help="e,n,yaw_deg[,u] of the drone standing on the pad (aircraft frame, yaw ENU, deg)")
    ap.add_argument("--corner-offset-px", type=float, default=None,
                    help="ArUco corner edge bias [px] (default: 1.4 in Gazebo, 0 on a real camera)")
    ap.add_argument("--camera-config", default=None, help="camera model JSON (default config/camera.json)")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--log", default=os.path.join(ROOT, "results_gps_denied", "vision_bridge_log.csv"))
    a = ap.parse_args()

    cam = load_camera(a.camera_config)
    fids = default_fiducials()
    surf = AircraftSurface()
    sender = OdometrySender(a.fc)
    corr = FiducialCorrector(tau=1.0)
    vio_model = VioErrorModel(drift_pct=a.drift, seed=a.seed)

    truth = None
    if a.source == "gz":
        from uavinsp.gz_truth import GzTruth
        truth = GzTruth()
        t_wait = time.time()
        while True:                    # PX4 spawns the drone model: can take minutes on a slow PC
            try:
                truth.wait(timeout=10.0)
                break
            except TimeoutError:
                print(f"[bridge] waiting for the drone model in Gazebo ({truth.topic}), "
                      f"{time.time() - t_wait:.0f} s ...", flush=True)
        print(f"[bridge] Gazebo truth on {truth.topic} (simulated VIO, drift {a.drift}% of distance)")
    else:
        vio_in = UdpJsonVio(a.vio_port)
        vio_in.start()
        print(f"[bridge] waiting for VIO JSON on udp:{a.vio_port}")

    state = {"R": np.eye(3)}           # latest VIO attitude (for the ArUco roll/pitch prior)
    fixer = None
    if a.fix == "aruco":
        from uavinsp.aruco_localizer import ArucoLocalizer
        grab = gz_camera_grabber(a.camera_topic) if a.source == "gz" else cv_camera_grabber(a.camera)
        off = a.corner_offset_px if a.corner_offset_px is not None else (1.4 if a.source == "gz" else 0.0)
        fixer = ArucoFixer(ArucoLocalizer(cam, fids, corner_offset_px=off), grab, lambda: euler_rp(state["R"]))
        fixer.start()

    os.makedirs(os.path.dirname(os.path.abspath(a.log)), exist_ok=True)
    if fixer is not None and truth is not None:
        # simulation: log every ArUco fix against the true pose (localiser check)
        fx_log = csv.writer(open(os.path.splitext(a.log)[0] + "_aruco.csv", "w", newline=""))
        fx_log.writerow(["t", "ids", "reproj_px", "fix_e", "fix_n", "fix_u", "fix_yaw_deg",
                         "true_e", "true_n", "true_u", "true_yaw_deg"])
        saved = [0]

        def debug(img, fx):
            s_ = truth.get()
            fx_log.writerow([f"{time.time():.2f}", " ".join(map(str, fx["ids"])), f"{fx['reproj_px']:.2f}",
                             *[f"{v:.3f}" for v in fx["p_enu"]], f"{math.degrees(fx['yaw']):.2f}",
                             *[f"{v:.3f}" for v in s_[1]], f"{math.degrees(yaw_of(s_[2])):.2f}"])
            if saved[0] < 6:
                import cv2
                cv2.imwrite(os.path.splitext(a.log)[0] + f"_aruco_{saved[0]}.jpg", img)
                saved[0] += 1
        fixer.debug = debug
    logf = open(a.log, "w", newline="")
    log = csv.writer(logf)
    log.writerow(["t", "true_e", "true_n", "true_u", "est_e", "est_n", "est_u",
                  "vio_e", "vio_n", "vio_u", "fix", "true_yaw_deg", "est_yaw_deg"])
    dt = 1.0 / a.rate
    t0 = time.time()
    next_t = t0
    last_fix_used = 0.0
    first_fix = True
    n_sent = 0
    while True:
        now = time.time()
        if a.source == "gz":
            s = truth.get()
            p_true, R_true, v_body = s[1], s[2], s[3]
            p_vio, R_vio, v_vio = vio_model.step(p_true, R_true, v_body)
        else:
            s = vio_in.sample
            if s is None:
                time.sleep(0.05)
                continue
            p_true = R_true = None
            _, p_vio, R_vio, v_vio = s
        state["R"] = R_vio if R_true is None else R_true   # IMU-quality roll/pitch

        fix_flag = 0
        if a.fix == "sim" and truth is not None:
            if fiducials_in_view(p_true, fids, aircraft_sdf=surf.sdf) and now - last_fix_used > 0.2:
                pf = p_true + np.random.normal(0, 0.03, 3)
                corr.fix(p_vio, R_vio, pf, yaw_of(R_true) + np.random.normal(0, 0.005), 0.2, first_fix)
                first_fix, last_fix_used, fix_flag = False, now, 1
        elif fixer is not None and fixer.latest is not None and fixer.latest[0] > last_fix_used:
            tf, fx = fixer.latest
            if now - tf < 0.5:
                if corr.fix(p_vio, R_vio, fx["p_enu"], fx["yaw"], 0.2, first_fix):
                    first_fix, fix_flag = False, 1
                else:
                    fix_flag = -1                # rejected by the outlier gate
            last_fix_used = tf

        if first_fix:
            if a.start_pose and now - t0 > 4.0:      # let the drone settle on the pad first
                # no marker fixes: align once with the surveyed pad position/heading
                vals = [float(x) for x in a.start_pose.split(",")]
                e, n, yaw = vals[:3]
                u = vals[3] if len(vals) > 3 else 0.0     # VIO reference height above the pad
                corr.fix(p_vio, R_vio, np.array([e, n, u]), math.radians(yaw), dt, first=True)
                first_fix = False
            else:
                # VIO frame not yet tied to the aircraft frame: send nothing, so PX4
                # refuses to arm (no local position) until the pad marker is seen
                if now - t0 > 5 and int(now - t0) % 5 == 0 and n_sent == 0:
                    print("[bridge] waiting for the first ArUco fix (is the pad marker in view?)", flush=True)
                next_t += dt
                time.sleep(max(0.0, next_t - time.time()))
                continue
        p_est, R_est = corr.apply(p_vio, R_vio)
        quality = 100 if (now - last_fix_used) < 5.0 or a.fix == "none" else 60
        sender.send(now, p_est, R_est, v_vio, pos_sigma=0.05 if quality == 100 else 0.15,
                    reset=corr.reset, quality=quality)
        corr.reset = False                      # one reset-counter step per frame jump
        n_sent += 1
        if p_true is not None:
            log.writerow([f"{now - t0:.3f}", *[f"{x:.3f}" for x in p_true], *[f"{x:.3f}" for x in p_est],
                          *[f"{x:.3f}" for x in p_vio], fix_flag,
                          f"{math.degrees(yaw_of(R_true)):.2f}", f"{math.degrees(yaw_of(R_est)):.2f}"])
        if n_sent % int(10 * a.rate) == 0:
            logf.flush()
            msg = f"[bridge] sent {n_sent}  fixes {corr.n_fixes} (rejected {corr.n_rejected})"
            if fixer:
                msg += f"  aruco frames {fixer.frames} hits {fixer.hits}"
            if p_true is not None:
                msg += (f"  |err| {np.linalg.norm(p_est - p_true):.2f} m"
                        f"  (raw VIO {np.linalg.norm(p_vio - p_true):.2f} m, flown {vio_model.distance:.0f} m)")
            print(msg, flush=True)
        next_t += dt
        time.sleep(max(0.0, next_t - time.time()))


if __name__ == "__main__":
    main()
