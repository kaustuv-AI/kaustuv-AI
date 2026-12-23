#!/usr/bin/env python3
"""GPS-DENIED A320 inspection: RRT* path + PD control + photos + on-board YOLO.

Navigation: no GNSS at all. PX4 EKF2 fuses IMU + external vision coming from
nav/vision_bridge.py (VIO, corrected by ArUco floor markers surveyed in the
aircraft frame). The EKF local frame therefore IS the aircraft frame:
    aircraft ENU = (east, north, -down) of PX4's local position.

    take-off (PX4) -> RRT* legs Nose -> Left Wing -> Right Wing -> Tail -> Nose
    -> back to the pad -> land
    at each view-point: hover, 3 photos with the EKF pose of the drone
    after landing (or live with --live): YOLOv8 on every photo, defects placed
    on the aircraft, findings, DOCX/HTML report (aeroinspect)

Usage (simulation):
    NAV=vision HEADLESS=1 PX4_DIR=... ./scripts/run_sim.sh      # terminal 1
    python3 mission/gps_denied_inspection.py                    # terminal 2
On the drone the same program runs on the companion computer
(--connect serial:///dev/ttyTHS1:921600, --camera-device for a real camera).
"""
import argparse
import asyncio
import csv
import json
import math
import os
import sys
import time

import numpy as np

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
sys.path.insert(0, ROOT)
from uavinsp.aircraft import AIRCRAFT_HEADING_DEG  # noqa: E402
from uavinsp.camera_model import euler_from_px4, load_camera  # noqa: E402
from uavinsp.pd_controller import (G, PositionPD, PositionPDGains,  # noqa: E402
                                   heading_to_enu_yaw, to_px4_attitude)
from uavinsp.planner import plan_mission  # noqa: E402
from uavinsp.plotting import plot_all  # noqa: E402
from uavinsp.px4 import Attitude, OffboardError, System  # noqa: E402
from uavinsp.simulate import metrics  # noqa: E402


class State:
    def __init__(self):
        self.ned = self.vned = self.euler = None
        self.t_px4 = None


async def stream_state(drone, st):
    async def pv():
        async for x in drone.telemetry.position_velocity_ned():
            st.ned = (x.position.north_m, x.position.east_m, x.position.down_m)
            st.vned = (x.velocity.north_m_s, x.velocity.east_m_s, x.velocity.down_m_s)

    async def att():
        async for e in drone.telemetry.attitude_euler():
            st.euler = (e.roll_deg, e.pitch_deg, e.yaw_deg)
            st.t_px4 = e.timestamp_us * 1e-6 if e.timestamp_us else time.time()

    await asyncio.gather(pv(), att())


def enu_state(st):
    n, e, d = st.ned
    vn, ve, vd = st.vned
    return np.array([e, n, -d]), np.array([ve, vn, -vd])


async def run(args):
    os.makedirs(args.out, exist_ok=True)
    yaw_enu = heading_to_enu_yaw(args.heading)
    cam_model = load_camera()

    camera = truth = None
    if not args.no_camera:
        try:
            from uavinsp.camera_capture import GzCamera
            camera = GzCamera(args.camera_topic)
            print(f"Camera: {camera.topic}")
        except Exception as e:  # noqa: BLE001
            print(f"[WARN] camera disabled: {e}")
    if not args.no_truth:
        try:
            from uavinsp.gz_truth import GzTruth
            truth = GzTruth()
            print("Simulator ground truth available (used for evaluation only)")
        except Exception as e:  # noqa: BLE001
            print(f"[info] no simulator truth ({e}) - real flight")

    # ---- inspection session (what the app / report reads) ---------------------
    from aeroinspect.session import Session
    nav_desc = dict(mode="GPS-denied: visual-inertial odometry + ArUco fiducials -> PX4 EKF2 external vision",
                    gnss="disabled (EKF2_GPS_CTRL=0, SYS_HAS_GPS=0)", frame="aircraft datum (ENU)")
    session = Session.create(
        aircraft=dict(aircraft_id=args.aircraft_id, registration=args.registration, type="Airbus A320",
                      zone="Full aircraft (Nose, Wings, Tail)", inspector=args.inspector,
                      location=args.location),
        navigation=nav_desc, camera=cam_model.to_dict(), source="drone",
        root=args.sessions)
    print(f"Session {session.id}")

    drone = System()
    await drone.connect(system_address=args.connect)
    print("Waiting for vehicle ...")
    async for s in drone.core.connection_state():
        if s.is_connected:
            break
    print("Waiting for a vision-based local position (no GNSS) ...")
    async for h in drone.telemetry.health():
        if h.is_local_position_ok:
            break
    if not args.no_gps_check:
        try:
            gc = await drone.param.get_param_int("EKF2_GPS_CTRL")
            ev = await drone.param.get_param_int("EKF2_EV_CTRL")
            print(f"  EKF2_GPS_CTRL = {gc} (0 = GNSS not fused), EKF2_EV_CTRL = {ev}")
            if gc != 0:
                raise SystemExit("GNSS fusion is enabled - this mission is for GPS-denied operation")
            nav_desc.update(EKF2_GPS_CTRL=gc, EKF2_EV_CTRL=ev)
        except SystemExit:
            raise
        except Exception as e:  # noqa: BLE001
            print("  (could not read EKF2 params)", e)

    st = State()
    await drone.telemetry.set_rate_position_velocity_ned(50.0)
    await drone.telemetry.set_rate_attitude_euler(50.0)
    stream = asyncio.ensure_future(stream_state(drone, st))
    while st.ned is None or st.t_px4 is None:
        await asyncio.sleep(0.05)
    p0, _ = enu_state(st)
    print(f"  EKF position in the aircraft frame: E {p0[0]:+.2f}  N {p0[1]:+.2f}  U {p0[2]:+.2f}")

    # ---- take-off under our own PD control (offboard) -------------------------
    # PX4's Hold / Takeoff-from-Hold need a *global* position, which does not
    # exist without GNSS. So: offboard on the ground -> arm -> PD climb to the
    # pad hover height. (PX4 Land only needs the local position: used at the end.)
    hover_thr = await drone.param.get_param_float("MPC_THR_HOVER")
    gains = PositionPDGains(wn_xy=args.wn_xy, wn_z=args.wn_z, zeta=args.zeta, ki_xy=args.ki, ki_z=args.ki)
    pd = PositionPD(gains)
    dt = 1.0 / args.rate
    r, p, y = to_px4_attitude(0.0, 0.0, yaw_enu)
    for _ in range(25):
        await drone.offboard.set_attitude(Attitude(r, p, y, 0.0))
        await asyncio.sleep(0.02)
    try:
        await drone.offboard.start()
    except OffboardError as e:
        raise SystemExit(f"offboard start failed: {e}")
    print("Offboard mode (on the ground), arming ...")
    await drone.action.arm()
    ground = p0.copy()
    start = ground + np.array([0.0, 0.0, args.pad_alt])
    t0 = st.t_px4
    climb_t = args.pad_alt / 0.6
    while True:
        t = st.t_px4 - t0
        s_ = min(1.0, t / climb_t)
        p_ref = ground + (start - ground) * (s_ * s_ * (3 - 2 * s_))      # smooth-step climb
        v_ref = (start - ground) * (6 * s_ * (1 - s_) / climb_t)
        pe, ve = enu_state(st)
        c = pd.update(pe, ve, p_ref, v_ref, np.zeros(3), yaw_enu, dt)
        thr = float(np.clip(hover_thr * c["thrust_acc"] / G, 0.05, 0.95))
        r, p, y = to_px4_attitude(c["roll"], c["pitch"], c["yaw"])
        await drone.offboard.set_attitude(Attitude(r, p, y, thr))
        if t > climb_t + 3.0:
            break
        await asyncio.sleep(dt)
    print(f"  climbed to {enu_state(st)[0][2]:.2f} m")

    if args.calib > 0:                          # hover-thrust identification
        thr_hist, t0 = [], st.t_px4
        while st.t_px4 - t0 < args.calib:
            pe, ve = enu_state(st)
            c = pd.update(pe, ve, start, np.zeros(3), np.zeros(3), yaw_enu, dt)
            thr = float(np.clip(hover_thr * c["thrust_acc"] / G, 0.08, 0.95))
            r, p, y = to_px4_attitude(c["roll"], c["pitch"], c["yaw"])
            await drone.offboard.set_attitude(Attitude(r, p, y, thr))
            if st.t_px4 - t0 > args.calib * 0.5:
                thr_hist.append(thr)
            await asyncio.sleep(dt)
        hover_thr = float(np.mean(thr_hist))
        print(f"  hover throttle identified: {hover_thr:.3f}")

    print("Planning RRT* legs in the aircraft frame ...")
    # Plan in a worker thread and keep holding the hover meanwhile: a blocking
    # planner would starve the offboard setpoint stream (PX4 offboard-loss
    # failsafe) and leave the PX4 clock sample stale, so the trajectory would
    # start "late" with the reference already metres ahead of the drone.
    plan_job = asyncio.ensure_future(asyncio.to_thread(
        plan_mission, start, heading_deg=args.heading, safety_margin=args.margin,
        error_budget=args.budget, v_max=args.vmax, max_iter=args.iters, seed=args.seed, dwell=args.dwell))
    while not plan_job.done():
        pe, ve = enu_state(st)
        c = pd.update(pe, ve, start, np.zeros(3), np.zeros(3), yaw_enu, dt)
        thr = float(np.clip(hover_thr * c["thrust_acc"] / G, 0.08, 0.95))
        r, p, y = to_px4_attitude(c["roll"], c["pitch"], c["yaw"])
        await drone.offboard.set_attitude(Attitude(r, p, y, thr))
        await asyncio.sleep(dt)
    plan = plan_job.result()
    tr = plan.trajectory
    print(f"  trajectory {tr.duration:.0f} s, {len(plan.legs)} legs")

    # photo schedule: several shots during each hover
    shots = []
    for k, (name, tp) in enumerate(plan.photo_times):
        for j in range(args.shots):
            shots.append((k, j, name, tp + j * args.shot_gap))

    detector = locator = None
    if args.live:
        from aeroinspect.detector import DefectDetector
        from aeroinspect.localize import DefectLocator
        detector, locator = DefectDetector(conf=args.conf), DefectLocator(cam_model, args.heading)

    def take_photo(fn, pose, truth_pose, name, t):
        path = camera.capture(fn)
        m = session.add_image(path, name=os.path.basename(fn), pose=pose, viewpoint=name, t=t,
                              truth_pose=truth_pose)
        os.remove(path)
        if detector is not None:                 # live on-board analysis
            import cv2
            img = cv2.imread(session.file(m["file"]))
            dets = detector.detect(img)
            for d in dets:
                loc = locator.locate(d["box"], pose)
                where = f"{loc['zone']}, {loc['description']}" if loc else "?"
                print(f"    [YOLO] {d['cls']} {d['conf']:.0%} -> {where}", flush=True)
        return m

    log = {k: [] for k in ("t", "p_ref", "v_ref", "p", "v", "p_est", "euler", "euler_cmd",
                           "thrust", "clearance", "tag", "p_true")}
    shots_done, photo_tasks, results = set(), [], []
    t_prev = st.t_px4                       # start the clock on a fresh telemetry sample
    while st.t_px4 == t_prev:
        await asyncio.sleep(0.005)
    t_start = st.t_px4
    t_last, t, n_slowed = t_start, 0.0, 0
    next_tick = time.time()
    try:
        while True:
            # Reference governor: the trajectory clock runs on PX4 time, but slows
            # down when the tracking error exceeds 1 m and stops at 2 m, so a gust
            # or a navigation reset can never drag the drone off the collision-
            # checked RRT* corridor in a straight line to a far-away reference.
            p_est, v_est = enu_state(st)
            err_track = float(np.linalg.norm(tr.sample(t)[0] - p_est))
            scale = float(np.clip(2.0 - err_track, 0.0, 1.0))
            n_slowed += scale < 1.0
            t += (st.t_px4 - t_last) * scale
            t_last = st.t_px4
            if t > tr.duration + 2.0:
                break
            p_ref, v_ref, a_ref, tag = tr.sample(t)
            v_ref, a_ref = v_ref * scale, a_ref * scale
            cmd = pd.update(p_est, v_est, p_ref, v_ref, a_ref, yaw_enu, dt)
            thr = float(np.clip(hover_thr * cmd["thrust_acc"] / G, 0.08, 0.95))
            r, p, y = to_px4_attitude(cmd["roll"], cmd["pitch"], cmd["yaw"])
            await drone.offboard.set_attitude(Attitude(r, p, y, thr))

            eu = st.euler or (0, 0, 0)
            ts = truth.get() if truth else None
            p_true = ts[1] if ts else np.full(3, np.nan)
            for (k, j, name, tp) in shots:
                if (k, j) not in shots_done and t >= tp:
                    shots_done.add((k, j))
                    vp = dict(plan.viewpoints)[name]
                    pose = dict(p_enu=[float(x) for x in p_est], euler_flu=list(euler_from_px4(*eu)),
                                source="PX4 EKF2 (VIO + ArUco)")
                    tpose = None
                    if ts:
                        from uavinsp.vio import yaw_of
                        R = ts[2]
                        tpose = dict(p_enu=[float(x) for x in ts[1]],
                                     euler_flu=[math.atan2(R[2, 1], R[2, 2]),
                                                -math.asin(max(-1, min(1, R[2, 0]))), yaw_of(R)])
                    res = dict(viewpoint=name, shot=j + 1, t=t, est=[float(x) for x in p_est],
                               err_to_viewpoint_m=float(np.linalg.norm(p_est - vp)),
                               nav_error_m=float(np.linalg.norm(p_est - p_true)) if ts else None,
                               clearance_m=plan.cm.clearance(p_true if ts else p_est))
                    results.append(res)
                    if j == 0:
                        ne = f", navigation error {res['nav_error_m']:.2f} m" if ts else ""
                        print(f"  [{k + 1}] {name}: {res['err_to_viewpoint_m']:.2f} m from view-point{ne}")
                    if camera:
                        fn = os.path.join(args.out, f"_{k + 1:02d}_{name.lower().replace(' ', '_')}_{j + 1}.png")
                        photo_tasks.append(asyncio.ensure_future(
                            asyncio.to_thread(take_photo, fn, pose, tpose, name, t)))

            log["t"].append(t); log["p_ref"].append(p_ref); log["v_ref"].append(v_ref)
            log["p"].append(p_true if ts else p_est); log["v"].append(v_est); log["p_est"].append(p_est)
            log["p_true"].append(p_true)
            log["euler"].append(euler_from_px4(*eu))
            log["euler_cmd"].append((cmd["roll"], cmd["pitch"], cmd["yaw"]))
            log["thrust"].append(thr)
            log["clearance"].append(plan.cm.clearance(p_true if ts else p_est))
            log["tag"].append(tag)
            next_tick += dt
            await asyncio.sleep(max(0.0, next_tick - time.time()))
    finally:
        try:
            await drone.offboard.stop()
        except Exception:  # noqa: BLE001
            pass
        print("Offboard stopped -> PX4 landing")
        await drone.action.land()
        async for in_air in drone.telemetry.in_air():
            if not in_air:
                break
        print("Landed.")
        stream.cancel()

    for task in photo_tasks:
        try:
            await task
        except Exception as e:  # noqa: BLE001
            print("  photo failed:", e)

    # ---- flight metrics --------------------------------------------------------
    L = {k: (np.array(v) if k != "tag" else np.array(v, dtype=object)) for k, v in log.items()}
    L["motors"] = np.zeros((0, 4))
    m = metrics(L, plan, args.margin)
    m.pop("photos", None)
    if truth:
        err = np.linalg.norm(L["p_est"] - L["p_true"], axis=1)
        ok = np.isfinite(err)
        m["nav_error_rms_m"] = float(np.sqrt(np.mean(err[ok] ** 2)))
        m["nav_error_max_m"] = float(np.max(err[ok]))
        m["true_min_clearance_m"] = float(np.min(L["clearance"]))
    m["governor_slowed_samples"] = int(n_slowed)
    m.update(dict(photos=results, hover_thrust_identified=hover_thr, navigation="GPS-denied (VIO + ArUco)",
                  gains=dict(kp=pd.kp.tolist(), kd=pd.kd.tolist())))
    with open(os.path.join(args.out, "metrics.json"), "w") as f:
        json.dump(m, f, indent=2, default=float)
    with open(os.path.join(args.out, "flight_log.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "ref_e", "ref_n", "ref_u", "est_e", "est_n", "est_u", "true_e", "true_n", "true_u",
                    "thrust", "clearance_m", "phase"])
        for i in range(len(L["t"])):
            w.writerow([f"{L['t'][i]:.2f}", *[f"{x:.3f}" for x in L["p_ref"][i]],
                        *[f"{x:.3f}" for x in L["p_est"][i]], *[f"{x:.3f}" for x in L["p_true"][i]],
                        f"{L['thrust'][i]:.3f}", f"{L['clearance'][i]:.2f}", L["tag"][i]])
    for fpath in plot_all(plan, L, m, args.out, title_suffix=" (GPS-denied, Gazebo + PX4)"):
        print("  figure:", os.path.relpath(fpath))

    keys = ("tracking_rms_m", "tracking_max_m", "min_clearance_m", "nav_error_rms_m", "nav_error_max_m",
            "true_min_clearance_m", "flight_time_s", "path_length_m")
    with session.lock:
        session.data["navigation"].update({k: m[k] for k in keys if k in m})
        session.data["navigation"]["required_separation_m"] = args.margin
        session.data["mission"] = dict(planner="RRT* + shortcut + Chaikin", controller="cascaded PD (offboard attitude)",
                                       viewpoints=[n for n, _ in plan.viewpoints], shots_per_viewpoint=args.shots,
                                       flight_results=os.path.relpath(args.out, ROOT))
        session.save()
    print(json.dumps({k: m[k] for k in keys if k in m}, indent=2, default=float))

    # ---- on-board analysis + report -------------------------------------------
    if not args.no_analysis:
        from aeroinspect.pipeline import process_session
        process_session(session, conf=args.conf, heading=args.heading,
                        ground_truth=os.path.join(ROOT, "models", "a320_airliner",
                                                  "seeded_defects_ground_truth.json") if truth else None)
    print(f"Session folder: {session.path}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--connect", default="udp://:14540")
    ap.add_argument("--heading", type=float, default=AIRCRAFT_HEADING_DEG)
    ap.add_argument("--pad-alt", type=float, default=3.0)
    ap.add_argument("--margin", type=float, default=3.0)
    ap.add_argument("--budget", type=float, default=0.5)
    ap.add_argument("--calib", type=float, default=6.0)
    ap.add_argument("--vmax", type=float, default=2.5)
    ap.add_argument("--dwell", type=float, default=5.0)
    ap.add_argument("--shots", type=int, default=3, help="photos per view-point")
    ap.add_argument("--shot-gap", type=float, default=1.2, help="[s] between photos of one hover")
    ap.add_argument("--iters", type=int, default=3000)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--rate", type=float, default=50.0)
    ap.add_argument("--wn-xy", type=float, default=1.2)
    ap.add_argument("--wn-z", type=float, default=1.6)
    ap.add_argument("--zeta", type=float, default=0.9)
    ap.add_argument("--ki", type=float, default=0.0)
    ap.add_argument("--camera-topic", default=None)
    ap.add_argument("--no-camera", action="store_true")
    ap.add_argument("--no-truth", action="store_true")
    ap.add_argument("--no-gps-check", action="store_true")
    ap.add_argument("--live", action="store_true", help="run YOLO on each photo during the flight")
    ap.add_argument("--no-analysis", action="store_true")
    ap.add_argument("--conf", type=float, default=0.40)
    ap.add_argument("--aircraft-id", default="SIM-A320-001")
    ap.add_argument("--registration", default="VT-SIM")
    ap.add_argument("--inspector", default="")
    ap.add_argument("--location", default="Hangar bay 1 (GPS-denied)")
    ap.add_argument("--sessions", default=os.path.join(ROOT, "sessions"))
    ap.add_argument("--out", default=os.path.join(ROOT, "results_gps_denied"))
    asyncio.run(run(ap.parse_args()))


if __name__ == "__main__":
    main()
