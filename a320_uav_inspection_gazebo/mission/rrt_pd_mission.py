#!/usr/bin/env python3
"""RRT* path + PD position control of the PX4 drone in Gazebo (offboard).

    take-off (PX4) -> RRT* legs: Nose -> Left Wing -> Right Wing -> Tail -> Nose
    -> back over the pad -> land (PX4)

Control architecture in this program (runs at 50 Hz, like a companion computer):
    reference p_ref, v_ref, a_ref  <- RRT* + smoothing + time-parametrisation
    state p, v                     <- PX4 EKF2 (GPS + IMU + baro), local NED -> aircraft ENU
    PD position law                -> desired roll, pitch, yaw, thrust
    MAVLink SET_ATTITUDE_TARGET    -> PX4 attitude/rate loops stabilise the airframe
In the pure-Python simulator (sim/run_python_sim.py) the inner attitude loop is
our own PD law as well; on a real flight controller the inner loop stays in the
autopilot.

The local NED frame of PX4 is tied to the aircraft frame through GPS: the EKF
origin's latitude/longitude/altitude is converted into the aircraft ENU frame.

Usage (Gazebo + PX4 running, see scripts/run_sim.sh):
    python3 mission/rrt_pd_mission.py --out results_gazebo_rrt_pd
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
from uavinsp.aircraft import AIRCRAFT_HEADING_DEG, AIRCRAFT_LAT, AIRCRAFT_LON  # noqa: E402
from uavinsp.geo import geodetic_to_enu  # noqa: E402
from uavinsp.pd_controller import (G, PositionPD, PositionPDGains,  # noqa: E402
                                   heading_to_enu_yaw, to_px4_attitude)
from uavinsp.planner import plan_mission  # noqa: E402
from uavinsp.plotting import plot_all  # noqa: E402
from uavinsp.px4 import Attitude, OffboardError, System  # noqa: E402
from uavinsp.simulate import metrics  # noqa: E402


class State:
    def __init__(self):
        self.ned = None
        self.vned = None
        self.euler = None
        self.gps = None
        self.t = 0.0
        self.t_px4 = None          # autopilot clock [s] (= simulation time in SITL lockstep)


async def stream_state(drone, st):
    async def pv():
        async for x in drone.telemetry.position_velocity_ned():
            st.ned = (x.position.north_m, x.position.east_m, x.position.down_m)
            st.vned = (x.velocity.north_m_s, x.velocity.east_m_s, x.velocity.down_m_s)
            st.t = time.time()

    async def att():
        async for e in drone.telemetry.attitude_euler():
            st.euler = (e.roll_deg, e.pitch_deg, e.yaw_deg)
            # autopilot time; fall back to wall clock if the field is not filled
            st.t_px4 = e.timestamp_us * 1e-6 if e.timestamp_us else time.time()

    async def gps():
        async for p in drone.telemetry.position():
            st.gps = (p.latitude_deg, p.longitude_deg, p.absolute_altitude_m)

    await asyncio.gather(pv(), att(), gps())


async def run(args):
    os.makedirs(args.out, exist_ok=True)
    yaw_enu = heading_to_enu_yaw(args.heading)

    camera = None
    if not args.no_camera:
        try:
            from uavinsp.camera_capture import GzCamera
            camera = GzCamera(args.camera_topic)
            print(f"Camera: {camera.topic}")
        except Exception as e:  # noqa: BLE001
            print(f"[WARN] camera disabled: {e}")

    drone = System()
    await drone.connect(system_address=args.connect)
    print("Waiting for vehicle ...")
    async for s in drone.core.connection_state():
        if s.is_connected:
            break
    async for h in drone.telemetry.health():
        if h.is_global_position_ok and h.is_home_position_ok and h.is_local_position_ok:
            break
    async for home in drone.telemetry.home():
        break
    origin = await drone.telemetry.get_gps_global_origin()
    ground_amsl = home.absolute_altitude_m
    # EKF origin expressed in the aircraft ENU frame (the GPS link between frames)
    oE, oN, _ = geodetic_to_enu(origin.latitude_deg, origin.longitude_deg, 0.0, args.lat, args.lon, 0.0)
    oU = origin.altitude_m - ground_amsl
    print(f"  EKF origin in aircraft frame: E {oE:+.2f} m, N {oN:+.2f} m, U {oU:+.2f} m")

    st = State()
    await drone.telemetry.set_rate_position_velocity_ned(50.0)
    await drone.telemetry.set_rate_attitude_euler(50.0)
    stream = asyncio.ensure_future(stream_state(drone, st))
    while st.ned is None or st.t_px4 is None:
        await asyncio.sleep(0.05)

    def enu_state():
        n, e, d = st.ned
        vn, ve, vd = st.vned
        return np.array([e + oE, n + oN, -d + oU]), np.array([ve, vn, -vd])

    # ---- take-off with PX4 -------------------------------------------------------
    hover_thr = await drone.param.get_param_float("MPC_THR_HOVER")
    await drone.action.set_takeoff_altitude(args.pad_alt)
    print(f"Arming, take-off to {args.pad_alt} m (MPC_THR_HOVER = {hover_thr:.2f})")
    await drone.action.arm()
    await drone.action.takeoff()
    while enu_state()[0][2] < args.pad_alt - 0.3:
        await asyncio.sleep(0.1)
    await asyncio.sleep(3.0)

    # ---- plan from where the drone actually is ----------------------------------
    p0, _ = enu_state()
    start = np.array([p0[0], p0[1], args.pad_alt])
    print("Planning RRT* legs ...")
    plan = plan_mission(start, heading_deg=args.heading, safety_margin=args.margin,
                        error_budget=args.budget, v_max=args.vmax,
                        max_iter=args.iters, seed=args.seed, dwell=args.dwell)
    tr = plan.trajectory
    print(f"  trajectory {tr.duration:.0f} s, {len(plan.legs)} legs")

    # ---- offboard PD control -----------------------------------------------------
    gains = PositionPDGains(wn_xy=args.wn_xy, wn_z=args.wn_z, zeta=args.zeta, ki_xy=args.ki, ki_z=args.ki)
    pd = PositionPD(gains)
    r, p, y = to_px4_attitude(0.0, 0.0, yaw_enu)
    for _ in range(20):
        await drone.offboard.set_attitude(Attitude(r, p, y, hover_thr))
        await asyncio.sleep(0.02)
    try:
        await drone.offboard.start()
    except OffboardError as e:
        print("offboard start failed:", e)
        await drone.action.land()
        return
    print("Offboard PD control started")
    dt = 1.0 / args.rate

    # ---- hover-thrust identification (gravity feed-forward) ----------------------
    # With a pure PD law the steady-state hover command equals the true hover
    # throttle: thr_ss = thr_hover_true. Hold the start point for a few seconds,
    # average the commanded throttle, and use it as the feed-forward from now on.
    if args.calib > 0:
        thr_hist, t0 = [], st.t_px4
        while st.t_px4 - t0 < args.calib:
            p_est, v_est = enu_state()
            c = pd.update(p_est, v_est, start, np.zeros(3), np.zeros(3), yaw_enu, dt)
            thr = float(np.clip(hover_thr * c["thrust_acc"] / G, 0.08, 0.95))
            r, p, y = to_px4_attitude(c["roll"], c["pitch"], c["yaw"])
            await drone.offboard.set_attitude(Attitude(r, p, y, thr))
            if st.t_px4 - t0 > args.calib * 0.5:
                thr_hist.append(thr)
            await asyncio.sleep(dt)
        new_hover = float(np.mean(thr_hist))
        print(f"  hover throttle identified: {new_hover:.3f} (PX4 default {hover_thr:.3f})")
        hover_thr = new_hover

    log = {k: [] for k in ("t", "p_ref", "v_ref", "p", "v", "p_est", "euler", "euler_cmd",
                           "thrust", "clearance", "tag", "lat", "lon", "alt")}
    photos_done, photo_tasks, results = set(), [], []
    t_start = st.t_px4                     # reference runs on the autopilot clock
    next_tick = time.time()
    try:
        while True:
            t = st.t_px4 - t_start
            if t > tr.duration + 2.0:
                break
            p_ref, v_ref, a_ref, tag = tr.sample(t)
            p_est, v_est = enu_state()
            cmd = pd.update(p_est, v_est, p_ref, v_ref, a_ref, yaw_enu, dt)
            thr = float(np.clip(hover_thr * cmd["thrust_acc"] / G, 0.08, 0.95))
            r, p, y = to_px4_attitude(cmd["roll"], cmd["pitch"], cmd["yaw"])
            await drone.offboard.set_attitude(Attitude(r, p, y, thr))

            # photo at the planned instant of each hover (in a thread: never block control)
            for k, (name, tp) in enumerate(plan.photo_times):
                if k not in photos_done and t >= tp:
                    photos_done.add(k)
                    vp = dict(plan.viewpoints)[name]
                    res = dict(index=k + 1, name=name, t=t, e=p_est[0], n=p_est[1], u=p_est[2],
                               err_m=float(np.linalg.norm(p_est - vp)),
                               horiz_err_m=float(np.linalg.norm(p_est[:2] - vp[:2])),
                               clearance_m=plan.cm.clearance(p_est), image="")
                    results.append(res)
                    print(f"  [{k + 1}] {name}: position error {res['err_m']:.2f} m, "
                          f"clearance {res['clearance_m']:.2f} m")
                    if camera:
                        fn = os.path.join(args.out, "images", f"{k + 1:02d}_{name.lower().replace(' ', '_')}.png")
                        photo_tasks.append((res, asyncio.ensure_future(asyncio.to_thread(camera.capture, fn))))

            eu = st.euler or (0, 0, 0)
            log["t"].append(t); log["p_ref"].append(p_ref); log["v_ref"].append(v_ref)
            log["p"].append(p_est); log["v"].append(v_est); log["p_est"].append(p_est)
            log["euler"].append((math.radians(eu[0]), -math.radians(eu[1]), math.radians(90 - eu[2])))
            log["euler_cmd"].append((cmd["roll"], cmd["pitch"], cmd["yaw"]))
            log["thrust"].append(thr); log["clearance"].append(plan.cm.clearance(p_est)); log["tag"].append(tag)
            g = st.gps or (math.nan, math.nan, math.nan)
            log["lat"].append(g[0]); log["lon"].append(g[1]); log["alt"].append(g[2])

            next_tick += dt
            await asyncio.sleep(max(0.0, next_tick - time.time()))
    except Exception as e:
        print(f"[FAILSAFE] {e!r}: switching to PX4 hold + return")
        raise
    finally:
        try:
            await drone.offboard.stop()
        except Exception:  # noqa: BLE001
            pass
        print("Offboard stopped -> PX4 landing over the pad")
        await drone.action.land()
        async for in_air in drone.telemetry.in_air():
            if not in_air:
                break
        print("Landed.")
        stream.cancel()

    for res, task in photo_tasks:
        try:
            res["image"] = os.path.relpath(await task, args.out)
        except Exception as e:  # noqa: BLE001
            print("  photo failed:", e)

    L = {k: (np.array(v) if k != "tag" else np.array(v, dtype=object)) for k, v in log.items()}
    L["motors"] = np.zeros((0, 4))
    m = metrics(L, plan, args.margin)
    m.pop("photos")
    m.update(dict(photos=results, hover_thrust_identified=hover_thr, ekf_origin_enu=[oE, oN, oU],
                  gains=dict(kp=pd.kp.tolist(), kd=pd.kd.tolist(), ki=pd.ki.tolist())))
    with open(os.path.join(args.out, "metrics.json"), "w") as f:
        json.dump(m, f, indent=2, default=float)
    with open(os.path.join(args.out, "flight_log.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "ref_e", "ref_n", "ref_u", "e", "n", "u", "lat", "lon", "alt_amsl",
                    "roll_cmd_deg", "pitch_cmd_deg", "thrust", "clearance_m", "phase"])
        for i in range(len(L["t"])):
            w.writerow([f"{L['t'][i]:.2f}", *[f"{x:.3f}" for x in L["p_ref"][i]], *[f"{x:.3f}" for x in L["p"][i]],
                        f"{L['lat'][i]:.8f}", f"{L['lon'][i]:.8f}", f"{L['alt'][i]:.2f}",
                        f"{math.degrees(L['euler_cmd'][i][0]):.2f}", f"{math.degrees(L['euler_cmd'][i][1]):.2f}",
                        f"{L['thrust'][i]:.3f}", f"{L['clearance'][i]:.2f}", L["tag"][i]])
    for fpath in plot_all(plan, L, m, args.out, title_suffix=" (Gazebo + PX4)"):
        print("  figure:", os.path.relpath(fpath))
    print(json.dumps({k: v for k, v in m.items() if k not in ("photos", "gains")}, indent=2, default=float))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--connect", default="udp://:14540")
    ap.add_argument("--lat", type=float, default=AIRCRAFT_LAT)
    ap.add_argument("--lon", type=float, default=AIRCRAFT_LON)
    ap.add_argument("--heading", type=float, default=AIRCRAFT_HEADING_DEG)
    ap.add_argument("--pad-alt", type=float, default=3.0)
    ap.add_argument("--margin", type=float, default=3.0, help="required distance to the aircraft [m]")
    ap.add_argument("--budget", type=float, default=0.5, help="tracking/navigation error budget [m]")
    ap.add_argument("--calib", type=float, default=6.0, help="hover-thrust identification time [s], 0 = off")
    ap.add_argument("--vmax", type=float, default=2.5)
    ap.add_argument("--dwell", type=float, default=4.0)
    ap.add_argument("--iters", type=int, default=3000)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--rate", type=float, default=50.0, help="control loop rate [Hz]")
    ap.add_argument("--wn-xy", type=float, default=1.2)
    ap.add_argument("--wn-z", type=float, default=1.6)
    ap.add_argument("--zeta", type=float, default=0.9)
    ap.add_argument("--ki", type=float, default=0.0, help="integral gain (0 = pure PD)")
    ap.add_argument("--camera-topic", default=None)
    ap.add_argument("--no-camera", action="store_true")
    ap.add_argument("--out", default=os.path.join(ROOT, "results_gazebo_rrt_pd"))
    asyncio.run(run(ap.parse_args()))


if __name__ == "__main__":
    main()
