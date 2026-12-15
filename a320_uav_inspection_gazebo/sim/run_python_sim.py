#!/usr/bin/env python3
"""RRT* path planning + cascaded PD control around an A320 - pure Python
simulation (no PX4 / Gazebo needed).

    python3 sim/run_python_sim.py                     # RTK GNSS, wind, pure PD
    python3 sim/run_python_sim.py --gnss gnss         # standard GPS
    python3 sim/run_python_sim.py --compare           # scenario comparison table/figure
    python3 sim/run_python_sim.py --animate           # also make an mp4 animation

Outputs go to results_python_sim/ (figures, metrics.json, CSV logs,
mission_waypoints_gps.csv = the planned path as GPS way-points).
"""
import argparse
import csv
import json
import os
import sys
import time

import numpy as np

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
sys.path.insert(0, ROOT)
from uavinsp.aircraft import (AIRCRAFT_HEADING_DEG, AIRCRAFT_LAT, AIRCRAFT_LON,  # noqa: E402
                              PAD_EN, PAD_HOVER_AGL)
from uavinsp.geo import enu_to_geodetic  # noqa: E402
from uavinsp.pd_controller import PositionPDGains, heading_to_enu_yaw  # noqa: E402
from uavinsp.planner import plan_mission  # noqa: E402
from uavinsp.plotting import plot_all, plot_comparison  # noqa: E402
from uavinsp.simulate import metrics, simulate  # noqa: E402


def save_logs(plan, log, m, out, lat0, lon0):
    with open(os.path.join(out, "metrics.json"), "w") as f:
        json.dump(m, f, indent=2)
    with open(os.path.join(out, "flight_log.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "ref_e", "ref_n", "ref_u", "e", "n", "u", "est_e", "est_n", "est_u",
                    "roll_cmd_deg", "pitch_cmd_deg", "roll_deg", "pitch_deg", "clearance_m", "phase"])
        for i in range(len(log["t"])):
            w.writerow([f"{log['t'][i]:.2f}", *[f"{x:.3f}" for x in log["p_ref"][i]],
                        *[f"{x:.3f}" for x in log["p"][i]], *[f"{x:.3f}" for x in log["p_est"][i]],
                        *[f"{np.degrees(x):.2f}" for x in log["euler_cmd"][i][:2]],
                        *[f"{np.degrees(x):.2f}" for x in log["euler"][i][:2]],
                        f"{log['clearance'][i]:.2f}", log["tag"][i]])
    with open(os.path.join(out, "mission_waypoints_gps.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["leg", "target", "wp", "east_m", "north_m", "up_m", "lat", "lon", "alt_agl_m"])
        for k, leg in enumerate(plan.legs, 1):
            for j, p in enumerate(leg.smooth_path[::4] if len(leg.smooth_path) > 8 else leg.smooth_path):
                lat, lon, _ = enu_to_geodetic(p[0], p[1], 0, lat0, lon0, 0)
                w.writerow([k, leg.name, j, f"{p[0]:.2f}", f"{p[1]:.2f}", f"{p[2]:.2f}",
                            f"{lat:.8f}", f"{lon:.8f}", f"{p[2]:.2f}"])


def animate(plan, log, path, speedup=4, fps=12):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.animation import FFMpegWriter
    from uavinsp.plotting import draw_aircraft_top
    t = log["t"]
    step = max(1, int(round(speedup / fps / (t[1] - t[0]))))
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(14, 6.5), gridspec_kw=dict(width_ratios=[1, 1.25]))
    draw_aircraft_top(a1, plan.cm)
    a1.plot(*log["p_ref"][:, :2].T, color="crimson", lw=1, alpha=0.6)
    for name, p in plan.viewpoints:
        a1.plot(*p[:2], "o", color="limegreen", mec="k")
        a1.annotate(name, p[:2], xytext=(5, 5), textcoords="offset points", fontsize=8)
    a1.set_aspect("equal"); a1.set_xlim(-30, 30); a1.set_ylim(-40, 28); a1.grid(alpha=0.3)
    a1.set_title("Top view"); a1.set_xlabel("East (m)"); a1.set_ylabel("North (m)")
    trail, = a1.plot([], [], color="royalblue", lw=1.5)
    dot, = a1.plot([], [], "o", color="royalblue", ms=9, mec="k")
    a2.plot(t, log["clearance"], color="purple", lw=0.8, alpha=0.3)
    a2.axhline(plan.cm.margin, color="red", ls="--")
    cl, = a2.plot([], [], color="purple", lw=1.5)
    err = np.linalg.norm(log["p"] - log["p_ref"], axis=1)
    a2b = a2.twinx()
    er, = a2b.plot([], [], color="k", lw=1)
    a2.set_xlim(0, t[-1]); a2.set_ylim(0, 15); a2b.set_ylim(0, max(1.5, err.max() * 1.2))
    a2.set_xlabel("time (s)"); a2.set_ylabel("clearance to aircraft (m)", color="purple")
    a2b.set_ylabel("PD tracking error (m)")
    txt = a2.set_title("")
    writer = FFMpegWriter(fps=fps, bitrate=1800)
    with writer.saving(fig, path, dpi=90):
        for i in range(0, len(t), step):
            trail.set_data(log["p"][:i + 1, 0], log["p"][:i + 1, 1])
            dot.set_data([log["p"][i, 0]], [log["p"][i, 1]])
            cl.set_data(t[:i + 1], log["clearance"][:i + 1])
            er.set_data(t[:i + 1], err[:i + 1])
            txt.set_text(f"t = {t[i]:5.1f} s   phase: {log['tag'][i]}   altitude {log['p'][i, 2]:4.1f} m")
            writer.grab_frame()
    plt.close(fig)
    return path


def run_one(args, gnss, ki, wind_mean, label="", verbose=True):
    gains = PositionPDGains(ki_xy=ki, ki_z=ki)
    yaw = heading_to_enu_yaw(args.heading)
    log = simulate(PLAN, yaw, pos_gains=gains, gnss=gnss, wind_mean=wind_mean,
                   wind_sigma=args.gust if any(wind_mean) else 0.0, seed=args.seed)
    m = metrics(log, PLAN, args.margin)
    m.update(dict(gnss=gnss, ki=ki, wind_mean=list(wind_mean), label=label))
    if verbose:
        print(f"  {label:<28} tracking RMS {m['tracking_rms_m']:.2f} m | hover RMS {m['hover_rms_m']:.2f} m"
              f" | min clearance {m['min_clearance_m']:.2f} m"
              f" {'VIOLATED' if m['min_clearance_m'] < args.margin else 'ok'}")
    return log, m


def main():
    global PLAN
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--gnss", default="rtk", choices=["rtk", "gnss", "none"])
    ap.add_argument("--ki", type=float, default=0.0, help="integral gain (0 = pure PD)")
    ap.add_argument("--wind", type=float, nargs=2, default=[2.0, 1.0], help="mean wind E N [m/s]")
    ap.add_argument("--gust", type=float, default=0.8, help="gust std-dev [m/s]")
    ap.add_argument("--heading", type=float, default=AIRCRAFT_HEADING_DEG)
    ap.add_argument("--margin", type=float, default=3.0, help="required distance to the aircraft [m]")
    ap.add_argument("--budget", type=float, default=0.5, help="tracking/navigation error budget [m]")
    ap.add_argument("--vmax", type=float, default=3.0)
    ap.add_argument("--iters", type=int, default=3000, help="RRT* iterations per leg")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--compare", action="store_true", help="run the scenario comparison")
    ap.add_argument("--animate", action="store_true")
    ap.add_argument("--out", default=os.path.join(ROOT, "results_python_sim"))
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)

    pad = np.array([PAD_EN[0], PAD_EN[1], PAD_HOVER_AGL])
    print("Planning with RRT* ...")
    t0 = time.time()
    PLAN = plan_mission(pad, heading_deg=args.heading, safety_margin=args.margin,
                        error_budget=args.budget, v_max=args.vmax,
                        max_iter=args.iters, seed=args.seed, ground_xyz=np.array([pad[0], pad[1], 0.0]))
    print(f"  planned in {time.time() - t0:.1f} s, trajectory {PLAN.trajectory.duration:.0f} s")

    print("Simulating closed loop (PD position 50 Hz -> PD attitude 500 Hz -> quadrotor) ...")
    wind = tuple(args.wind) + (0.0,)
    log, m = run_one(args, args.gnss, args.ki, wind, f"{'PID' if args.ki else 'PD'} + {args.gnss}")
    m["planner"] = [dict(leg=leg.name, rrt_iterations=leg.rrt.iterations, nodes=len(leg.rrt.nodes),
                         first_cost_m=leg.rrt.first_solution_cost, rrt_cost_m=leg.rrt.cost,
                         min_clearance_m=leg.min_clearance, plan_time_s=leg.plan_time_s)
                    for leg in PLAN.legs]
    save_logs(PLAN, log, m, args.out, AIRCRAFT_LAT, AIRCRAFT_LON)
    for f in plot_all(PLAN, log, m, args.out):
        print("  figure:", os.path.relpath(f))
    print(json.dumps({k: v for k, v in m.items() if k not in ("photos", "planner")}, indent=2))

    if args.compare:
        print("\nScenario comparison:")
        rows = []
        for label, g, ki, w in [("PD, RTK, no wind", "rtk", 0.0, (0.0, 0.0, 0.0)),
                                ("PD, RTK, wind", "rtk", 0.0, wind),
                                ("PD, standard GPS, wind", "gnss", 0.0, wind),
                                ("PID, RTK, wind", "rtk", 0.5, wind)]:
            _, mm = run_one(args, g, ki, w, label)
            rows.append((label, mm))
        print("  figure:", os.path.relpath(plot_comparison(rows, args.out)))
        with open(os.path.join(args.out, "comparison.json"), "w") as f:
            json.dump([{k: v for k, v in mm.items() if k != "photos"} for _, mm in rows],
                      f, indent=2)
    if args.animate:
        print("  video:", os.path.relpath(animate(PLAN, log, os.path.join(args.out, "rrt_pd_animation.mp4"))))


if __name__ == "__main__":
    main()
