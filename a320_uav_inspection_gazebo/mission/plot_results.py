#!/usr/bin/env python3
"""Plot the flown GPS track around the A320 (MATLAB 'Step 15' style figure).

    python3 plot_results.py --out results
Produces results/inspection_3d.png and results/inspection_top.png
"""
import argparse
import csv
import json
import math
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from uavinsp.geo import geodetic_to_enu  # noqa: E402
from uavinsp.aircraft import A320, INSPECTION_POINTS, body_to_enu  # noqa: E402


def aircraft_outline(heading):
    """Simple line drawing of the A320 in ENU (list of polylines)."""
    L, S = A320["length"], A320["wingspan"]
    zc, zw = A320["fuselage_axis_z"], A320["wing_z"]
    body = [
        [(L / 2, 0, zc), (-L / 2, 0, zc)],                                  # fuselage
        [(2.0, -2, zw), (A320["wing_tip_x"] + 1, -S / 2, zw), (A320["wing_tip_x"] - 1, -S / 2, zw),
         (-3.0, -2, zw), (2.0, -2, zw)],                                    # left wing
        [(2.0, 2, zw), (A320["wing_tip_x"] + 1, S / 2, zw), (A320["wing_tip_x"] - 1, S / 2, zw),
         (-3.0, 2, zw), (2.0, 2, zw)],                                      # right wing
        [(-L / 2 + 6, 0, zc + 2), (-L / 2 + 1.5, 0, A320["height"]), (-L / 2, 0, A320["height"]),
         (-L / 2 + 1, 0, zc + 2)],                                          # fin
        [(-L / 2 + 3, -6.2, zc + 1.2), (-L / 2 + 1, -6.2, zc + 1.2), (-L / 2 + 1, 6.2, zc + 1.2),
         (-L / 2 + 3, 6.2, zc + 1.2), (-L / 2 + 3, -6.2, zc + 1.2)],        # tailplane
    ]
    out = []
    for line in body:
        pts = []
        for f, r, z in line:
            e, n = body_to_enu(f, r, heading)
            pts.append((e, n, z))
        out.append(np.array(pts))
    return out


def frustum(ax, e, n, z, half=math.radians(45), depth=3.0, color="deepskyblue"):
    d = depth * math.tan(half)
    corners = [(e + sx * d, n + sy * d, z - depth) for sx, sy in ((1, 1), (1, -1), (-1, -1), (-1, 1))]
    for c in corners:
        ax.plot([e, c[0]], [n, c[1]], [z, c[2]], color=color, lw=1)
    cs = corners + [corners[0]]
    ax.plot(*zip(*cs), color=color, lw=1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="results")
    a = ap.parse_args()
    summ = json.load(open(os.path.join(a.out, "summary.json")))
    lat0, lon0 = summ["aircraft"]["lat"], summ["aircraft"]["lon"]
    hdg = summ["aircraft"]["heading_deg"]
    g = summ["ground_amsl_m"]

    track = []
    with open(os.path.join(a.out, "flight_log.csv")) as f:
        for r in csv.DictReader(f):
            e, n, _ = geodetic_to_enu(float(r["lat"]), float(r["lon"]), 0, lat0, lon0, 0)
            track.append((e, n, float(r["abs_alt_m"]) - g))
    track = np.array(track)
    res = list(csv.DictReader(open(os.path.join(a.out, "inspection_results.csv"))))

    feats = {}
    for p in INSPECTION_POINTS:
        e, n = body_to_enu(p.fwd, p.right, hdg)
        feats[p.name] = (e, n, p.z)

    # ---------------- 3-D figure ----------------
    fig = plt.figure(figsize=(10, 8))
    ax = fig.add_subplot(projection="3d")
    for line in aircraft_outline(hdg):
        ax.plot(line[:, 0], line[:, 1], line[:, 2], color="0.45", lw=2.5)
    for name, (e, n, z) in feats.items():
        ax.scatter(e, n, z, color="limegreen", s=60, depthshade=False)
        ax.text(e + 1, n + 1, z + 0.5, name, fontsize=9, weight="bold")
    hov = np.array([(float(r["target_east"]), float(r["target_north"]), float(r["target_agl"])) for r in res])
    ax.plot(hov[:, 0], hov[:, 1], hov[:, 2], "r--", lw=1.5, label="planned inspection route")
    ax.plot(track[:, 0], track[:, 1], track[:, 2], color="royalblue", lw=1.2, label="flown GPS track")
    for r in res:
        frustum(ax, float(r["east"]), float(r["north"]), float(r["agl"]))
    ax.set_xlabel("East (m)")
    ax.set_ylabel("North (m)")
    ax.set_zlabel("Height AGL (m)")
    ax.set_title("A320 - UAV Camera Inspection (Gazebo + PX4, GPS navigation)")
    ax.set_box_aspect((np.ptp(track[:, 0]) + 10, np.ptp(track[:, 1]) + 10, np.ptp(track[:, 2]) + 5))
    ax.view_init(elev=28, azim=-60)
    ax.legend(loc="upper left")
    fig.tight_layout()
    fig.savefig(os.path.join(a.out, "inspection_3d.png"), dpi=150)

    # ---------------- top view + errors ----------------
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(14, 6.5), gridspec_kw=dict(width_ratios=[1.3, 1]))
    for line in aircraft_outline(hdg):
        ax1.plot(line[:, 0], line[:, 1], color="0.45", lw=2.5)
    ax1.plot(track[:, 0], track[:, 1], color="royalblue", lw=1, label="flown GPS track")
    ax1.plot(hov[:, 0], hov[:, 1], "r--", lw=1.2, label="planned route")
    for r in res:
        ax1.plot(float(r["target_east"]), float(r["target_north"]), "o", mfc="none", mec="red", ms=12)
        ax1.plot(float(r["east"]), float(r["north"]), "x", color="k", ms=8)
    for name, (e, n, z) in feats.items():
        ax1.annotate(name, (e, n), xytext=(6, 6), textcoords="offset points", weight="bold")
    ax1.set_aspect("equal")
    ax1.grid(alpha=0.3)
    ax1.set_xlabel("East (m)")
    ax1.set_ylabel("North (m)")
    ax1.set_title("Top view: red o = GPS target, black x = UAV position at photo")
    ax1.legend(loc="lower right")
    labels = [f"{r['index']}. {r['name']}" for r in res]
    errs = [float(r["horiz_err_m"]) for r in res]
    verr = [abs(float(r["vert_err_m"])) for r in res]
    x = np.arange(len(res))
    ax2.bar(x - 0.2, errs, 0.4, label="horizontal", color="royalblue")
    ax2.bar(x + 0.2, verr, 0.4, label="vertical", color="orange")
    ax2.set_xticks(x, labels, rotation=20)
    ax2.set_ylabel("Position error at photo (m)")
    ax2.set_title(f"GPS waypoint accuracy (RMS horizontal {summ['horiz_err_rms_m']:.2f} m)")
    ax2.legend()
    ax2.grid(axis="y", alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(a.out, "inspection_top.png"), dpi=150)
    print("saved", os.path.join(a.out, "inspection_3d.png"), os.path.join(a.out, "inspection_top.png"))


if __name__ == "__main__":
    main()
