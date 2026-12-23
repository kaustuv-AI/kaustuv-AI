#!/usr/bin/env python3
"""Navigation figure for the GPS-denied flight: VIO alone vs VIO + ArUco fixes.

    python3 tools/plot_gps_denied.py [results_gps_denied]

"VIO only" = the raw VIO track aligned to the aircraft frame once, at take-off
(what you get without marker fixes): its error grows with the distance flown.
"""
import csv
import math
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)


def main(out):
    with open(os.path.join(out, "vision_bridge_log.csv")) as f:
        r = list(csv.DictReader(f))
    col = lambda *k: np.array([[float(x[c]) for c in k] for x in r])  # noqa: E731
    t = col("t")[:, 0]
    tru, est, vio = col("true_e", "true_n", "true_u"), col("est_e", "est_n", "est_u"), col("vio_e", "vio_n", "vio_u")
    # align raw VIO once with the start pose (yaw from the first logged headings)
    yaw0 = math.radians(float(r[0]["true_yaw_deg"]))
    c, s = math.cos(yaw0), math.sin(yaw0)
    Rz = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    vio_al = (Rz @ (vio - vio[0]).T).T + tru[0]
    e_vio = np.linalg.norm(vio_al - tru, axis=1)
    e_est = np.linalg.norm(est - tru, axis=1)
    fixes = np.array([x["fix"] == "1" for x in r])
    dist = np.r_[0, np.cumsum(np.linalg.norm(np.diff(tru, axis=0), axis=1))]

    fig, ax = plt.subplots(1, 2, figsize=(14, 6))
    a = ax[0]
    a.plot(tru[:, 0], tru[:, 1], "k-", lw=2, label="true path (simulator)")
    a.plot(vio_al[:, 0], vio_al[:, 1], "-", c="tab:red", lw=1.2, label="VIO only (no GPS, no markers)")
    a.plot(est[:, 0], est[:, 1], "--", c="tab:blue", lw=1.2, label="VIO + ArUco fixes -> PX4 EKF2")
    from uavinsp.vio import default_fiducials
    for fd in default_fiducials():
        a.add_patch(plt.Rectangle((fd.e - 0.5, fd.n - 0.5), 1, 1, fc="0.2", ec="k"))
    a.plot([], [], "s", c="0.2", label="floor marker (ArUco)")
    a.set_aspect("equal")
    a.set_xlabel("E / right of centre-line [m]")
    a.set_ylabel("N / forward [m]")
    a.set_title("Top view, aircraft frame")
    a.legend(loc="lower right", fontsize=8)
    a.grid(alpha=0.3)
    a = ax[1]
    a.plot(t - t[0], e_vio, c="tab:red", label=f"VIO only: final {e_vio[-1]:.2f} m ({100 * e_vio[-1] / dist[-1]:.1f} % of {dist[-1]:.0f} m)")
    a.plot(t - t[0], e_est, c="tab:blue", label=f"VIO + markers: RMS {np.sqrt(np.mean(e_est ** 2)):.2f} m, "
                                                f"median {np.median(e_est):.2f} m")
    a.fill_between(t - t[0], 0, fixes * max(e_vio.max(), 1) * 0.06, color="tab:green", alpha=0.9, lw=0,
                   label="marker fix accepted")
    a.set_xlabel("time [s]")
    a.set_ylabel("3-D position error [m]")
    a.set_title("Navigation error without GPS")
    a.legend(fontsize=8)
    a.grid(alpha=0.3)
    fig.tight_layout()
    fn = os.path.join(out, "gps_denied_navigation.png")
    fig.savefig(fn, dpi=130)
    print("figure:", fn)
    print(f"VIO only final error {e_vio[-1]:.2f} m after {dist[-1]:.0f} m; with markers RMS "
          f"{np.sqrt(np.mean(e_est ** 2)):.2f} m")


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else os.path.join(ROOT, "results_gps_denied"))
