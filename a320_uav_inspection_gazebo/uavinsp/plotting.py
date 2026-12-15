"""Figures for the RRT* + PD inspection mission (Python sim and Gazebo runs)."""
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from .collision import Capsule, OrientedBox  # noqa: E402

C_REF, C_FLOWN, C_RRT, C_TREE, C_VP = "crimson", "royalblue", "darkorange", "0.8", "limegreen"


# ----------------------------------------------------------------- aircraft
def _box_edges(b):
    s = np.array([[i, j, k] for i in (-1, 1) for j in (-1, 1) for k in (-1, 1)], float)
    corners = b.c + (s * b.h) @ b.R
    edges = []
    for a in range(8):
        for c in range(a + 1, 8):
            if np.sum(s[a] != s[c]) == 1:
                edges.append((corners[a], corners[c]))
    return edges


def _capsule_mesh(c, n=16, m=8):
    ax = c.b - c.a
    L = np.linalg.norm(ax)
    u = ax / L
    tmp = np.array([0, 0, 1.0]) if abs(u[2]) < 0.9 else np.array([1.0, 0, 0])
    v = np.cross(u, tmp); v /= np.linalg.norm(v)
    w = np.cross(u, v)
    th = np.linspace(0, 2 * np.pi, n)
    s = np.linspace(0, 1, m)
    S, T = np.meshgrid(s, th)
    pts = c.a + S[..., None] * ax + c.r * (np.cos(T)[..., None] * v + np.sin(T)[..., None] * w)
    return pts[..., 0], pts[..., 1], pts[..., 2]


def draw_aircraft_3d(ax, cm, color="0.55"):
    for prt in cm.parts:
        if isinstance(prt, Capsule):
            X, Y, Z = _capsule_mesh(prt)
            ax.plot_wireframe(X, Y, Z, color=color, lw=0.4, alpha=0.6)
        elif isinstance(prt, OrientedBox):
            for a, b in _box_edges(prt):
                ax.plot(*zip(a, b), color=color, lw=0.9)


def draw_aircraft_top(ax, cm, color="0.6"):
    for prt in cm.parts:
        if isinstance(prt, Capsule):
            d = prt.b - prt.a
            nrm = np.array([-d[1], d[0]]) / np.linalg.norm(d[:2])
            poly = np.array([prt.a[:2] + nrm * prt.r, prt.b[:2] + nrm * prt.r,
                             prt.b[:2] - nrm * prt.r, prt.a[:2] - nrm * prt.r])
            ax.fill(poly[:, 0], poly[:, 1], color=color, alpha=0.5, lw=0)
            for e in (prt.a, prt.b):
                ax.add_patch(plt.Circle(e[:2], prt.r, color=color, alpha=0.5, lw=0))
        else:
            s = np.array([[-1, -1, 0], [1, -1, 0], [1, 1, 0], [-1, 1, 0]], float)
            corners = prt.c + (s * prt.h) @ prt.R
            ax.fill(corners[:, 0], corners[:, 1], color=color, alpha=0.5, lw=0)


def _margin_outline(ax, cm, margin):
    """Top-view contour of the safety envelope at the flight altitude band."""
    xs = np.linspace(-cm.xy_limit, cm.xy_limit, 160)
    X, Y = np.meshgrid(xs, xs)
    best = np.full(X.shape, np.inf)
    for z in np.arange(cm.z_min, cm.z_max + 0.1, 1.0):
        P = np.column_stack([X.ravel(), Y.ravel(), np.full(X.size, z)])
        best = np.minimum(best, cm.clearance(P).reshape(X.shape))
    ax.contour(X, Y, best, levels=[margin], colors="red", linestyles=":", linewidths=1)


# ----------------------------------------------------------------- figures
def plot_all(plan, log, metrics, out, title_suffix=""):
    os.makedirs(out, exist_ok=True)
    cm = plan.cm
    files = []
    vps = plan.viewpoints

    # 1) 3-D scene ----------------------------------------------------------
    fig = plt.figure(figsize=(12, 9))
    ax = fig.add_subplot(projection="3d")
    draw_aircraft_3d(ax, cm)
    for k, leg in enumerate(plan.legs):
        V, P = leg.rrt.nodes, leg.rrt.parents
        idx = np.flatnonzero(P >= 0)[::3]
        for j in idx:
            ax.plot(*zip(V[j], V[P[j]]), color=C_TREE, lw=0.3)
        ax.plot(*leg.rrt.path.T, "--", color=C_RRT, lw=1.2, label="RRT* path" if k == 0 else None)
    ax.plot(*log["p_ref"].T, color=C_REF, lw=1.6, label="smoothed reference trajectory")
    ax.plot(*log["p"].T, color=C_FLOWN, lw=1.0, label="flown (PD control)")
    seen = set()
    for name, p in vps:
        if name in seen:
            continue
        seen.add(name)
        ax.scatter(*p, color=C_VP, s=50, depthshade=False)
        ax.text(p[0] + 1, p[1] + 1, p[2] + 1, name, weight="bold", fontsize=9)
    ax.set_xlabel("East (m)"); ax.set_ylabel("North (m)"); ax.set_zlabel("Up (m)")
    ax.set_box_aspect((1, 1.1, 0.35))
    ax.view_init(elev=24, azim=-58)
    ax.set_title("A320 UAV inspection: RRT* paths (grey = search trees) + PD tracking" + title_suffix)
    ax.legend(loc="upper left")
    fig.tight_layout()
    files.append(_save(fig, out, "rrt_pd_3d.png"))

    # 2) Top view -------------------------------------------------------------
    fig, ax = plt.subplots(figsize=(10, 10))
    draw_aircraft_top(ax, cm)
    _margin_outline(ax, cm, cm.margin)
    for k, leg in enumerate(plan.legs):
        V, P = leg.rrt.nodes, leg.rrt.parents
        for j in np.flatnonzero(P >= 0)[::2]:
            ax.plot(*zip(V[j][:2], V[P[j]][:2]), color=C_TREE, lw=0.3, zorder=1)
        ax.plot(*leg.rrt.path[:, :2].T, "--", color=C_RRT, lw=1.2, label="RRT* path" if k == 0 else None)
    ax.plot(*log["p_ref"][:, :2].T, color=C_REF, lw=1.6, label="smoothed reference")
    ax.plot(*log["p"][:, :2].T, color=C_FLOWN, lw=1.0, label="flown")
    for name, p in vps:
        ax.plot(*p[:2], "o", color=C_VP, ms=9, mec="k")
        ax.annotate(name, p[:2], xytext=(6, 6), textcoords="offset points", weight="bold")
    ax.plot([], [], "r:", label=f"{cm.margin:.1f} m planning envelope")
    ax.set_aspect("equal"); ax.grid(alpha=0.3)
    ax.set_xlabel("East (m)"); ax.set_ylabel("North (m)")
    ax.set_title("Top view" + title_suffix)
    ax.legend(loc="lower right")
    fig.tight_layout()
    files.append(_save(fig, out, "rrt_pd_top.png"))

    # 3) Tracking / safety ----------------------------------------------------------
    t = log["t"]
    err = np.linalg.norm(log["p"] - log["p_ref"], axis=1)
    fig, axs = plt.subplots(4, 1, figsize=(12, 11), sharex=True)
    _shade(axs, t, log["tag"])
    for k, lab in enumerate("ENU"):
        axs[0].plot(t, log["p"][:, k] - log["p_ref"][:, k], lw=0.9, label=f"error {lab}")
    axs[0].plot(t, err, "k", lw=1.2, label="|error|")
    axs[0].set_ylabel("tracking error (m)"); axs[0].legend(ncol=4, loc="upper right")
    axs[0].set_title(f"PD tracking: RMS {metrics['tracking_rms_m']:.2f} m, max {metrics['tracking_max_m']:.2f} m"
                     + title_suffix)
    axs[1].plot(t, log["clearance"], color="purple", lw=1.2, label="distance to aircraft surface")
    req = getattr(plan, "required_margin", cm.margin)
    axs[1].axhline(req, color="red", ls="--", label=f"required separation {req:.1f} m")
    axs[1].axhline(cm.margin, color="orange", ls=":", label=f"planning margin {cm.margin:.1f} m (incl. error budget)")
    axs[1].set_ylim(0, min(25, np.max(log["clearance"]) + 2))
    axs[1].set_ylabel("clearance (m)"); axs[1].legend(loc="upper right")
    axs[2].plot(t, np.linalg.norm(log["v_ref"], axis=1), color=C_REF, label="reference")
    axs[2].plot(t, np.linalg.norm(log["v"], axis=1), color=C_FLOWN, lw=0.9, label="flown")
    axs[2].set_ylabel("speed (m/s)"); axs[2].legend(loc="upper right")
    axs[3].plot(t, log["p_ref"][:, 2], color=C_REF, label="reference")
    axs[3].plot(t, log["p"][:, 2], color=C_FLOWN, lw=0.9, label="flown")
    axs[3].set_ylabel("altitude (m)"); axs[3].set_xlabel("time (s)"); axs[3].legend(loc="upper right")
    for a in axs:
        a.grid(alpha=0.3)
    fig.tight_layout()
    files.append(_save(fig, out, "rrt_pd_tracking.png"))

    # 4) Attitude & actuators ---------------------------------------------------
    if "euler_cmd" in log:
        fig, axs = plt.subplots(3, 1, figsize=(12, 8.5), sharex=True)
        for k, lab in enumerate(["roll", "pitch"]):
            axs[k].plot(t, np.degrees(log["euler_cmd"][:, k]), color=C_REF, label=f"{lab} command (outer PD)")
            axs[k].plot(t, np.degrees(log["euler"][:, k]), color=C_FLOWN, lw=0.9, label=f"{lab} actual (inner PD)")
            axs[k].set_ylabel(f"{lab} (deg)"); axs[k].legend(loc="upper right"); axs[k].grid(alpha=0.3)
        if "motors" in log and len(log["motors"]):
            for m in range(log["motors"].shape[1]):
                axs[2].plot(t, log["motors"][:, m], lw=0.8, label=f"motor {m + 1}")
            axs[2].set_ylabel("motor thrust (N)")
        else:
            axs[2].plot(t, log["thrust"], color="k", lw=0.9, label="normalised thrust command")
            axs[2].set_ylabel("thrust")
        axs[2].legend(ncol=4, loc="upper right"); axs[2].grid(alpha=0.3); axs[2].set_xlabel("time (s)")
        axs[0].set_title("Cascaded PD: attitude command vs response" + title_suffix)
        fig.tight_layout()
        files.append(_save(fig, out, "pd_attitude.png"))

    # 5) RRT* convergence -----------------------------------------------------------
    fig, ax = plt.subplots(figsize=(9, 5))
    for k, leg in enumerate(plan.legs):
        h = np.array(leg.rrt.cost_history)
        if len(h) > 1:
            ax.plot(h[:, 0], h[:, 1], label=f"leg {k + 1}: -> {leg.name}")
    ax.set_xlabel("RRT* iteration"); ax.set_ylabel("best path length (m)")
    ax.set_title("RRT* anytime convergence (rewiring shortens the path)")
    ax.grid(alpha=0.3); ax.legend()
    fig.tight_layout()
    files.append(_save(fig, out, "rrt_convergence.png"))
    return files


def plot_comparison(rows, out, fname="comparison.png"):
    """rows: [(label, metrics)] -> bar chart of tracking RMS and min clearance."""
    labels = [r[0] for r in rows]
    rms = [r[1]["tracking_rms_m"] for r in rows]
    hov = [r[1]["hover_rms_m"] for r in rows]
    clr = [r[1]["min_clearance_m"] for r in rows]
    margin = rows[0][1]["safety_margin_m"]
    x = np.arange(len(rows))
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(13, 5))
    a1.bar(x - 0.2, rms, 0.4, label="tracking RMS", color=C_FLOWN)
    a1.bar(x + 0.2, hov, 0.4, label="hover RMS at view-points", color="orange")
    a1.set_ylim(0, max(rms + hov) * 1.3)
    a1.set_xticks(x, labels, rotation=15); a1.set_ylabel("error (m)"); a1.legend(loc="upper left")
    a1.grid(axis="y", alpha=0.3)
    a1.set_title("Position accuracy")
    a2.bar(x, clr, 0.5, color=["seagreen" if c >= margin else "crimson" for c in clr])
    a2.axhline(margin, color="red", ls="--", label=f"required margin {margin:.0f} m")
    a2.set_xticks(x, labels, rotation=15); a2.set_ylabel("minimum distance to aircraft (m)")
    a2.set_ylim(0, max(clr + [margin]) * 1.3)
    a2.legend(loc="upper left"); a2.grid(axis="y", alpha=0.3); a2.set_title("Safety: closest approach to the A320")
    fig.tight_layout()
    return _save(fig, out, fname)


def _shade(axs, t, tags):
    tags = [str(x) for x in tags]
    start = 0
    for i in range(1, len(tags) + 1):
        if i == len(tags) or tags[i] != tags[start]:
            if tags[start].startswith("hover_") and tags[start] != "hover_0":
                for a in axs:
                    a.axvspan(t[start], t[i - 1], color="limegreen", alpha=0.12, lw=0)
            start = i


def _save(fig, out, name):
    path = os.path.join(out, name)
    fig.savefig(path, dpi=140)
    plt.close(fig)
    return path
