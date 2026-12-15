"""Inspection mission planner: RRT* between view-points + smoothing + timing."""
import time
from dataclasses import dataclass

import numpy as np

from .aircraft import AIRCRAFT_HEADING_DEG, viewpoints_enu
from .collision import AircraftCollisionModel
from .rrt_star import RRTStar, path_length, shortcut
from .trajectory import Trajectory, chaikin, hover, time_parametrize


@dataclass
class Leg:
    name: str
    start: np.ndarray
    goal: np.ndarray
    rrt: object                 # RRTResult
    shortcut_path: np.ndarray
    smooth_path: np.ndarray
    min_clearance: float
    plan_time_s: float


@dataclass
class MissionPlan:
    legs: list
    trajectory: Trajectory
    viewpoints: list            # [(name, xyz)]
    photo_times: list           # [(name, t_photo)]
    cm: AircraftCollisionModel
    required_margin: float = 3.0


def plan_mission(start_xyz, end_xyz=None, heading_deg=AIRCRAFT_HEADING_DEG, safety_margin=3.0,
                 error_budget=0.5,
                 v_max=3.0, a_max=1.5, a_lat_max=1.5, dwell=4.0, dt=0.02, max_iter=3000,
                 seed=1, verbose=True, ground_xyz=None, v_vertical=1.0):
    """Plan pad -> view-points -> pad. If ground_xyz is given, vertical
    take-off (ground -> start) and landing (end -> ground) legs are added;
    they are straight up/down over the pad, outside the RRT* envelope.

    safety_margin = required minimum distance to the aircraft (checked in flight)
    error_budget  = allowance for tracking + navigation error; the planner keeps
                    safety_margin + error_budget so the flown path still respects
                    safety_margin when the UAV deviates from the reference."""
    cm = AircraftCollisionModel(heading_deg, safety_margin + error_budget)
    vps = viewpoints_enu(heading_deg)
    targets = list(vps) + [("Pad", np.asarray(end_xyz if end_xyz is not None else start_xyz, float))]
    cur = np.asarray(start_xyz, float)
    legs, parts, photos, t_acc = [], [], [], 0.0
    if ground_xyz is not None:
        tk = time_parametrize(np.array([ground_xyz, cur]), v_vertical, 0.8, 1.5, dt, tag="takeoff")
        parts += [tk, hover(cur, 2.0, dt, tag="hover_0")]
        t_acc += tk.duration + 2.0
    for k, (name, goal) in enumerate(targets, 1):
        t0 = time.time()
        planner = RRTStar(cm, max_iter=max_iter, seed=seed + k)
        res = planner.plan(cur, goal)
        sc = shortcut(res.path, cm, seed=seed + k)
        sm = chaikin(sc, iterations=5, cm=cm)
        clr = float(np.min(cm.clearance(sm)))
        dtp = time.time() - t0
        legs.append(Leg(name, cur.copy(), goal.copy(), res, sc, sm, clr, dtp))
        if verbose:
            print(f"  leg {k}: -> {name:<10} RRT* {res.iterations:4d} it, nodes {len(res.nodes):4d}, "
                  f"first {res.first_solution_cost:6.1f} m @it {res.first_solution_iter:4d}, "
                  f"RRT* {res.cost:6.1f} m, shortcut {path_length(sc):6.1f} m, "
                  f"min clearance {clr:4.1f} m, {dtp:4.1f} s")
        tr = time_parametrize(sm, v_max, a_max, a_lat_max, dt, tag=f"transit_{k}")
        parts.append(tr)
        t_acc += tr.duration
        if name != "Pad":
            hv = hover(goal, dwell, dt, tag=f"hover_{k}")
            parts.append(hv)
            photos.append((name, t_acc + dwell * 0.75))
            t_acc += hv.duration
        cur = goal
    if ground_xyz is not None:
        parts.append(hover(cur, 1.0, dt, tag="hover_end"))
        parts.append(time_parametrize(np.array([cur, ground_xyz]), v_vertical * 0.7, 0.6, 1.5, dt,
                                      tag="landing"))
    return MissionPlan(legs, Trajectory.concat(parts), vps, photos, cm, safety_margin)
