import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from uavinsp.aircraft import PAD_EN, PAD_HOVER_AGL, viewpoints_enu  # noqa: E402
from uavinsp.collision import AircraftCollisionModel  # noqa: E402
from uavinsp.rrt_star import RRTStar, path_length, shortcut  # noqa: E402
from uavinsp.trajectory import chaikin, time_parametrize  # noqa: E402

CM = AircraftCollisionModel(safety_margin=3.5)   # 3 m required + 0.5 m error budget
START = np.array([PAD_EN[0], PAD_EN[1], PAD_HOVER_AGL])


def test_points_inside_aircraft_are_in_collision():
    for p in [(0, 0, 3.3), (0, 15, 3.3), (-17.9, -6.5, 2.6), (5.75, 2.8, 1.75), (0, -16, 9)]:
        assert CM.clearance(np.array(p, float)) <= 0.0


def test_viewpoints_respect_margin():
    for name, p in viewpoints_enu():
        assert CM.clearance(p) >= 3.5 + 0.2, name


def test_rrt_star_path_is_collision_free_and_improves():
    nose = dict(viewpoints_enu())["Nose"]
    res = RRTStar(CM, max_iter=1500, seed=3).plan(START, nose)
    assert np.allclose(res.path[0], START) and np.allclose(res.path[-1], nose)
    for a, b in zip(res.path[:-1], res.path[1:]):
        assert CM.segment_free(a, b, 0.1)
    assert res.cost <= res.first_solution_cost + 1e-9           # anytime improvement
    assert res.cost >= np.linalg.norm(nose - START)             # can't beat straight line
    sc = shortcut(res.path, CM)
    assert path_length(sc) <= res.cost + 1e-9


def test_smoothing_and_timing_respect_limits():
    nose = dict(viewpoints_enu())["Nose"]
    res = RRTStar(CM, max_iter=800, seed=4).plan(START, nose)
    sm = chaikin(shortcut(res.path, CM), 5, CM)
    assert float(np.min(CM.clearance(sm))) >= 3.5 - 1e-6
    tr = time_parametrize(sm, v_max=3.0, a_max=1.5)
    speed = np.linalg.norm(tr.v, axis=1)
    assert speed.max() <= 3.0 * 1.05
    assert speed[0] == 0 and speed[-1] == 0
    assert np.allclose(tr.p[0], START) and np.allclose(tr.p[-1], nose)
