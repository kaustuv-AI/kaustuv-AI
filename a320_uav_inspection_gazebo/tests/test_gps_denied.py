"""Tests of the GPS-denied navigation and the inspection (YOLO -> report) chain.

    python -m pytest tests/ -q
"""
import json
import math
import os
import sys

import numpy as np
import pytest

ROOT = os.path.join(os.path.dirname(__file__), "..")
sys.path.insert(0, ROOT)
from uavinsp.camera_model import CameraModel, body_to_world  # noqa: E402
from uavinsp.surface_model import AircraftSurface  # noqa: E402
from uavinsp.vio import (FiducialCorrector, VioErrorModel, default_fiducials, enu_flu_to_ned_frd,  # noqa: E402
                         quat_to_rot, rot_to_quat, yaw_of)


def Rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


# ---------------------------------------------------------------- frames
def test_quaternion_round_trip():
    R = body_to_world(0.1, -0.2, 1.3)
    assert np.allclose(quat_to_rot(*rot_to_quat(R)), R, atol=1e-9)


def test_enu_flu_to_ned_frd_heading():
    # nose pointing north (ENU yaw 90 deg) -> NED yaw 0, position swapped
    p, R = enu_flu_to_ned_frd(np.array([1.0, 2.0, 3.0]), Rz(math.pi / 2))
    assert np.allclose(p, [2.0, 1.0, -3.0])
    assert abs(math.atan2(R[1, 0], R[0, 0])) < 1e-9


# ---------------------------------------------------------------- VIO + fiducial correction
def test_corrector_removes_vio_frame_offset_and_drift():
    vio = VioErrorModel(seed=1, drift_pct=2.0)
    corr = FiducialCorrector(tau=0.5)
    p = np.array([0.0, -35.0, 0.0])
    R = Rz(math.radians(90))
    pv, Rv, _ = vio.step(p, R, np.zeros(3))
    corr.fix(pv, Rv, p, math.radians(90), 0.02, first=True)
    err_raw, err_cor = [], []
    for k in range(3000):                           # 60 m north at 1 m/s, 50 Hz
        p = p + np.array([0, 0.02, 0.003 if k < 1000 else 0])
        pv, Rv, _ = vio.step(p, R, np.zeros(3))
        if k % 25 == 0:                            # a marker fix every 0.5 s (3 cm noise)
            corr.fix(pv, Rv, p + np.random.default_rng(k).normal(0, 0.03, 3), math.radians(90), 0.5)
        pc, Rc = corr.apply(pv, Rv)
        err_raw.append(np.linalg.norm(pv - p))
        err_cor.append(np.linalg.norm(pc - p))
    assert err_raw[-1] > 30                        # raw VIO is in its own frame
    assert max(err_cor[100:]) < 0.15
    assert abs(math.degrees(yaw_of(Rc)) - 90) < 1.0


def test_corrector_rejects_outlier_fix():
    corr = FiducialCorrector()
    corr.fix(np.zeros(3), np.eye(3), np.array([0, -35.0, 0]), 0.0, 0.02, first=True)
    assert not corr.fix(np.zeros(3), np.eye(3), np.array([0, -30.0, 0]), 0.0, 0.1)      # 5 m jump
    assert not corr.fix(np.zeros(3), np.eye(3), np.array([0, -35.0, 0]), math.pi, 0.1)  # mirrored yaw
    assert corr.n_rejected == 2
    assert corr.fix(np.zeros(3), np.eye(3), np.array([0.1, -35.0, 0]), 0.01, 0.1)


# ---------------------------------------------------------------- ArUco localiser
@pytest.mark.parametrize("pose", [((0.3, -34.6, 2.2), (0.02, -0.03, 1.57)),
                                  ((-0.6, 18.0, 8.5), (-0.05, 0.04, 1.60)),
                                  ((-17.5, -6.0, 8.4), (0.03, 0.02, 1.52))])
def test_aruco_localiser_on_synthetic_view(pose):
    pytest.importorskip("cv2.aruco")
    from uavinsp.aruco_localizer import ArucoLocalizer, render_floor_view
    cam = CameraModel()
    p, (r, pt, y) = np.array(pose[0]), pose[1]
    fids = default_fiducials()
    img = render_floor_view(cam, p, body_to_world(r, pt, y), fids)
    fix = ArucoLocalizer(cam, fids).locate(img, roll_pitch=(r, pt))
    assert fix is not None
    assert np.linalg.norm(fix["p_enu"] - p) < 0.25
    assert abs(math.degrees(fix["yaw"] - y)) < 2.0


# ---------------------------------------------------------------- defect localisation
def test_surface_raycast_hits_fuselage_from_above():
    s = AircraftSurface(0.0)
    hit = s.raycast(np.array([0.0, 0.0, 10.0]), np.array([0.0, 0.0, -1.0]))
    assert hit["part"] != "ground"
    assert 4.5 < hit["point"][2] < 6.0                # fuselage crown (aircraft on its gear)


def test_defect_locator_points_at_seeded_defect():
    from aeroinspect.localize import DefectLocator
    gt = json.load(open(os.path.join(ROOT, "models", "a320_airliner", "seeded_defects_ground_truth.json")))
    f, r, u = gt["defects"][0]["body_fru"]
    target = np.array([r, f, u])                       # heading 0: ENU = (right, fwd, up)
    cam = CameraModel()
    yaw = math.pi / 2
    p_drone = target + np.array([0.4, -0.7, 4.0])
    R = body_to_world(0, 0, yaw)
    # project the target into the image to make a box around it
    Rwc = R @ np.array([[0, -1, 0], [-1, 0, 0], [0, 0, -1.0]])
    pc = Rwc.T @ (target - (p_drone + R @ np.array(cam.mount)))
    u, v = (cam.K @ (pc / pc[2]))[:2]
    loc = DefectLocator(cam, 0.0).locate([u - 20, v - 20, u + 20, v + 20],
                                         dict(p_enu=p_drone.tolist(), euler_flu=[0, 0, yaw]))
    assert loc["on_aircraft"]
    assert np.linalg.norm(np.array(loc["point_enu"]) - target) < 0.15


def test_severity_rules():
    from aeroinspect.severity import assess
    from aeroinspect.severity import LEVELS
    crack, dent = assess("crack", 0.8)[0], assess("dent", 0.8)[0]
    assert LEVELS.index(crack) >= LEVELS.index(dent) >= LEVELS.index("MEDIUM")
    assert assess("dent", 0.42)[2]                      # low confidence -> inspector review


# ---------------------------------------------------------------- session -> report
class _FakeDetector:
    weights = "fake.pt"
    card = None

    def detect(self, img, conf=None):
        h, w = img.shape[:2]
        return [dict(cls="corrosion", raw_cls="corrosion", conf=0.8, box=[w * 0.4, h * 0.4, w * 0.5, h * 0.5])]


def test_session_analysis_and_report(tmp_path):
    import cv2
    from aeroinspect import report
    from aeroinspect.session import Session
    img = np.full((480, 640, 3), 180, np.uint8)
    cv2.circle(img, (290, 220), 25, (30, 80, 160), -1)
    f = tmp_path / "photo.jpg"
    cv2.imwrite(str(f), img)
    s = Session.create(aircraft=dict(registration="VT-TST"), root=str(tmp_path / "sessions"))
    s.add_path(str(f))
    s.add_path(str(f))
    s.analyse(_FakeDetector(), None, conf=0.4)
    assert len(s.data["detections"]) == 2 and len(s.data["findings"]) == 2   # no pose: not merged
    s.data["findings"][1]["status"] = "FALSE_POSITIVE"
    assert s.summary()["findings"] == 1
    files = report.generate(s)
    for k in ("docx", "html", "csv"):
        assert os.path.getsize(files[k]) > 150
    assert len(report.make_zip(s)) > 1000
