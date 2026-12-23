"""One call from photos to report:  detect -> localise -> findings -> report.

    python3 -m aeroinspect.pipeline sessions/<id>            # re-analyse a session
    python3 -m aeroinspect.pipeline --new path/to/photos     # folder / video -> new session
"""
import argparse
import csv
import os

import numpy as np

from uavinsp.camera_model import CameraModel

from . import report
from .detector import DefectDetector
from .localize import DefectLocator
from .session import Session, evaluate_against_ground_truth

_DET_CACHE = {}


def get_detector(weights=None, conf=0.4):
    key = weights or "default"
    if key not in _DET_CACHE:
        _DET_CACHE[key] = DefectDetector(weights, conf=conf)
    return _DET_CACHE[key]


def flight_path(session):
    """Drone path from the mission flight log (aircraft body frame, for the map)."""
    rel = (session.data.get("mission") or {}).get("flight_results")
    if not rel:
        return None
    fn = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), rel, "flight_log.csv")
    if not os.path.exists(fn):
        return None
    with open(fn) as f:
        rows = list(csv.DictReader(f))
    p = np.array([[float(r["est_e"]), float(r["est_n"])] for r in rows[::10]])
    return p                                 # heading 0: (E, N) == (right, fwd)


def process_session(session, conf=0.4, heading=0.0, weights=None, ground_truth=None, progress=print):
    det = get_detector(weights, conf)
    cam = CameraModel.from_dict(session.data["camera"]) if session.data.get("camera") else None
    loc = DefectLocator(cam, heading) if cam else None
    progress(f"Analysing {len(session.data['media'])} photos with {os.path.basename(det.weights)} ...")
    session.analyse(det, loc, conf=conf)
    if ground_truth and os.path.exists(ground_truth):
        g = evaluate_against_ground_truth(session, ground_truth)
        progress(f"  seeded defects found {g['detected']}/{g['n_seeded']}, precision "
                 f"{(g['precision'] or 0):.0%}, mean localisation error {(g['mean_loc_error_m'] or 0):.2f} m")
    files = report.generate(session, flight_path(session))
    s = session.summary()
    progress(f"  {s['detections']} detections -> {s['findings']} findings {s['by_severity']}")
    progress(f"  report: {files['docx']}")
    return files


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("session", nargs="?", help="session folder")
    ap.add_argument("--new", help="photo/video file or folder for a new session (no poses)")
    ap.add_argument("--conf", type=float, default=0.4)
    ap.add_argument("--weights", default=None)
    ap.add_argument("--ground-truth", default=None)
    a = ap.parse_args()
    if a.new:
        s = Session.create()
        s.add_path(a.new)
    else:
        s = Session(a.session)
    process_session(s, conf=a.conf, weights=a.weights, ground_truth=a.ground_truth)


if __name__ == "__main__":
    main()
