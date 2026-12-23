"""Inspection session = one aircraft inspection: media, poses, detections, report.

Stored as a plain folder so it can be produced on the drone, copied on a USB
stick / over Wi-Fi and opened in the ground-station app:

    sessions/<id>/session.json      aircraft info, navigation summary, media, detections, findings
    sessions/<id>/media/            photos (drone captures, uploads, video frames)
    sessions/<id>/annotated/        photos with boxes
    sessions/<id>/crops/            close-up of each detection
    sessions/<id>/report/           DOCX, HTML, CSV, ZIP
"""
import datetime as _dt
import json
import os
import shutil
import threading
import uuid

import cv2
import numpy as np

from .detector import LABELS
from .severity import LEVELS, assess, load_rules

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
DEFAULT_SESSIONS = os.environ.get("AEROINSPECT_SESSIONS", os.path.join(ROOT, "sessions"))
IMG_EXT = (".jpg", ".jpeg", ".png", ".webp", ".bmp")
VID_EXT = (".mp4", ".mov", ".avi", ".mkv")
SEV_COLOURS = {"LOW": (80, 175, 76), "MEDIUM": (0, 193, 255), "HIGH": (0, 120, 255), "CRITICAL": (40, 40, 230)}
CLS_COLOURS = {"crack": (60, 60, 235), "dent": (0, 215, 255), "corrosion": (0, 120, 220),
               "missing_fastener": (230, 80, 200), "scratch": (200, 200, 60), "paint_damage": (180, 120, 60),
               "other": (160, 160, 160)}

_locks = {}


def _now():
    return _dt.datetime.now().strftime("%Y-%m-%d %H:%M:%S")


class Session:
    def __init__(self, path):
        self.path = os.path.abspath(path)
        self.id = os.path.basename(self.path)
        with open(os.path.join(self.path, "session.json")) as f:
            self.data = json.load(f)
        self.lock = _locks.setdefault(self.path, threading.RLock())

    # ------------------------------------------------------------------ create / save
    @classmethod
    def create(cls, aircraft=None, navigation=None, camera=None, root=DEFAULT_SESSIONS, sid=None, source="upload"):
        sid = sid or _dt.datetime.now().strftime("%Y%m%d-%H%M%S-") + uuid.uuid4().hex[:4]
        path = os.path.join(root, sid)
        for d in ("media", "annotated", "crops", "report"):
            os.makedirs(os.path.join(path, d), exist_ok=True)
        data = dict(id=sid, created=_now(), source=source, status="NEW",
                    aircraft=dict(aircraft_id="", registration="", type="Airbus A320", zone="Full aircraft",
                                  inspector="", date=_dt.date.today().isoformat(), location="Hangar (GPS-denied)",
                                  notes=""),
                    navigation=navigation or {}, camera=camera, settings=dict(conf=0.40),
                    media=[], detections=[], findings=[], analysis={}, progress=None)
        if aircraft:
            data["aircraft"].update({k: v for k, v in aircraft.items() if v is not None})
        with open(os.path.join(path, "session.json"), "w") as f:
            json.dump(data, f, indent=2)
        return cls(path)

    def save(self):
        with self.lock:
            tmp = os.path.join(self.path, "session.json.tmp")
            with open(tmp, "w") as f:
                json.dump(self.data, f, indent=2, default=float)
            os.replace(tmp, os.path.join(self.path, "session.json"))

    def file(self, *p):
        return os.path.join(self.path, *p)

    # ------------------------------------------------------------------ media
    def add_image(self, src, name=None, pose=None, viewpoint=None, t=None, truth_pose=None, meta=None):
        """src: path or BGR array. pose: dict(p_enu, euler_flu[, source])."""
        with self.lock:
            mid = f"M{len(self.data['media']) + 1:04d}"
            base = os.path.splitext(os.path.basename(name or (src if isinstance(src, str) else mid)))[0]
            fn = f"{mid}_{base}.jpg"
            dst = self.file("media", fn)
            if isinstance(src, str):
                if src.lower().endswith((".jpg", ".jpeg")):
                    shutil.copy(src, dst)
                else:
                    img = cv2.imread(src)
                    if img is None:
                        raise ValueError(f"not an image: {src}")
                    cv2.imwrite(dst, img, [cv2.IMWRITE_JPEG_QUALITY, 95])
            else:
                cv2.imwrite(dst, src, [cv2.IMWRITE_JPEG_QUALITY, 95])
            img = cv2.imread(dst)
            m = dict(id=mid, file=f"media/{fn}", name=base, width=int(img.shape[1]), height=int(img.shape[0]),
                     viewpoint=viewpoint, t=t, pose=pose, truth_pose=truth_pose, analysed=False,
                     added=_now(), meta=meta or {})
            self.data["media"].append(m)
            self.save()
            return m

    def add_video(self, path, every_s=1.0, max_frames=300, viewpoint=None):
        cap = cv2.VideoCapture(path)
        fps = cap.get(cv2.CAP_PROP_FPS) or 25.0
        step = max(1, int(round(fps * every_s)))
        added, i = [], 0
        base = os.path.splitext(os.path.basename(path))[0]
        while len(added) < max_frames:
            ok = cap.grab()
            if not ok:
                break
            if i % step == 0:
                ok, frame = cap.retrieve()
                if ok:
                    added.append(self.add_image(frame, name=f"{base}_t{i / fps:07.1f}s", viewpoint=viewpoint,
                                                t=i / fps, meta=dict(video=os.path.basename(path))))
            i += 1
        cap.release()
        return added

    def add_path(self, path, **kw):
        """Image, video or a whole folder (recursively)."""
        out = []
        if os.path.isdir(path):
            for dp, _, files in os.walk(path):
                for fn in sorted(files):
                    out += self.add_path(os.path.join(dp, fn), **kw)
        elif path.lower().endswith(IMG_EXT):
            out.append(self.add_image(path, **kw))
        elif path.lower().endswith(VID_EXT):
            out += self.add_video(path)
        return out

    # ------------------------------------------------------------------ analysis
    def analyse(self, detector, locator=None, conf=None, only_new=False, rules=None):
        """YOLO on every photo, localisation on the aircraft, severity, crops."""
        rules = rules or load_rules()
        conf = self.data["settings"].get("conf", 0.4) if conf is None else conf
        media = [m for m in self.data["media"] if not (only_new and m["analysed"])]
        with self.lock:
            if not only_new:
                self.data["detections"] = []
            self.data["status"] = "ANALYSING"
            self.data["progress"] = dict(done=0, total=len(media))
            self.save()
        t0 = _dt.datetime.now()
        for k, m in enumerate(media):
            img = cv2.imread(self.file(m["file"]))
            dets = detector.detect(img, conf=conf)
            ann = img.copy()
            for d in dets:
                loc = locator.locate(d["box"], m.get("pose")) if locator is not None else None
                sev, reason, review = assess(d["cls"], d["conf"], loc, rules)
                did = f"D{len(self.data['detections']) + 1:04d}"
                x0, y0, x1, y1 = [int(round(v)) for v in d["box"]]
                pad = max(12, int(0.25 * max(x1 - x0, y1 - y0)))
                crop = img[max(0, y0 - pad):y1 + pad, max(0, x0 - pad):x1 + pad]
                cfn = f"crops/{did}_{d['cls']}.jpg"
                cv2.imwrite(self.file(cfn), crop)
                zone = loc["zone"] if loc else (m.get("viewpoint") or self.data["aircraft"].get("zone") or "-")
                det = dict(id=did, media_id=m["id"], cls=d["cls"], label=LABELS[d["cls"]], raw_cls=d["raw_cls"],
                           conf=round(d["conf"], 4), box=[round(v, 1) for v in d["box"]], loc=loc, zone=zone,
                           severity=sev, reason=reason, review=review, crop=cfn, status="OPEN")
                self.data["detections"].append(det)
                col = CLS_COLOURS[d["cls"]]
                cv2.rectangle(ann, (x0, y0), (x1, y1), col, 3)
                txt = f"{did} {LABELS[d['cls']]} {d['conf']:.0%} {sev}"
                (tw, th), _ = cv2.getTextSize(txt, cv2.FONT_HERSHEY_SIMPLEX, 0.6, 2)
                cv2.rectangle(ann, (x0, max(0, y0 - th - 8)), (x0 + tw + 6, y0), col, -1)
                cv2.putText(ann, txt, (x0 + 3, y0 - 5), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
            cv2.imwrite(self.file("annotated", os.path.basename(m["file"])), ann, [cv2.IMWRITE_JPEG_QUALITY, 90])
            with self.lock:
                m["analysed"] = True
                m["n_detections"] = len(dets)
                self.data["progress"] = dict(done=k + 1, total=len(media))
                if (k + 1) % 5 == 0:
                    self.save()
        with self.lock:
            self.data["findings"] = group_findings(self.data["detections"])
            self.data["analysis"] = dict(
                model=os.path.relpath(detector.weights, ROOT) if detector.weights.startswith(ROOT) else detector.weights,
                model_card=detector.card, conf=conf, finished=_now(),
                seconds=round((_dt.datetime.now() - t0).total_seconds(), 1), n_images=len(media),
                ms_per_image=round(1000 * (_dt.datetime.now() - t0).total_seconds() / max(1, len(media)), 1))
            self.data["status"] = "ANALYSED"
            self.data["progress"] = None
            self.save()
        return self.data["detections"]

    # ------------------------------------------------------------------ summaries
    def active_findings(self):
        """Findings not rejected by the inspector (FALSE_POSITIVE)."""
        return [f for f in self.data["findings"] if f.get("status") != "FALSE_POSITIVE"]

    def summary(self):
        dets = self.data["detections"]
        fnd = self.active_findings()
        by_cls = {c: sum(1 for f in fnd if f["cls"] == c) for c in LABELS}
        by_sev = {s: sum(1 for f in fnd if f["severity"] == s) for s in LEVELS}
        return dict(images=len(self.data["media"]), analysed=sum(m["analysed"] for m in self.data["media"]),
                    detections=len(dets), findings=len(fnd), by_class=by_cls, by_severity=by_sev,
                    critical=by_sev["CRITICAL"] + by_sev["HIGH"],
                    rejected=len(self.data["findings"]) - len(fnd),
                    confirmed=sum(1 for f in fnd if f.get("status") == "CONFIRMED"),
                    zones=sorted({f["zone"] for f in fnd}))


def group_findings(dets, radius_m=1.0):
    """Merge detections of the same defect seen in several photos.

    With a pose: same class and within radius_m on the aircraft (radius ~ the
    navigation error at the photos). Without a pose every detection is its own
    finding. Detections whose ray hits the hangar floor, not the aircraft, are
    kept in the log (status OFF_AIRCRAFT) but never become findings."""
    findings = []
    for d in sorted(dets, key=lambda d: -d["conf"]):
        if d.get("loc") and not d["loc"].get("on_aircraft", True):
            d["status"] = "OFF_AIRCRAFT"
            continue
        match = None
        if d.get("loc"):
            p = np.array(d["loc"]["point_enu"])
            for f in findings:
                if f["cls"] == d["cls"] and f.get("point_enu") is not None and \
                        np.linalg.norm(np.array(f["point_enu"]) - p) < radius_m:
                    match = f
                    break
        if match:
            match["detections"].append(d["id"])
            match["media"] = sorted(set(match["media"] + [d["media_id"]]))
            if LEVELS.index(d["severity"]) > LEVELS.index(match["severity"]):
                match["severity"] = d["severity"]
            continue
        findings.append(dict(cls=d["cls"], label=d["label"], conf=d["conf"], severity=d["severity"],
                             zone=d["zone"], reason=d["reason"], review=d["review"],
                             point_enu=d["loc"]["point_enu"] if d.get("loc") else None,
                             body_fru=d["loc"]["body_fru"] if d.get("loc") else None,
                             description=d["loc"]["description"] if d.get("loc") else "",
                             size_mm=d["loc"]["size_mm"] if d.get("loc") else None,
                             best=d["id"], crop=d["crop"], detections=[d["id"]], media=[d["media_id"]],
                             status="OPEN"))
    order = {s: i for i, s in enumerate(reversed(LEVELS))}
    findings.sort(key=lambda f: (order[f["severity"]], f["zone"], -f["conf"]))
    for i, f in enumerate(findings, 1):
        f["id"] = f"F{i:03d}"
    return findings


def list_sessions(root=DEFAULT_SESSIONS):
    out = []
    if os.path.isdir(root):
        for d in sorted(os.listdir(root), reverse=True):
            if os.path.exists(os.path.join(root, d, "session.json")):
                try:
                    out.append(Session(os.path.join(root, d)))
                except (ValueError, OSError):
                    pass
    return out


def evaluate_against_ground_truth(session, gt_path, match_m=1.0):
    """Simulation only: compare findings with the defects seeded on the Gazebo
    aircraft (models/a320_airliner/seeded_defects_ground_truth.json)."""
    from uavinsp.surface_model import AircraftSurface
    with open(gt_path) as f:
        gt = json.load(f)["defects"]
    surf = AircraftSurface()
    fnd = [f for f in session.data["findings"] if f.get("point_enu")]
    used, rows = set(), []
    for g in gt:
        p = surf.to_enu(g["body_fru"])
        best, bd = None, 1e9
        for f in fnd:
            d = float(np.linalg.norm(np.array(f["point_enu"]) - p))
            if f["cls"] == g["cls"] and d < bd and f["id"] not in used:
                best, bd = f, d
        hit = best is not None and bd <= match_m
        if hit:
            used.add(best["id"])
        rows.append(dict(gt_id=g["id"], cls=g["cls"], zone=g["zone"], found=hit,
                         finding=best["id"] if hit else None, error_m=round(bd, 3) if hit else None))
    tp = sum(r["found"] for r in rows)
    res = dict(n_seeded=len(gt), detected=tp, recall=tp / len(gt) if gt else None,
               false_findings=len(session.data["findings"]) - len(used),
               precision=len(used) / len(session.data["findings"]) if session.data["findings"] else None,
               mean_loc_error_m=float(np.mean([r["error_m"] for r in rows if r["found"]])) if tp else None,
               max_loc_error_m=float(np.max([r["error_m"] for r in rows if r["found"]])) if tp else None,
               rows=rows)
    with session.lock:
        session.data["ground_truth_eval"] = res
        session.save()
    return res
