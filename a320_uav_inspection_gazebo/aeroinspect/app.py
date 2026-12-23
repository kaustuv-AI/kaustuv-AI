#!/usr/bin/env python3
"""AeroInspect - inspection web app (ground station, or on the drone's companion
computer: open http://<drone-ip>:5000 from a laptop/tablet on its Wi-Fi).

    python3 -m aeroinspect.app            (or: python3 aeroinspect/app.py)

Works fully offline (no cloud API, no GPS): YOLOv8 runs locally on the CPU/GPU.
"""
import io
import json
import os
import shutil
import sys
import tempfile
import threading

if __package__ in (None, ""):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    __package__ = "aeroinspect"

from flask import (Flask, abort, jsonify, redirect, render_template, request,  # noqa: E402
                   send_file, send_from_directory, url_for)
from werkzeug.utils import secure_filename  # noqa: E402

from aeroinspect import report  # noqa: E402
from aeroinspect.detector import LABELS  # noqa: E402
from aeroinspect.pipeline import flight_path  # noqa: E402
from aeroinspect.session import (DEFAULT_SESSIONS, IMG_EXT, VID_EXT, Session,  # noqa: E402
                                 group_findings, list_sessions)
from aeroinspect.severity import LEVELS  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
SESSIONS = os.environ.get("AEROINSPECT_SESSIONS", DEFAULT_SESSIONS)
SAMPLES = os.path.join(HERE, "samples")

app = Flask(__name__, template_folder=os.path.join(HERE, "templates"), static_folder=os.path.join(HERE, "static"))
app.config["MAX_CONTENT_LENGTH"] = 2 * 1024 ** 3
_jobs = {}


def _session(sid):
    path = os.path.join(SESSIONS, secure_filename(sid))
    if not os.path.exists(os.path.join(path, "session.json")):
        abort(404)
    return Session(path)


def _save_uploads(s, files):
    added = 0
    tmp = tempfile.mkdtemp()
    try:
        for f in files:
            name = secure_filename(os.path.basename(f.filename or ""))
            if not name.lower().endswith(IMG_EXT + VID_EXT):
                continue
            p = os.path.join(tmp, name)
            f.save(p)
            added += len(s.add_path(p))
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    return added


def _analyse_job(sid, conf):
    s = Session(os.path.join(SESSIONS, sid))
    try:
        from aeroinspect.pipeline import process_session  # noqa: E402
        gt = None
        if s.data.get("media") and any(m.get("truth_pose") for m in s.data["media"]):
            gt = os.path.join(os.path.dirname(HERE), "models", "a320_airliner", "seeded_defects_ground_truth.json")
        process_session(s, conf=conf, ground_truth=gt, progress=lambda *a: None)
    except Exception as e:  # noqa: BLE001
        with s.lock:
            s.data["status"] = "ERROR"
            s.data["error"] = str(e)
            s.data["progress"] = None
            s.save()
    finally:
        _jobs.pop(sid, None)


# ------------------------------------------------------------------ pages
@app.route("/")
def index():
    sessions = list_sessions(SESSIONS)
    return render_template("index.html", sessions=sessions, labels=LABELS)


@app.route("/sessions", methods=["POST"])
def create_session():
    f = request.form
    aircraft = {k: f.get(k, "").strip() for k in ("aircraft_id", "registration", "type", "zone", "inspector",
                                                   "date", "location", "notes")}
    s = Session.create(aircraft=aircraft, root=SESSIONS, source="upload")
    s.data["settings"]["conf"] = float(f.get("conf", 40)) / 100.0
    s.save()
    _save_uploads(s, request.files.getlist("media"))
    if f.get("samples"):
        s.add_path(SAMPLES)
    return redirect(url_for("session_page", sid=s.id))


@app.route("/session/<sid>")
def session_page(sid):
    s = _session(sid)
    return render_template("session.html", s=s.data, summary=s.summary(), labels=LABELS, levels=LEVELS,
                           sev_hex=report.SEV_HEX, actions=report.ACTIONS)


@app.route("/session/<sid>/file/<path:rel>")
def session_file(sid, rel):
    s = _session(sid)
    return send_from_directory(s.path, rel)


@app.route("/session/<sid>/report.<fmt>")
def session_report(sid, fmt):
    s = _session(sid)
    if fmt not in ("docx", "html", "csv", "json", "png"):
        abort(404)
    files = report.generate(s, flight_path(s))
    key = {"png": "map"}.get(fmt, fmt)
    if fmt == "html":
        return redirect(url_for("session_file", sid=sid, rel="report/report.html"))
    return send_file(files[key], as_attachment=fmt != "png", download_name=os.path.basename(files[key]))


@app.route("/session/<sid>/download.zip")
def session_zip(sid):
    s = _session(sid)
    report.generate(s, flight_path(s))
    return send_file(io.BytesIO(report.make_zip(s)), mimetype="application/zip", as_attachment=True,
                     download_name=f"inspection_{s.id}.zip")


# ------------------------------------------------------------------ API
@app.route("/api/session/<sid>")
def api_session(sid):
    s = _session(sid)
    d = dict(s.data)
    d["summary"] = s.summary()
    d["running"] = sid in _jobs
    return jsonify(d)


@app.route("/api/session/<sid>/upload", methods=["POST"])
def api_upload(sid):
    s = _session(sid)
    n = _save_uploads(s, request.files.getlist("media"))
    if request.form.get("samples"):
        n += len(s.add_path(SAMPLES))
    return jsonify(added=n, media=len(s.data["media"]))


@app.route("/api/session/<sid>/analyze", methods=["POST"])
def api_analyze(sid):
    s = _session(sid)
    if sid in _jobs:
        return jsonify(ok=False, error="analysis already running"), 409
    conf = float((request.json or {}).get("conf", s.data["settings"].get("conf", 0.4)))
    with s.lock:
        s.data["settings"]["conf"] = conf
        s.data["status"] = "QUEUED"
        s.save()
    t = threading.Thread(target=_analyse_job, args=(sid, conf), daemon=True)
    _jobs[sid] = t
    t.start()
    return jsonify(ok=True)


@app.route("/api/session/<sid>/aircraft", methods=["POST"])
def api_aircraft(sid):
    s = _session(sid)
    with s.lock:
        s.data["aircraft"].update({k: str(v) for k, v in (request.json or {}).items()
                                   if k in s.data["aircraft"]})
        s.save()
    return jsonify(ok=True)


@app.route("/api/session/<sid>/finding/<fid>", methods=["POST"])
def api_finding(sid, fid):
    """Inspector review: CONFIRMED / FALSE_POSITIVE / OPEN, optional severity override."""
    s = _session(sid)
    body = request.json or {}
    with s.lock:
        for f in s.data["findings"]:
            if f["id"] == fid:
                if body.get("status") in ("OPEN", "CONFIRMED", "FALSE_POSITIVE"):
                    f["status"] = body["status"]
                if body.get("severity") in LEVELS:
                    f["severity"] = body["severity"]
                    f["reason"] += "; severity set by inspector"
                if "note" in body:
                    f["note"] = str(body["note"])[:500]
                s.save()
                return jsonify(ok=True, finding=f)
    abort(404)


@app.route("/api/session/<sid>/regroup", methods=["POST"])
def api_regroup(sid):
    s = _session(sid)
    with s.lock:
        s.data["findings"] = group_findings(s.data["detections"])
        s.save()
    return jsonify(ok=True)


@app.route("/api/ingest", methods=["POST"])
def api_ingest():
    """Drone -> ground station: one photo + its pose (multipart: image, meta JSON).
    meta = {"session": id (optional), "viewpoint": "...", "t": s,
            "pose": {"p_enu": [e,n,u], "euler_flu": [r,p,y]}, "aircraft": {...}, "camera": {...}}"""
    meta = json.loads(request.form.get("meta", "{}"))
    sid = meta.get("session")
    if sid and os.path.exists(os.path.join(SESSIONS, secure_filename(sid), "session.json")):
        s = _session(sid)
    else:
        s = Session.create(aircraft=meta.get("aircraft"), camera=meta.get("camera"),
                           navigation=meta.get("navigation"), root=SESSIONS, source="drone", sid=sid)
    f = request.files["image"]
    tmp = tempfile.mkdtemp()
    try:
        p = os.path.join(tmp, secure_filename(f.filename or "capture.jpg"))
        f.save(p)
        m = s.add_image(p, pose=meta.get("pose"), viewpoint=meta.get("viewpoint"), t=meta.get("t"))
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    return jsonify(session=s.id, media=m["id"])


@app.route("/api/model")
def api_model():
    from aeroinspect.detector import DEFAULT_WEIGHTS
    card = os.path.splitext(DEFAULT_WEIGHTS)[0] + "_model_card.json"
    return jsonify(weights_present=os.path.exists(DEFAULT_WEIGHTS),
                   card=json.load(open(card)) if os.path.exists(card) else None)


def main():
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=5000)
    a = ap.parse_args()
    os.makedirs(SESSIONS, exist_ok=True)
    print(f"AeroInspect on http://{a.host}:{a.port}  (sessions in {SESSIONS})")
    app.run(host=a.host, port=a.port, threaded=True)


if __name__ == "__main__":
    main()
