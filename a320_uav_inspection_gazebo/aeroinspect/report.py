"""Inspection report: aircraft map (PNG), Word (DOCX), HTML, CSV and ZIP."""
import csv
import html
import io
import json
import os
import zipfile

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.patches import Ellipse, Polygon, Rectangle  # noqa: E402

from uavinsp.aircraft import A320  # noqa: E402

from .detector import LABELS  # noqa: E402
from .severity import LEVELS  # noqa: E402

SEV_HEX = {"LOW": "#4caf50", "MEDIUM": "#ffc107", "HIGH": "#ff7800", "CRITICAL": "#e62828"}
CLS_MARK = {"crack": "X", "dent": "o", "corrosion": "s", "missing_fastener": "D", "scratch": "^",
            "paint_damage": "v", "other": "P"}
DISCLAIMER = (
    "This report is produced by an automated UAV visual-inspection system and is a SCREENING aid. "
    "Detections are made by a neural network and may be missed or false. Every finding must be "
    "verified on the aircraft by qualified personnel and dispositioned against the aircraft type's "
    "Structural Repair Manual / Aircraft Maintenance Manual. Severity levels rank findings for "
    "priority only and are not airworthiness decisions.")


# --------------------------------------------------------------------------- map
def aircraft_map(session, path, show_path=None):
    """Top view of the A320 (nose up) with every finding, coloured by severity."""
    L, R = A320["length"], A320["fuselage_diameter"] / 2
    half = A320["wingspan"] / 2
    fig, ax = plt.subplots(figsize=(7.5, 8.2))
    grey = "#c9ced6"
    # in plot coords: x = right [m], y = fwd [m]
    ax.add_patch(Rectangle((-R, -L / 2 + 3), 2 * R, L - 6, color=grey))
    ax.add_patch(Ellipse((0, L / 2 - 3), 2 * R, 6, color=grey))
    ax.add_patch(Ellipse((0, -L / 2 + 3), 1.6 * R, 6, color=grey))
    root, tip = np.array([R * 0.95, 0.0]), np.array([half, A320["wing_tip_x"]])
    d = (tip - root) / np.linalg.norm(tip - root)
    nrm = np.array([-d[1], d[0]]) * 1.9
    for s in (1, -1):
        sc = np.array([s, 1])
        ax.add_patch(Polygon([(root + nrm) * sc, (tip + nrm) * sc, (tip - nrm) * sc, (root - nrm) * sc], color=grey))
        ax.add_patch(Rectangle((s * A320["engine_y"] - 1, 2.8 - 2.1), 2, 4.2, color="#8a9099"))
    ax.add_patch(Rectangle((-A320["htail_span"] / 2, -L / 2 + 3 - 0.8 - 1.5), A320["htail_span"], 3, color=grey))
    ax.add_patch(Rectangle((-0.175, -L / 2 + 1.5), 0.35, 5.5, color="#7d8590"))
    if show_path is not None and len(show_path):
        ax.plot(show_path[:, 0], show_path[:, 1], color="#3d7bd9", lw=1, alpha=0.6, label="drone path")
    for f in session.active_findings():
        if f.get("body_fru") is None:
            continue
        fwd, right, _ = f["body_fru"]
        ax.scatter(right, fwd, s=140, marker=CLS_MARK.get(f["cls"], "o"), c=SEV_HEX[f["severity"]],
                   edgecolors="black", linewidths=0.8, zorder=5)
        ax.annotate(f["id"], (right, fwd), xytext=(7, 6), textcoords="offset points", fontsize=8, weight="bold")
    gt = session.data.get("ground_truth_eval")
    for c, m in CLS_MARK.items():
        if any(f["cls"] == c for f in session.active_findings()):
            ax.scatter([], [], marker=m, c="white", edgecolors="black", label=LABELS[c])
    for s in LEVELS:
        ax.scatter([], [], marker="s", c=SEV_HEX[s], label=s)
    ax.set_xlim(-half - 3, half + 3)
    ax.set_ylim(-L / 2 - 4, L / 2 + 4)
    ax.set_aspect("equal")
    ax.set_xlabel("right of centre-line [m]")
    ax.set_ylabel("forward of mid-fuselage [m]   (nose up)")
    ttl = f"{session.data['aircraft'].get('registration') or ''} defect map - {len(session.active_findings())} findings"
    if gt:
        ttl += f"  (seeded defects found {gt['detected']}/{gt['n_seeded']})"
    ax.set_title(ttl, fontsize=10)
    ax.grid(alpha=0.25)
    ax.legend(loc="lower left", fontsize=7, ncol=2, framealpha=0.9)
    fig.tight_layout()
    fig.savefig(path, dpi=140)
    plt.close(fig)
    return path


def _media(session, mid):
    return next(m for m in session.data["media"] if m["id"] == mid)


def _det(session, did):
    return next(d for d in session.data["detections"] if d["id"] == did)


def _size_txt(f):
    if not f.get("size_mm"):
        return "-"
    w, h = f["size_mm"]
    return f"~{w:.0f} x {h:.0f} mm"


ACTIONS = {"CRITICAL": "Ground aircraft until assessed - NDT + SRM check",
           "HIGH": "Engineering assessment before next flight",
           "MEDIUM": "Measure and assess at this check",
           "LOW": "Record; monitor at next inspection"}


# --------------------------------------------------------------------------- CSV
def write_csv(session, path):
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["finding", "type", "severity", "confidence", "zone", "location", "size", "fwd_m", "right_m",
                    "up_m", "photos", "inspector_status", "recommended_action"])
        for fd in session.active_findings():
            b = fd.get("body_fru") or [None] * 3
            w.writerow([fd["id"], fd["label"], fd["severity"], f"{fd['conf']:.2f}", fd["zone"], fd["description"],
                        _size_txt(fd), *(f"{v:.2f}" if v is not None else "" for v in b),
                        " ".join(fd["media"]), fd.get("status", "OPEN"), ACTIONS[fd["severity"]]])
    return path


# --------------------------------------------------------------------------- DOCX
def write_docx(session, path, map_png):
    from docx import Document
    from docx.enum.table import WD_TABLE_ALIGNMENT
    from docx.enum.text import WD_ALIGN_PARAGRAPH
    from docx.oxml import OxmlElement
    from docx.oxml.ns import qn
    from docx.shared import Cm, Pt, RGBColor

    D = session.data
    S = session.summary()
    doc = Document()
    import datetime as _dt
    cp = doc.core_properties
    cp.title = f"UAV visual inspection report {session.data['aircraft'].get('registration') or session.id}"
    cp.author = session.data["aircraft"].get("inspector") or "AeroInspect"
    cp.comments = "UAV visual inspection - screening report"
    cp.created = cp.modified = _dt.datetime.now()
    cp.last_modified_by = cp.author
    sec = doc.sections[0]
    sec.left_margin = sec.right_margin = Cm(1.8)
    sec.top_margin = sec.bottom_margin = Cm(1.6)
    st = doc.styles["Normal"]
    st.font.name = "Calibri"
    st.font.size = Pt(10)

    def shade(cell, hexcol):
        tcPr = cell._tc.get_or_add_tcPr()
        shd = OxmlElement("w:shd")
        shd.set(qn("w:val"), "clear")
        shd.set(qn("w:color"), "auto")
        shd.set(qn("w:fill"), hexcol.lstrip("#"))
        tcPr.append(shd)

    def table(rows, header=True, widths=None, style="Light Grid Accent 1"):
        t = doc.add_table(rows=len(rows), cols=len(rows[0]))
        t.style = style
        t.alignment = WD_TABLE_ALIGNMENT.CENTER
        for i, row in enumerate(rows):
            for j, v in enumerate(row):
                c = t.cell(i, j)
                c.text = "" if v is None else str(v)
                for p in c.paragraphs:
                    for r in p.runs:
                        r.font.size = Pt(9)
                        r.bold = header and i == 0
                if widths:
                    c.width = Cm(widths[j])
        return t

    # ---- title
    h = doc.add_heading("UAV Aircraft Visual Inspection Report", 0)
    h.alignment = WD_ALIGN_PARAGRAPH.CENTER
    p = doc.add_paragraph()
    p.alignment = WD_ALIGN_PARAGRAPH.CENTER
    r = p.add_run(f"Report {D['id']}   |   {D['analysis'].get('finished', D['created'])}   |   "
                  f"Navigation: GPS-denied (aircraft-relative)")
    r.font.size = Pt(9)
    r.font.color.rgb = RGBColor(0x55, 0x55, 0x55)

    A = D["aircraft"]
    doc.add_heading("1. Aircraft and inspection", 1)
    table([["Aircraft ID", A.get("aircraft_id"), "Registration / tail no.", A.get("registration")],
           ["Aircraft type", A.get("type"), "Inspection zone", A.get("zone")],
           ["Inspector", A.get("inspector"), "Date", A.get("date")],
           ["Location", A.get("location"), "Source", "UAV flight" if D.get("source") == "drone" else "Uploaded media"],
           ["Notes", A.get("notes"), "Session", D["id"]]], header=False, widths=[3.5, 5, 4, 5])

    # ---- summary
    doc.add_heading("2. Summary", 1)
    n_crit = S["by_severity"]["CRITICAL"]
    n_high = S["by_severity"]["HIGH"]
    verdict = ("NO DEFECTS DETECTED in the inspected areas." if S["findings"] == 0 else
               f"{S['findings']} finding(s) - {n_crit} CRITICAL, {n_high} HIGH - require engineering assessment.")
    p = doc.add_paragraph()
    r = p.add_run(verdict)
    r.bold = True
    r.font.size = Pt(12)
    r.font.color.rgb = RGBColor(0xC6, 0x28, 0x28) if (n_crit + n_high) else RGBColor(0x2E, 0x7D, 0x32)
    rows = [["Images", "Detections", "Unique findings"] + [LABELS[c] for c in ("crack", "dent", "missing_fastener", "corrosion")]]
    rows.append([S["images"], S["detections"], S["findings"]] +
                [S["by_class"][c] for c in ("crack", "dent", "missing_fastener", "corrosion")])
    table(rows)
    doc.add_paragraph()
    t = table([LEVELS, [S["by_severity"][s] for s in LEVELS]])
    for j, s in enumerate(LEVELS):
        shade(t.cell(0, j), SEV_HEX[s])

    # ---- method
    doc.add_heading("3. Method", 1)
    nav = D.get("navigation") or {}
    an = D.get("analysis") or {}
    card = an.get("model_card") or {}
    cam = D.get("camera") or {}
    rows = [["Item", "Value"],
            ["Navigation", nav.get("mode", "n/a (uploaded media)")],
            ["GNSS", nav.get("gnss", "-")],
            ["Path planning / control", (D.get("mission") or {}).get("planner", "-") + " / " +
             (D.get("mission") or {}).get("controller", "-")],
            ["Required stand-off from aircraft", f"{nav['required_separation_m']} m" if "required_separation_m" in nav else "-"],
            ["Navigation error (RMS / max)", f"{nav['nav_error_rms_m']:.2f} / {nav['nav_error_max_m']:.2f} m"
             if "nav_error_rms_m" in nav else "-"],
            ["Min. distance to aircraft flown", f"{nav.get('true_min_clearance_m', nav.get('min_clearance_m', 0)):.2f} m"
             if nav.get("min_clearance_m") is not None else "-"],
            ["Camera", f"{cam.get('width', '?')} x {cam.get('height', '?')} px, nadir" if cam else "-"],
            ["Defect detector", f"YOLOv8 ({an.get('model', '-')}) - classes: {', '.join(card.get('classes', [])) or '-'}"],
            ["Detector validation (mAP50 / precision / recall)",
             f"{card['mAP50']:.3f} / {card['precision']:.3f} / {card['recall']:.3f} on {os.path.basename(os.path.dirname(card.get('trained_on', '')))}"
             if card.get("mAP50") is not None else "-"],
            ["Confidence threshold", f"{an.get('conf', D['settings'].get('conf', 0.4)):.2f}"],
            ["Processing", f"{an.get('n_images', 0)} images, {an.get('ms_per_image', 0):.0f} ms/image on the companion computer"]]
    table(rows, widths=[6, 11.5])

    # ---- map
    doc.add_heading("4. Defect map", 1)
    if os.path.exists(map_png):
        doc.add_picture(map_png, width=Cm(13))
        doc.paragraphs[-1].alignment = WD_ALIGN_PARAGRAPH.CENTER

    # ---- register
    doc.add_heading("5. Findings register", 1)
    active = session.active_findings()
    rows = [["ID", "Type", "Zone", "Location on aircraft", "Size", "Conf.", "Severity", "Action"]]
    for f in active:
        st_ = " - confirmed" if f.get("status") == "CONFIRMED" else (" (review)" if f["review"] else "")
        rows.append([f["id"], f["label"], f["zone"], f["description"] or "-", _size_txt(f), f"{f['conf']:.0%}",
                     f["severity"] + st_, ACTIONS[f["severity"]]])
    if len(rows) == 1:
        rows.append(["-", "No defects detected", "", "", "", "", "", ""])
    t = table(rows, widths=[1.2, 2.2, 2.2, 4.4, 2.2, 1.3, 1.9, 3.6])
    for i, f in enumerate(active, 1):
        shade(t.cell(i, 6), SEV_HEX[f["severity"]])
    if S["rejected"]:
        doc.add_paragraph(f"{S['rejected']} detection group(s) were rejected by the inspector as false positives "
                          "and are not listed.")

    # ---- details
    if active:
        doc.add_heading("6. Finding details", 1)
    for f in active:
        doc.add_heading(f"{f['id']} - {f['label']} - {f['severity']}", 2)
        best = _det(session, f["best"])
        m = _media(session, best["media_id"])
        tbl = doc.add_table(rows=1, cols=2)
        c0, c1 = tbl.cell(0, 0), tbl.cell(0, 1)
        c0.width, c1.width = Cm(6.5), Cm(11)
        c0.paragraphs[0].add_run().add_picture(session.file(f["crop"]), width=Cm(6))
        ann = session.file("annotated", os.path.basename(m["file"]))
        if os.path.exists(ann):
            c1.paragraphs[0].add_run().add_picture(ann, width=Cm(10.5))
        lines = [f"Zone: {f['zone']}", f"Location: {f['description'] or 'not localised (no pose)'}",
                 f"Estimated size: {_size_txt(f)}", f"Confidence: {f['conf']:.0%} (model class '{best['raw_cls']}')",
                 f"Seen in {len(f['media'])} photo(s): {', '.join(f['media'])}", f"Rule: {f['reason']}",
                 f"Recommended action: {ACTIONS[f['severity']]}"]
        if best.get("loc"):
            lines.insert(3, f"Range {best['loc']['range_m']:.1f} m, GSD {best['loc']['gsd_mm']:.1f} mm/px")
        for ln in lines:
            doc.add_paragraph(ln, style="List Bullet")

    # ---- photo log
    doc.add_heading("7. Photo log", 1)
    rows = [["Photo", "View-point / source", "t [s]", "Drone position E, N, U [m] (aircraft frame)", "Detections"]]
    for m in D["media"]:
        pos = ", ".join(f"{v:.1f}" for v in m["pose"]["p_enu"]) if m.get("pose") else "-"
        rows.append([m["id"], m.get("viewpoint") or m["name"], f"{m['t']:.1f}" if m.get("t") is not None else "-",
                     pos, m.get("n_detections", "-")])
    table(rows, widths=[1.6, 4.5, 1.5, 7, 2.2])

    gt = D.get("ground_truth_eval")
    if gt:
        doc.add_heading("8. Simulation check against seeded defects", 1)
        doc.add_paragraph(f"Seeded defects found: {gt['detected']}/{gt['n_seeded']} (recall {gt['recall']:.0%}); "
                          f"precision {gt['precision']:.0%}; localisation error mean "
                          f"{gt['mean_loc_error_m'] or 0:.2f} m, max {gt['max_loc_error_m'] or 0:.2f} m.")
        rows = [["Seeded", "Type", "Zone", "Found", "Finding", "Position error [m]"]]
        for r_ in gt["rows"]:
            rows.append([r_["gt_id"], r_["cls"], r_["zone"], "yes" if r_["found"] else "NO", r_["finding"] or "-",
                         r_["error_m"] if r_["error_m"] is not None else "-"])
        table(rows)

    doc.add_heading("Limitations and sign-off", 1)
    doc.add_paragraph(DISCLAIMER)
    table([["Role", "Name", "Signature", "Date"], ["Inspector (UAV operator)", A.get("inspector") or "", "", ""],
           ["Certifying engineer (B1/B2)", "", "", ""]], widths=[5, 5, 4, 3])
    doc.save(path)
    return path


# --------------------------------------------------------------------------- HTML
def write_html(session, path, map_png):
    D, S = session.data, session.summary()
    e = html.escape
    rows = "".join(
        f"<tr><td>{f['id']}</td><td>{e(f['label'])}</td><td>{e(f['zone'])}</td><td>{e(f['description'] or '-')}</td>"
        f"<td>{_size_txt(f)}</td><td>{f['conf']:.0%}</td><td style='background:{SEV_HEX[f['severity']]}'>"
        f"{f['severity']}{' (review)' if f['review'] else ''}</td><td>{ACTIONS[f['severity']]}</td>"
        f"<td><img src='../{f['crop']}' height='70'></td></tr>" for f in session.active_findings()) or \
        "<tr><td colspan='9'>No defects detected</td></tr>"
    imgs = "".join(
        f"<figure><img src='../annotated/{os.path.basename(m['file'])}' width='420'><figcaption>{m['id']} "
        f"{e(m.get('viewpoint') or m['name'])} - {m.get('n_detections', 0)} detection(s)</figcaption></figure>"
        for m in D["media"])
    A = D["aircraft"]
    nav = D.get("navigation") or {}
    gt = D.get("ground_truth_eval")
    gt_html = (f"<h2>Simulation check</h2><p>Seeded defects found {gt['detected']}/{gt['n_seeded']}, "
               f"precision {gt['precision']:.0%}, mean localisation error {gt['mean_loc_error_m'] or 0:.2f} m</p>") if gt else ""
    cards = "".join(f"<div class='card'><b>{S['by_class'][c]}</b><span>{LABELS[c]}</span></div>"
                    for c in ("crack", "dent", "missing_fastener", "corrosion"))
    doc = f"""<!DOCTYPE html><html><head><meta charset='utf-8'><title>Inspection report {D['id']}</title>
<style>body{{font-family:Segoe UI,Arial,sans-serif;margin:24px;color:#1d2433}} table{{border-collapse:collapse;width:100%}}
td,th{{border:1px solid #ccd;padding:5px 7px;font-size:13px;vertical-align:middle}} th{{background:#24324d;color:#fff}}
.card{{display:inline-block;border:1px solid #ccd;border-radius:8px;padding:10px 18px;margin:4px;text-align:center}}
.card b{{display:block;font-size:26px}} figure{{display:inline-block;margin:6px}} figcaption{{font-size:12px}}
.disc{{background:#fff4e0;border-left:4px solid #ff9800;padding:10px}}</style></head><body>
<h1>UAV Aircraft Visual Inspection Report</h1>
<table><tr><th>Aircraft ID</th><td>{e(A.get('aircraft_id', ''))}</td><th>Registration</th><td>{e(A.get('registration', ''))}</td></tr>
<tr><th>Type</th><td>{e(A.get('type', ''))}</td><th>Zone</th><td>{e(A.get('zone', ''))}</td></tr>
<tr><th>Inspector</th><td>{e(A.get('inspector', ''))}</td><th>Date</th><td>{e(A.get('date', ''))}</td></tr>
<tr><th>Location</th><td>{e(A.get('location', ''))}</td><th>Navigation</th><td>{e(nav.get('mode', '-'))}</td></tr></table>
<h2>Summary</h2>{cards}<p><b>{S['findings']}</b> findings: {', '.join(f"{S['by_severity'][s]} {s}" for s in reversed(LEVELS))}</p>
<h2>Defect map</h2><img src='{os.path.basename(map_png)}' width='560'>
<h2>Findings register</h2><table><tr><th>ID</th><th>Type</th><th>Zone</th><th>Location</th><th>Size</th><th>Conf.</th>
<th>Severity</th><th>Action</th><th>Close-up</th></tr>{rows}</table>{gt_html}
<h2>Photos</h2>{imgs}<p class='disc'>{DISCLAIMER}</p></body></html>"""
    with open(path, "w") as f:
        f.write(doc)
    return path


# --------------------------------------------------------------------------- all
def generate(session, flight_path_enu=None):
    out = session.file("report")
    os.makedirs(out, exist_ok=True)
    base = f"inspection_report_{session.data['aircraft'].get('registration') or session.id}".replace(" ", "_")
    map_png = aircraft_map(session, os.path.join(out, "defect_map.png"), flight_path_enu)
    files = dict(map=map_png,
                 docx=write_docx(session, os.path.join(out, base + ".docx"), map_png),
                 html=write_html(session, os.path.join(out, "report.html"), map_png),
                 csv=write_csv(session, os.path.join(out, "findings.csv")))
    with open(os.path.join(out, "findings.json"), "w") as f:
        json.dump(dict(aircraft=session.data["aircraft"], summary=session.summary(),
                       findings=session.data["findings"]), f, indent=2, default=float)
    files["json"] = os.path.join(out, "findings.json")
    with session.lock:
        session.data["report"] = {k: os.path.relpath(v, session.path) for k, v in files.items()}
        session.save()
    return files


def make_zip(session):
    """Whole session (report, annotated photos, crops, originals, JSON) as bytes."""
    buf = io.BytesIO()
    with zipfile.ZipFile(buf, "w", zipfile.ZIP_DEFLATED) as z:
        for sub in ("report", "annotated", "crops", "media"):
            d = session.file(sub)
            for fn in sorted(os.listdir(d)) if os.path.isdir(d) else []:
                z.write(os.path.join(d, fn), f"{session.id}/{sub}/{fn}")
        z.write(session.file("session.json"), f"{session.id}/session.json")
    return buf.getvalue()
