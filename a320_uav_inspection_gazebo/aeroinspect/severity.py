"""Screening severity of a detection (for prioritising the technician's work).

This is NOT an airworthiness disposition. Allowable damage limits are in the
aircraft type's Structural Repair Manual (SRM, chapter 51-57 per zone) and are
assessed by a certifying engineer with measured depth/length. The rules below
only rank findings so the most likely critical ones are checked first.
Thresholds can be changed in config/severity.json.
"""
import json
import os

LEVELS = ["LOW", "MEDIUM", "HIGH", "CRITICAL"]
PRIMARY_STRUCTURE = {"Left Wing", "Right Wing", "Tail", "Fuselage", "Nose"}

DEFAULT_RULES = {
    "crack":            {"base": "HIGH", "critical_if_length_mm_over": 25.0},
    "missing_fastener": {"base": "HIGH"},
    "corrosion":        {"base": "MEDIUM", "high_if_area_cm2_over": 100.0},
    "dent":             {"base": "MEDIUM", "high_if_diameter_mm_over": 150.0},
    "scratch":          {"base": "LOW", "medium_if_length_mm_over": 100.0},
    "paint_damage":     {"base": "LOW"},
    "other":            {"base": "LOW"},
    "review_below_confidence": 0.55,
}


def load_rules(path=None):
    path = path or os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                                "config", "severity.json")
    rules = dict(DEFAULT_RULES)
    if os.path.exists(path):
        with open(path) as f:
            rules.update(json.load(f))
    return rules


def _up(level, n=1):
    return LEVELS[min(len(LEVELS) - 1, LEVELS.index(level) + n)]


def assess(cls, conf, loc=None, rules=None):
    """Returns (severity, reason, needs_review)."""
    rules = rules or DEFAULT_RULES
    r = rules.get(cls, rules["other"])
    sev = r["base"]
    reasons = [f"{cls.replace('_', ' ')}: base {sev}"]
    if loc:
        w, h = loc["size_mm"]
        length = max(w, h)
        if cls == "crack" and length > r.get("critical_if_length_mm_over", 1e9):
            sev = "CRITICAL"
            reasons.append(f"length ~{length:.0f} mm > {r['critical_if_length_mm_over']:.0f} mm")
        if cls == "corrosion" and w * h / 100.0 > r.get("high_if_area_cm2_over", 1e9):
            sev = _up(sev)
            reasons.append(f"area ~{w * h / 100:.0f} cm2")
        if cls == "dent" and length > r.get("high_if_diameter_mm_over", 1e9):
            sev = _up(sev)
            reasons.append(f"diameter ~{length:.0f} mm, depth must be measured")
        if cls == "scratch" and length > r.get("medium_if_length_mm_over", 1e9):
            sev = _up(sev)
        if loc["zone"] in PRIMARY_STRUCTURE and sev == "LOW" and cls not in ("paint_damage", "other"):
            sev = "MEDIUM"
            reasons.append("primary structure")
    review = conf < rules.get("review_below_confidence", 0.55)
    if review:
        reasons.append(f"confidence {conf:.0%}: confirm visually")
    return sev, "; ".join(reasons), review
