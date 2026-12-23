#!/usr/bin/env python3
"""Generate models/a320_airliner/model.sdf from uavinsp/aircraft.py.

The aircraft is built from simple primitives (cylinder, ellipsoid, box) at the
real A320 scale, so no external mesh / internet download is needed. Green
spheres mark the four inspection features, like the MATLAB figure.

SDF model frame: x = forward (nose), y = LEFT, z = up (Gazebo convention).
"""
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
from uavinsp.aircraft import A320, INSPECTION_POINTS  # noqa: E402

# ---------------------------------------------------------------------------
# Seeded defects for the simulated inspection (ground truth for the YOLO +
# localisation test). (class, fwd [m], right [m], size [m]) in the aircraft
# body frame; the height is found by ray-casting onto the skin. Sizes are
# exaggerated w.r.t. real damage so that they are visible to the 1280x960
# simulated camera from the 6-12 m stand-off used by the planner.
# ---------------------------------------------------------------------------
SEEDED_DEFECTS = [
    ("dent",             17.0, -0.5, 0.55),     # nose (radome area)
    ("crack",            16.3,  0.7, 0.60),
    ("corrosion",        -5.0, -15.2, 0.70),    # left wing, outboard
    ("missing_fastener", -6.4, -16.6, 0.30),
    ("crack",            -5.6,  15.8, 0.70),    # right wing, outboard
    ("dent",             -4.6,  14.6, 0.60),
    ("corrosion",       -16.4,  -3.8, 0.90),    # tailplane
    ("crack",           -16.8,   4.2, 0.90),
]

WHITE = "0.95 0.95 0.95 1"
GREY = "0.75 0.77 0.80 1"
DARK = "0.25 0.25 0.28 1"
BLUE = "0.08 0.20 0.55 1"
GREEN = "0.1 0.9 0.2 1"


def material(rgba):
    return (f"<material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse>"
            f"<specular>0.3 0.3 0.3 1</specular></material>")


def part(name, geom, pose, rgba, collide=True):
    pose_s = " ".join(f"{v:.4f}" for v in pose)
    col = (f"<collision name='{name}_col'><pose>{pose_s}</pose>"
           f"<geometry>{geom}</geometry></collision>") if collide else ""
    return (f"<visual name='{name}'><pose>{pose_s}</pose><geometry>{geom}</geometry>"
            f"{material(rgba)}</visual>{col}")


def cyl(r, length):
    return f"<cylinder><radius>{r}</radius><length>{length}</length></cylinder>"


def box(x, y, z):
    return f"<box><size>{x} {y} {z}</size></box>"


def ellipsoid(a, b, c):
    return f"<ellipsoid><radii>{a} {b} {c}</radii></ellipsoid>"


def sphere(r):
    return f"<sphere><radius>{r}</radius></sphere>"


def build(with_defects=True):
    L, R = A320["length"], A320["fuselage_diameter"] / 2.0
    zc = A320["fuselage_axis_z"]
    half_span = A320["wingspan"] / 2.0
    cone = 3.0                         # nose / tail cone length
    body = L - 2 * cone                # cylindrical section
    p = []
    # fuselage: cylinder + ellipsoid nose and tail cone
    p.append(part("fuselage", cyl(R, body), (0, 0, zc, 0, math.pi / 2, 0), WHITE))
    p.append(part("nose", ellipsoid(cone, R, R * 0.92), (body / 2, 0, zc, 0, 0, 0), WHITE))
    p.append(part("tailcone", ellipsoid(cone, R * 0.8, R * 0.8), (-body / 2, 0, zc + 0.3, 0, 0, 0), WHITE))
    p.append(part("cockpit_windows", box(0.6, 2.6, 0.45), (body / 2 + 1.7, 0, zc + 0.9, 0, 0.5, 0), DARK, False))
    # swept wings (one box per side along the mid-chord line)
    root = (0.0, R * 0.95)
    tip = (A320["wing_tip_x"], half_span)
    dx, dy = tip[0] - root[0], tip[1] - root[1]
    span_len = math.hypot(dx, dy)
    for side, s in (("left", 1), ("right", -1)):
        cx, cy = (root[0] + tip[0]) / 2, s * (root[1] + tip[1]) / 2
        yaw = math.atan2(s * dy, dx)
        p.append(part(f"wing_{side}", box(span_len, 3.8, 0.35),
                      (cx, cy, A320["wing_z"], 0, 0, yaw), GREY))
        p.append(part(f"sharklet_{side}", box(1.2, 0.15, 2.4),
                      (tip[0] - 0.3, s * (half_span - 0.1), A320["wing_z"] + 1.2, 0, 0, 0), BLUE))
        ey = s * A320["engine_y"]
        p.append(part(f"engine_{side}", cyl(1.0, 4.2), (2.8, ey, 1.75, 0, math.pi / 2, 0), DARK))
        p.append(part(f"pylon_{side}", box(2.5, 0.3, 0.9), (2.0, ey, 2.55, 0, 0, 0), GREY))
        p.append(part(f"main_gear_{side}", cyl(0.15, 1.2), (-1.0, s * 3.8, 0.9, 0, 0, 0), DARK))
        p.append(part(f"main_wheel_{side}", cyl(0.57, 0.5), (-1.0, s * 3.8, 0.57, math.pi / 2, 0, 0), DARK))
    # empennage
    fin_h = A320["height"] - (zc + R)
    sweep = 0.6                        # fin leading-edge sweep [rad]
    p.append(part("vertical_stabilizer", box(4.6, 0.35, fin_h / math.cos(sweep)),
                  (-L / 2 + 1.5 + fin_h / 2 * math.tan(sweep), 0, zc + R + fin_h / 2, 0, -sweep, 0), BLUE))
    p.append(part("horizontal_stabilizer", box(3.0, A320["htail_span"], 0.25),
                  (-body / 2 - 0.8, 0, zc + 1.2, 0, 0, 0), GREY))
    # nose gear
    p.append(part("nose_gear", cyl(0.12, 1.4), (body / 2 - 2.5, 0, 0.7, 0, 0, 0), DARK))
    p.append(part("nose_wheel", cyl(0.38, 0.4), (body / 2 - 2.5, 0, 0.38, math.pi / 2, 0, 0), DARK))
    # inspection feature markers (visual only), body y=right -> SDF y=left
    seen = set()
    for ip in INSPECTION_POINTS:
        if ip.name in seen:
            continue
        seen.add(ip.name)
        tag = ip.name.lower().replace(" ", "_")
        p.append(part(f"marker_{tag}", sphere(0.45), (ip.fwd, -ip.right, ip.z + 0.3, 0, 0, 0), GREEN, False))

    if with_defects:
        p += defect_decals()

    links = "\n      ".join(p)
    return f"""<?xml version="1.0"?>
<!-- GENERATED by tools/make_a320_model.py - edit that script, not this file -->
<sdf version="1.9">
  <model name="a320_airliner">
    <static>true</static>
    <link name="body">
      {links}
    </link>
  </model>
</sdf>
"""


CONFIG = """<?xml version="1.0"?>
<model>
  <name>a320_airliner</name>
  <version>1.0</version>
  <sdf version="1.9">model.sdf</sdf>
  <description>Primitive-shape Airbus A320 at 1:1 scale with inspection markers.</description>
</model>
"""

def _rpy(Rm):
    """Rotation matrix -> SDF roll, pitch, yaw (ZYX)."""
    pitch = -math.asin(max(-1.0, min(1.0, Rm[2, 0])))
    roll = math.atan2(Rm[2, 1], Rm[2, 2])
    yaw = math.atan2(Rm[1, 0], Rm[0, 0])
    return roll, pitch, yaw


_GT = []


def defect_decals():
    """Thin textured boxes glued on the skin, one per seeded defect."""
    import cv2
    from aeroinspect.synthetic_defects import defect_panel
    from uavinsp.surface_model import AircraftSurface
    surf = AircraftSurface(heading_deg=0.0)       # model frame = aircraft body (heading 0: fwd = N)
    tex_dir = os.path.join(ROOT, "models", "a320_airliner", "materials", "textures")
    os.makedirs(tex_dir, exist_ok=True)
    out = []
    _GT.clear()
    for i, (cls, fwd, right, size) in enumerate(SEEDED_DEFECTS, 1):
        top = surf.to_enu((fwd, right, 30.0))
        hit = surf.raycast(top, np.array([0.0, 0.0, -1.0]))
        pt = hit["point"]
        e = 1e-3
        n = np.array([(surf.sdf(pt + d) - surf.sdf(pt - d)) / (2 * e) for d in np.eye(3) * e])
        n /= np.linalg.norm(n)
        # decal frame in SDF model coordinates (x fwd, y LEFT, z up)
        n_m = np.array([surf.to_body(n)[0], -surf.to_body(n)[1], surf.to_body(n)[2]])
        x_m = np.array([1.0, 0.0, 0.0]) - n_m[0] * n_m
        x_m /= np.linalg.norm(x_m)
        y_m = np.cross(n_m, x_m)
        Rm = np.column_stack([x_m, y_m, n_m])
        roll, pitch, yaw = _rpy(Rm)
        c_m = np.array([fwd, -right, pt[2]]) + n_m * 0.015
        side = max(0.8, 2.2 * size)
        colour = (242, 242, 242) if hit["zone"] in ("Nose", "Fuselage") else (204, 196, 191)
        ppm = min(600.0, 900.0 / side)
        big, boxes = defect_panel(2 * side, 2 * side, ppm, colour, [(cls, side, side, size)], seed=100 + i)
        x0, y0, x1, y1 = boxes[0][1:]
        cx, cy, hw = (x0 + x1) // 2, (y0 + y1) // 2, int(side * ppm / 2)
        tex = big[cy - hw:cy + hw, cx - hw:cx + hw]
        fn = f"defect_{i:02d}_{cls}.jpg"
        cv2.imwrite(os.path.join(tex_dir, fn), tex, [cv2.IMWRITE_JPEG_QUALITY, 90])
        pose = (*c_m, roll, pitch, yaw)
        pose_s = " ".join(f"{v:.4f}" for v in pose)
        out.append(f"<visual name='defect_{i:02d}'><pose>{pose_s}</pose>"
                   f"<geometry><box><size>{side:.3f} {side:.3f} 0.004</size></box></geometry>"
                   f"<material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse>"
                   f"<specular>0.2 0.2 0.2 1</specular><pbr><metal>"
                   f"<albedo_map>model://a320_airliner/materials/textures/{fn}</albedo_map>"
                   f"<metalness>0.0</metalness><roughness>0.7</roughness></metal></pbr></material></visual>")
        ext = [(x1 - x0) / ppm, (y1 - y0) / ppm]
        _GT.append(dict(id=i, cls=cls, zone=hit["zone"], part=hit["part"], size_m=size,
                        extent_m=[round(v, 3) for v in ext],
                        body_fru=[fwd, right, round(float(pt[2]), 3)],
                        texture=fn, decal_side_m=side))
    return out


if __name__ == "__main__":
    out = os.path.join(ROOT, "models", "a320_airliner")
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, "model.sdf"), "w") as f:
        f.write(build("--no-defects" not in sys.argv))
    if _GT:
        with open(os.path.join(out, "seeded_defects_ground_truth.json"), "w") as f:
            json.dump(dict(frame="aircraft body: fwd, right, up [m]; origin mid-fuselage on ground",
                           defects=_GT), f, indent=2)
    with open(os.path.join(out, "model.config"), "w") as f:
        f.write(CONFIG)
    print("wrote", out)
