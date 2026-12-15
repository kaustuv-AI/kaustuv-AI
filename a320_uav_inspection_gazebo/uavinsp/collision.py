"""Collision model of the parked A320 for path planning.

The aircraft is approximated by convex primitives that match the Gazebo model
(tools/make_a320_model.py): capsules for the fuselage and engines, oriented
boxes for wings, winglets, fin and tailplane. Every primitive gives an exact
signed distance, so the planner can ask "how far is this point from the
aircraft surface?" (clearance) instead of only "is it inside?".

Frame: local ENU in metres with the origin at the aircraft reference point
(mid-fuselage on the ground), i.e. the same frame as the GPS datum.
"""
import math

import numpy as np

from .aircraft import A320, AIRCRAFT_HEADING_DEG


class Capsule:
    """Segment a-b swept by a sphere of radius r."""

    def __init__(self, name, a, b, r):
        self.name, self.a, self.b, self.r = name, np.asarray(a, float), np.asarray(b, float), r
        self._ab = self.b - self.a
        self._ab2 = float(self._ab @ self._ab)

    def distance(self, p):
        """Signed distance(s) from point(s) p (shape (3,) or (N,3))."""
        p = np.atleast_2d(p)
        t = np.clip(((p - self.a) @ self._ab) / self._ab2, 0.0, 1.0)
        closest = self.a + t[:, None] * self._ab
        return np.linalg.norm(p - closest, axis=1) - self.r


class OrientedBox:
    """Box with centre c, orthonormal axes (rows of R) and half extents h."""

    def __init__(self, name, c, axes, h):
        self.name = name
        self.c = np.asarray(c, float)
        self.R = np.asarray(axes, float)          # 3x3, rows = local x, y, z in ENU
        self.h = np.asarray(h, float)

    def distance(self, p):
        p = np.atleast_2d(p)
        q = np.abs((p - self.c) @ self.R.T) - self.h
        outside = np.linalg.norm(np.maximum(q, 0.0), axis=1)
        inside = np.minimum(np.max(q, axis=1), 0.0)
        return outside + inside


class AircraftCollisionModel:
    """A320 obstacle set + flight-envelope limits.

    clearance(p) = distance from p to the nearest aircraft surface [m].
    is_free(p)   = clearance >= safety_margin and p inside the flight envelope.
    """

    def __init__(self, heading_deg=AIRCRAFT_HEADING_DEG, safety_margin=3.0,
                 z_min=2.0, z_max=20.0, xy_limit=45.0):
        self.heading = heading_deg
        self.margin = safety_margin
        self.z_min, self.z_max, self.xy_limit = z_min, z_max, xy_limit
        h = math.radians(heading_deg)
        self.fwd = np.array([math.sin(h), math.cos(h), 0.0])    # nose direction (ENU)
        self.right = np.array([math.cos(h), -math.sin(h), 0.0])  # right-wing direction
        self.up = np.array([0.0, 0.0, 1.0])
        self.parts = self._build()

    def body(self, x, y, z):
        """Aircraft body (forward, right, up) -> ENU."""
        return x * self.fwd + y * self.right + z * self.up

    def _build(self):
        L, R = A320["length"], A320["fuselage_diameter"] / 2.0
        zc, zw = A320["fuselage_axis_z"], A320["wing_z"]
        half_span = A320["wingspan"] / 2.0
        B = self.body
        parts = [Capsule("fuselage", B(L / 2 - R, 0, zc), B(-L / 2 + R, 0, zc), R)]
        root_y, tip_x = R * 0.95, A320["wing_tip_x"]
        for side, s in (("left", -1), ("right", 1)):
            root, tip = B(0.0, s * root_y, zw), B(tip_x, s * half_span, zw)
            u = (tip - root) / np.linalg.norm(tip - root)
            v = np.cross(self.up, u)
            parts.append(OrientedBox(f"wing_{side}", (root + tip) / 2, [u, v, self.up],
                                     [np.linalg.norm(tip - root) / 2, 1.9, 0.175]))
            parts.append(OrientedBox(f"winglet_{side}", B(tip_x - 0.3, s * (half_span - 0.1), zw + 1.2),
                                     [self.fwd, self.right, self.up], [0.6, 0.075, 1.2]))
            ey = s * A320["engine_y"]
            parts.append(Capsule(f"engine_{side}", B(2.8 + 1.1, ey, 1.75), B(2.8 - 1.1, ey, 1.75), 1.0))
        fin_h = A320["height"] - (zc + R)
        sw = 0.6                                         # fin sweep, as in the Gazebo model
        chord = math.cos(sw) * self.fwd + math.sin(sw) * self.up
        span = -math.sin(sw) * self.fwd + math.cos(sw) * self.up
        parts.append(OrientedBox("fin", B(-L / 2 + 1.5 + fin_h / 2 * math.tan(sw), 0, zc + R + fin_h / 2),
                                 [chord, self.right, span], [2.3, 0.175, fin_h / math.cos(sw) / 2]))
        body_len = L - 6.0
        parts.append(OrientedBox("tailplane", B(-body_len / 2 - 0.8, 0, zc + 1.2),
                                 [self.fwd, self.right, self.up], [1.5, A320["htail_span"] / 2, 0.125]))
        return parts

    # ------------------------------------------------------------------
    def clearance(self, p):
        """Distance [m] from point(s) to the closest aircraft surface."""
        d = np.min(np.stack([prt.distance(p) for prt in self.parts]), axis=0)
        return d if np.ndim(p) > 1 else float(d[0])

    def nearest_part(self, p):
        ds = [float(prt.distance(p)[0]) for prt in self.parts]
        i = int(np.argmin(ds))
        return self.parts[i].name, ds[i]

    def in_envelope(self, p):
        p = np.atleast_2d(p)
        ok = ((p[:, 2] >= self.z_min) & (p[:, 2] <= self.z_max)
              & (np.abs(p[:, 0]) <= self.xy_limit) & (np.abs(p[:, 1]) <= self.xy_limit))
        return ok

    def is_free(self, p, margin=None):
        m = self.margin if margin is None else margin
        p = np.atleast_2d(p)
        return bool(np.all(self.in_envelope(p) & (self.clearance(p) >= m)))

    def segment_free(self, a, b, step=0.25, margin=None):
        """Check the straight segment a-b at `step` metre resolution."""
        a, b = np.asarray(a, float), np.asarray(b, float)
        n = max(2, int(math.ceil(np.linalg.norm(b - a) / step)) + 1)
        pts = a + np.linspace(0.0, 1.0, n)[:, None] * (b - a)
        return self.is_free(pts, margin)
