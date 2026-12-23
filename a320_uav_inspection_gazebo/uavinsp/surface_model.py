"""Surface model of the A320 for defect localisation (pixel -> point on the skin).

The planner's collision model (collision.py) is deliberately conservative
(capsules). For putting a detected defect on the aircraft we need the real skin,
so this model reproduces the primitives of the Gazebo aircraft exactly
(tools/make_a320_model.py): cylinder fuselage, ellipsoid nose / tail cone,
swept wing boxes, fin, tailplane, engines. On a real aircraft replace it with
the type's 3-D surface (CAD / laser-scan mesh) - the interface is the same:
sdf(point) and zone(point).

Coordinates: aircraft ENU frame (heading rotates body -> ENU, as elsewhere).
"""
import math

import numpy as np

from .aircraft import A320, AIRCRAFT_HEADING_DEG
from .camera_model import raycast, rot_y, rot_z


class _Prim:
    def __init__(self, name, zone, centre, R, kind, dims):
        self.name, self.zone, self.c, self.R, self.kind, self.dims = name, zone, np.asarray(centre, float), R, kind, dims

    def sdf(self, p):
        q = (np.asarray(p, float) - self.c) @ self.R          # into primitive frame
        if self.kind == "box":
            d = np.abs(q) - self.dims
            return float(np.linalg.norm(np.maximum(d, 0)) + min(max(d[0], d[1], d[2]), 0.0))
        if self.kind == "cyl_x":                                # axis along local x
            r, half = self.dims
            d = np.array([math.hypot(q[1], q[2]) - r, abs(q[0]) - half])
            return float(min(max(d[0], d[1]), 0.0) + np.linalg.norm(np.maximum(d, 0)))
        if self.kind == "ellipsoid":                            # lower-bound distance
            r = np.asarray(self.dims, float)
            k = np.linalg.norm(q / r)
            return float((k - 1.0) * r.min())
        raise ValueError(self.kind)


class AircraftSurface:
    def __init__(self, heading_deg=AIRCRAFT_HEADING_DEG):
        self.heading = heading_deg
        h = math.radians(heading_deg)
        # body (fwd, right, up) -> ENU
        self.B = np.array([[math.sin(h), math.cos(h), 0.0],
                           [math.cos(h), -math.sin(h), 0.0],
                           [0.0, 0.0, 1.0]]).T            # columns: fwd, right, up in ENU
        self.prims = self._build()

    # body <-> ENU
    def to_enu(self, fru):
        return self.B @ np.asarray(fru, float)

    def to_body(self, enu):
        return self.B.T @ np.asarray(enu, float)

    def _add(self, out, name, zone, centre_fru, R_body, kind, dims):
        out.append(_Prim(name, zone, self.to_enu(centre_fru), self.B @ R_body, kind, dims))

    def _build(self):
        L, R = A320["length"], A320["fuselage_diameter"] / 2.0
        zc = A320["fuselage_axis_z"]
        half_span = A320["wingspan"] / 2.0
        cone = 3.0
        body = L - 2 * cone
        I = np.eye(3)
        P = []
        self._add(P, "fuselage", "Fuselage", (0, 0, zc), I, "cyl_x", (R, body / 2))
        self._add(P, "nose", "Nose", (body / 2, 0, zc), I, "ellipsoid", (cone, R, R * 0.92))
        self._add(P, "tailcone", "Tail", (-body / 2, 0, zc + 0.3), I, "ellipsoid", (cone, R * 0.8, R * 0.8))
        root = np.array([0.0, R * 0.95])
        tip = np.array([A320["wing_tip_x"], half_span])
        d = tip - root
        span_len = float(np.linalg.norm(d))
        for zone, s in (("Left Wing", -1), ("Right Wing", 1)):
            yaw = math.atan2(s * d[1], d[0])                     # in body (fwd, right) plane
            c = ((root[0] + tip[0]) / 2, s * (root[1] + tip[1]) / 2, A320["wing_z"])
            Rw = np.array([[math.cos(yaw), -math.sin(yaw), 0], [math.sin(yaw), math.cos(yaw), 0], [0, 0, 1]])
            self._add(P, f"wing_{'left' if s < 0 else 'right'}", zone, c, Rw, "box",
                      np.array([span_len / 2, 1.9, 0.175]))
            self._add(P, f"sharklet_{'left' if s < 0 else 'right'}", zone,
                      (tip[0] - 0.3, s * (half_span - 0.1), A320["wing_z"] + 1.2), I, "box", np.array([0.6, 0.075, 1.2]))
            ezone = "Left Engine" if s < 0 else "Right Engine"
            self._add(P, f"engine_{'left' if s < 0 else 'right'}", ezone, (2.8, s * A320["engine_y"], 1.75), I,
                      "cyl_x", (1.0, 2.1))
        fin_h = A320["height"] - (zc + R)
        sweep = 0.6
        # Gazebo pitch -sweep about body y (SDF y = left); in our FRU frame the
        # fin leans backwards: local x' = cos(s)*fwd + sin(s)*up
        Rf = np.array([[math.cos(sweep), 0, -math.sin(sweep)], [0, 1, 0], [math.sin(sweep), 0, math.cos(sweep)]])
        self._add(P, "fin", "Tail", (-L / 2 + 1.5 + fin_h / 2 * math.tan(sweep), 0, zc + R + fin_h / 2), Rf, "box",
                  np.array([2.3, 0.175, fin_h / math.cos(sweep) / 2]))
        self._add(P, "tailplane", "Tail", (-body / 2 - 0.8, 0, zc + 1.2), I, "box",
                  np.array([1.5, A320["htail_span"] / 2, 0.125]))
        return P

    # ------------------------------------------------------------------
    def sdf(self, p):
        return min(pr.sdf(p) for pr in self.prims)

    def nearest(self, p):
        ds = [pr.sdf(p) for pr in self.prims]
        i = int(np.argmin(ds))
        return self.prims[i], ds[i]

    def raycast(self, origin, direction, max_range=60.0):
        """First hit of the ray with the aircraft (or the ground).

        Returns dict(point, range, part, zone) or None."""
        p, t = raycast(self.sdf, np.asarray(origin, float), np.asarray(direction, float), max_range)
        if p is None:
            return None
        prim, d = self.nearest(p)
        on_aircraft = d < 0.05
        return dict(point=p, range=t, part=prim.name if on_aircraft else "ground",
                    zone=prim.zone if on_aircraft else "Ground / apron")

    def describe(self, p_enu):
        """Human-readable location: zone, station from the nose, side, height."""
        f, r, u = self.to_body(p_enu)
        L = A320["length"]
        side = "centre-line" if abs(r) < 0.3 else (f"{abs(r):.1f} m right of centre" if r > 0
                                                    else f"{abs(r):.1f} m left of centre")
        return f"{L / 2 - f:.1f} m aft of nose tip, {side}, {u:.1f} m above ground"


__all__ = ["AircraftSurface", "rot_y", "rot_z"]
