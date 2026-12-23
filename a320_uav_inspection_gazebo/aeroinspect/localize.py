"""Put a detection on the aircraft: pixel box + drone pose -> zone, position, size.

    ray through the box centre (camera model + EKF attitude/position)
      -> first intersection with the aircraft surface model
      -> zone (Nose / Fuselage / Left Wing / ... ), station from the nose,
         physical size = box size [px] x range / focal length

Accuracy is set by the navigation error (VIO + ArUco ~0.1-0.3 m) and the
surface-model accuracy; it is good enough to send a technician to the right
panel, not to measure damage for an SRM disposition (that is done by hand).
"""
import math

import numpy as np

from uavinsp.camera_model import CameraModel
from uavinsp.surface_model import AircraftSurface


class DefectLocator:
    def __init__(self, camera: CameraModel = None, heading_deg=0.0):
        self.cam = camera or CameraModel()
        self.surface = AircraftSurface(heading_deg)

    def locate(self, box, pose):
        """box [x0,y0,x1,y1] px; pose dict(p_enu=[e,n,u], euler_flu=[r,p,y] rad).

        Returns dict or None (no pose)."""
        if not pose or pose.get("p_enu") is None:
            return None
        u = (box[0] + box[2]) / 2.0
        v = (box[1] + box[3]) / 2.0
        o, d = self.cam.ray_world(u, v, pose["p_enu"], pose["euler_flu"])
        hit = self.surface.raycast(o, d)
        if hit is None:
            return None
        rng = hit["range"]
        gsd = self.cam.gsd(rng)
        # surface tilt w.r.t. the ray enlarges the footprint along the slope
        e = 1e-3
        n = np.array([(self.surface.sdf(hit["point"] + k) - self.surface.sdf(hit["point"] - k)) / (2 * e)
                      for k in np.eye(3) * e])
        cos_inc = abs(float(np.dot(n / (np.linalg.norm(n) + 1e-9), d))) if hit["part"] != "ground" else 1.0
        w_m = (box[2] - box[0]) * gsd
        h_m = (box[3] - box[1]) * gsd / max(cos_inc, 0.3)
        p = hit["point"]
        fru = self.surface.to_body(p)
        return dict(zone=hit["zone"], part=hit["part"], on_aircraft=hit["part"] != "ground", point_enu=[float(x) for x in p],
                    body_fru=[float(x) for x in fru], range_m=float(rng), gsd_mm=float(gsd * 1000),
                    size_mm=[float(w_m * 1000), float(h_m * 1000)],
                    description=self.surface.describe(p),
                    incidence_deg=float(math.degrees(math.acos(min(1.0, cos_inc)))))
