"""Pin-hole model of the nadir inspection camera and pixel -> aircraft-surface rays.

Frames
  aircraft frame (world): ENU, origin = mid-fuselage on the ground (see aircraft.py)
  body frame:             FLU (x forward, y left, z up), attitude from the autopilot
  image:                  u to the right, v down; image TOP = drone NOSE, image
                          RIGHT = drone RIGHT (camera looks straight down)

The same geometry is used for the Gazebo camera (models/x500_inspect_vio) and a
real downward camera - only the intrinsics / mount offset change (camera.yaml).
"""
import json
import math
import os
from dataclasses import dataclass, field

import numpy as np


def rot_x(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def body_to_world(roll, pitch, yaw):
    """Rotation FLU body -> ENU world (ZYX euler, angles in the FLU/ENU convention)."""
    return rot_z(yaw) @ rot_y(pitch) @ rot_x(roll)


def euler_from_px4(roll_deg, pitch_deg, yaw_deg):
    """PX4 FRD/NED euler [deg] -> FLU/ENU euler [rad] (inverse of to_px4_attitude)."""
    return (math.radians(roll_deg), -math.radians(pitch_deg), math.radians(90.0 - yaw_deg))


@dataclass
class CameraModel:
    width: int = 1280
    height: int = 960
    hfov: float = 1.2217                     # horizontal field of view [rad]
    mount: tuple = (0.12, 0.0, -0.13)        # optical centre in body FLU [m]
    dist: tuple = (0.0, 0.0, 0.0, 0.0, 0.0)  # OpenCV distortion (k1 k2 p1 p2 k3)
    K: np.ndarray = field(default=None, repr=False)

    def __post_init__(self):
        if self.K is None:
            f = (self.width / 2.0) / math.tan(self.hfov / 2.0)
            self.K = np.array([[f, 0, self.width / 2.0], [0, f, self.height / 2.0], [0, 0, 1.0]])
        self.K = np.asarray(self.K, float)

    @property
    def f(self):
        return float(self.K[0, 0])

    def undistort(self, uv):
        uv = np.atleast_2d(np.asarray(uv, float))
        if not any(self.dist):
            return uv
        import cv2
        pts = cv2.undistortPoints(uv.reshape(-1, 1, 2), self.K, np.array(self.dist), P=self.K)
        return pts.reshape(-1, 2)

    def ray_body(self, u, v):
        """Unit ray (FLU body) through pixel (u, v) of the down-looking camera."""
        (u, v), = self.undistort([[u, v]])
        x = (self.K[1, 2] - v) / self.K[1, 1]     # image up    -> body forward
        y = (self.K[0, 2] - u) / self.K[0, 0]     # image right -> body right (= -left)
        r = np.array([x, y, -1.0])
        return r / np.linalg.norm(r)

    def ray_world(self, u, v, pos_enu, euler_flu):
        """(origin, unit direction) of the pixel ray in the aircraft frame."""
        R = body_to_world(*euler_flu)
        o = np.asarray(pos_enu, float) + R @ np.asarray(self.mount, float)
        return o, R @ self.ray_body(u, v)

    def gsd(self, range_m):
        """Ground sample distance [m/pixel] at a given range."""
        return range_m / self.f

    @classmethod
    def from_dict(cls, d):
        d = dict(d)
        if "K" in d and d["K"] is not None:
            d["K"] = np.array(d["K"], float)
        for k in ("mount", "dist"):
            if k in d:
                d[k] = tuple(d[k])
        return cls(**d)

    def to_dict(self):
        return dict(width=self.width, height=self.height, hfov=self.hfov, mount=list(self.mount),
                    dist=list(self.dist), K=self.K.tolist())


CAMERA_CONFIG = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "config", "camera.json")


def load_camera(path=None):
    """Inspection-camera model from config/camera.json (calibrate the real camera
    and write K / dist there); defaults = the simulated 1280x960, 70 deg camera."""
    path = path or os.environ.get("INSPECTION_CAMERA", CAMERA_CONFIG)
    if path and os.path.exists(path):
        with open(path) as f:
            d = json.load(f)
        return CameraModel.from_dict({k: v for k, v in d.items() if not k.startswith("_")})
    return CameraModel()


def raycast(sdf, origin, direction, max_range=60.0, eps=0.01, max_steps=400):
    """Sphere tracing along a ray against a signed-distance function.

    sdf(p) -> distance to the nearest surface (negative inside).
    Returns (hit point, range) or (None, None)."""
    t = 0.0
    for _ in range(max_steps):
        p = origin + t * direction
        d = sdf(p)
        if d < eps:
            return p, t
        t += max(d, eps)
        if t > max_range:
            break
    # ground plane z = 0
    if direction[2] < -1e-6:
        t = -origin[2] / direction[2]
        if 0 < t <= max_range:
            return origin + t * direction, t
    return None, None
