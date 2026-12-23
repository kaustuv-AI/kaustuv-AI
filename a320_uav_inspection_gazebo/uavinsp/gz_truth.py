"""Simulator-only: true pose of the drone from Gazebo (OdometryPublisher).

Used (a) as the stand-in for the VIO sensor input in nav/vision_bridge.py and
(b) to *evaluate* the GPS-denied navigation error after a flight. The flight
software never uses it for control.
"""
import threading
import time

import numpy as np

from .vio import quat_to_rot

try:
    from gz.transport13 import Node
    from gz.msgs10.odometry_pb2 import Odometry
    HAVE_GZ = True
except ImportError:  # pragma: no cover
    HAVE_GZ = False


class GzTruth:
    def __init__(self, topic="/inspection_drone/vio_truth"):
        if not HAVE_GZ:
            raise RuntimeError("gz.transport13 Python bindings not available")
        self.node = Node()
        self.topic = topic
        self._lock = threading.Lock()
        self.sample = None             # (t_sim, p_enu, R_enu_flu, v_body_flu, w_body)
        self.count = 0
        if not self.node.subscribe(Odometry, topic, self._cb):
            raise RuntimeError(f"cannot subscribe {topic}")

    def _cb(self, m):
        p = m.pose.position
        q = m.pose.orientation
        t = m.header.stamp.sec + m.header.stamp.nsec * 1e-9
        s = (t, np.array([p.x, p.y, p.z]), quat_to_rot(q.w, q.x, q.y, q.z),
             np.array([m.twist.linear.x, m.twist.linear.y, m.twist.linear.z]),
             np.array([m.twist.angular.x, m.twist.angular.y, m.twist.angular.z]))
        with self._lock:
            self.sample = s
            self.count += 1

    def get(self):
        with self._lock:
            return self.sample

    def wait(self, timeout=30.0):
        end = time.time() + timeout
        while time.time() < end:
            if self.get() is not None:
                return self.get()
            time.sleep(0.05)
        raise TimeoutError(f"no messages on {self.topic}")
