"""GPS-denied navigation helpers: VIO error model, fiducial re-localisation and
the MAVLink ODOMETRY message that feeds PX4 EKF2 (external vision).

Why: around a parked aircraft (hangar, apron next to a terminal) GNSS is
unavailable or degraded by multipath, and RTK cannot be trusted at 3 m from a
metal fuselage. The drone therefore navigates in the *aircraft frame*:
  * visual-inertial odometry (VIO) gives a smooth 6-DOF pose at 30-200 Hz but
    drifts (typically 0.5-2 % of the distance flown);
  * fiducial markers (ArUco boards) surveyed in the aircraft frame - on the
    floor at the pad and around the aircraft - give drift-free fixes whenever
    one is in view of the downward camera and pull the VIO back.
PX4 fuses the result as external vision (EKF2_EV_CTRL), with GNSS disabled.

Frames: aircraft ENU (x east, y north, z up, origin = aircraft datum) and body
FLU. PX4 wants NED / FRD; the conversion is done here.
"""
import math
from dataclasses import dataclass

import numpy as np

# ENU <-> NED and FLU <-> FRD
T_NED_ENU = np.array([[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])
T_FLU_FRD = np.diag([1.0, -1.0, -1.0])


def quat_to_rot(w, x, y, z):
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def rot_to_quat(R):
    """Rotation matrix -> (w, x, y, z), w >= 0."""
    t = np.trace(R)
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        q = [0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s]
    else:
        i = int(np.argmax(np.diag(R)))
        if i == 0:
            s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
            q = [(R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s]
        elif i == 1:
            s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
            q = [(R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s]
        else:
            s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
            q = [(R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s]
    q = np.array(q)
    q /= np.linalg.norm(q)
    return q if q[0] >= 0 else -q


def yaw_of(R):
    return math.atan2(R[1, 0], R[0, 0])


def enu_flu_to_ned_frd(p_enu, R_enu_flu):
    """Pose in aircraft ENU / body FLU -> (p_ned, R_ned_frd)."""
    return T_NED_ENU @ np.asarray(p_enu, float), T_NED_ENU @ R_enu_flu @ T_FLU_FRD


# ---------------------------------------------------------------------------
# fiducial markers surveyed in the aircraft frame
# ---------------------------------------------------------------------------
@dataclass
class Fiducial:
    id: int
    e: float
    n: float
    u: float = 0.0
    size: float = 1.00           # printed sheet side [m] (code square = 0.75 of it)
    yaw_deg: float = 0.0


def default_fiducials():
    """ArUco boards on the floor (aircraft datum frame, heading 0: nose = north).

    Placed so that one is in the nadir camera view at the pad and at every
    inspection view-point, and never under the aircraft. In the field survey
    them with a tape / laser distance meter from the aircraft jacking points
    or the nose-gear axle and enter them in config/fiducials.yaml."""
    pts = [(0, -35), (1.5, -31), (3.5, 21.5), (-21, -9.5), (21, -9.5), (-8, -22), (8, -22),
           (-14, 10), (14, 10), (-12, -28), (12, -28)]
    return [Fiducial(i, float(e), float(n), 0.035 if i == 0 else 0.006) for i, (e, n) in enumerate(pts)]


def fiducials_in_view(p_enu, fiducials, hfov=1.2217, vfov=None, aircraft_sdf=None):
    """Markers inside the nadir camera footprint (optionally not hidden by the aircraft)."""
    vfov = vfov or 2 * math.atan(math.tan(hfov / 2) * 0.75)
    out = []
    for f in fiducials:
        h = p_enu[2] - f.u
        if h <= 0.5:
            continue
        dx, dy = abs(f.e - p_enu[0]), abs(f.n - p_enu[1])
        if dx > h * math.tan(hfov / 2) * 0.9 or dy > h * math.tan(vfov / 2) * 0.9:
            continue
        # marker must cover >= ~25 px on a 1280 px image (f ~ 914 px)
        if f.size * 914.0 / h < 25:
            continue
        if aircraft_sdf is not None:
            a, b = np.asarray(p_enu, float), np.array([f.e, f.n, f.u + 0.05])
            if any(aircraft_sdf(a + s * (b - a)) < 0.0 for s in np.linspace(0.05, 0.98, 30)):
                continue
        out.append(f)
    return out


# ---------------------------------------------------------------------------
# VIO error model (simulation only) - what a real VIO sensor does
# ---------------------------------------------------------------------------
@dataclass
class VioErrorModel:
    noise_pos: float = 0.02          # white position noise [m, 1-sigma]
    noise_vel: float = 0.03          # [m/s]
    noise_yaw_deg: float = 0.2
    drift_pct: float = 1.0           # position drift [% of distance flown]
    yaw_drift_deg_per_100m: float = 1.0
    seed: int = 0

    def __post_init__(self):
        self.rng = np.random.default_rng(self.seed)
        self.bias = np.zeros(3)
        self.yaw_bias = 0.0
        d = self.rng.normal(size=3) * np.array([1.0, 1.0, 0.3])
        self._dir = d / np.linalg.norm(d)
        self._ysign = self.rng.choice([-1.0, 1.0])
        self._last = None
        self.distance = 0.0

    def step(self, p_true, R_true, v_true_body):
        """True pose -> VIO pose in the VIO's own frame (origin and heading =
        where the VIO was started) plus drift. Returns (p, R, v)."""
        p_true = np.asarray(p_true, float)
        if self._last is None:
            # a VIO starts at its own origin: start position = 0, start heading = +x
            self.p0, self.yaw0 = p_true.copy(), yaw_of(R_true)
        if self._last is not None:
            dist = float(np.linalg.norm(p_true - self._last))
            self.distance += dist
            self._dir = self._dir + self.rng.normal(size=3) * np.array([1, 1, 0.3]) * 0.02 * dist
            self._dir /= np.linalg.norm(self._dir)
            self.bias += self.drift_pct / 100.0 * dist * self._dir
            self.yaw_bias += self._ysign * math.radians(self.yaw_drift_deg_per_100m) / 100.0 * dist
        self._last = p_true.copy()
        # yaw drift rotates the whole trajectory about the start point
        a = self.yaw_bias - self.yaw0
        c, s = math.cos(a), math.sin(a)
        Rz = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
        p = Rz @ (p_true - self.p0) + self.bias + self.rng.normal(0, self.noise_pos, 3)
        dyaw = self.rng.normal(0, math.radians(self.noise_yaw_deg))
        cd, sd = math.cos(dyaw), math.sin(dyaw)
        R = np.array([[cd, -sd, 0], [sd, cd, 0], [0, 0, 1]]) @ Rz @ R_true
        v = np.asarray(v_true_body, float) + self.rng.normal(0, self.noise_vel, 3)
        return p, R, v


# ---------------------------------------------------------------------------
# Fiducial correction (runs on the drone - simulation and field alike)
# ---------------------------------------------------------------------------
class FiducialCorrector:
    """Keeps the transform  aircraft_frame <- VIO_frame  (yaw + offset) and
    updates it whenever a surveyed marker gives an absolute pose fix.

        p_aircraft = Rz(psi) @ p_vio + o

    A fix is blended in with time constant tau (no jumps for the EKF); a large
    correction increments the reset counter that PX4 uses to re-align."""

    def __init__(self, tau=1.0, reset_jump=0.5, gate_m=2.0, gate_yaw_deg=15.0):
        self.psi, self.o = 0.0, np.zeros(3)
        self.tau, self.reset_jump = tau, reset_jump
        self.gate_m, self.gate_yaw = gate_m, math.radians(gate_yaw_deg)
        self.n_fixes, self.n_rejected, self.last_fix_err = 0, 0, None
        self.reset = False

    def _Rz(self, a=None):
        a = self.psi if a is None else a
        c, s = math.cos(a), math.sin(a)
        return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])

    def apply(self, p_vio, R_vio):
        Rz = self._Rz()
        return Rz @ np.asarray(p_vio, float) + self.o, Rz @ R_vio

    def fix(self, p_vio, R_vio, p_fix, yaw_fix, dt, first=False):
        """Blend in an absolute fix (aircraft-frame position + yaw of the body).

        Outlier gate: once aligned, a fix that disagrees with the current
        estimate by more than gate_m / gate_yaw_deg is rejected (wrong marker
        ID, mirrored solution, mis-surveyed marker) - returns False."""
        yaw_vio = yaw_of(R_vio)
        dpsi = math.atan2(math.sin(yaw_fix - yaw_vio), math.cos(yaw_fix - yaw_vio))
        o_meas = np.asarray(p_fix, float) - self._Rz(dpsi) @ np.asarray(p_vio, float)
        before, R_before = self.apply(p_vio, R_vio)
        if not first:
            dyaw = math.atan2(math.sin(yaw_fix - yaw_of(R_before)), math.cos(yaw_fix - yaw_of(R_before)))
            if np.linalg.norm(np.asarray(p_fix) - before) > self.gate_m or abs(dyaw) > self.gate_yaw:
                self.n_rejected += 1
                return False
        a = 1.0 if first else 1.0 - math.exp(-dt / self.tau)
        e = math.atan2(math.sin(dpsi - self.psi), math.cos(dpsi - self.psi))
        self.psi += a * e
        self.o += a * (o_meas - self.o)
        after, _ = self.apply(p_vio, R_vio)
        self.reset = bool(np.linalg.norm(after - before) > self.reset_jump)
        self.last_fix_err = float(np.linalg.norm(np.asarray(p_fix) - before))
        self.n_fixes += 1
        return True


# ---------------------------------------------------------------------------
# MAVLink output
# ---------------------------------------------------------------------------
class OdometrySender:
    """Sends MAVLink ODOMETRY (+ HEARTBEAT) to the flight controller.

    url examples:  udpout:127.0.0.1:14280   (PX4 SITL onboard port)
                   /dev/ttyTHS1,921600       (Jetson UART -> Pixhawk TELEM2)
    """

    def __init__(self, url="udpout:127.0.0.1:14280", sysid=1, compid=197):
        import os
        os.environ.setdefault("MAVLINK20", "1")          # ODOMETRY needs MAVLink 2
        from pymavlink import mavutil
        mavutil.set_dialect("common")
        self.mav_mod = mavutil.mavlink
        if "," in url and not url.startswith(("udp", "tcp")):
            dev, baud = url.split(",")
            self.conn = mavutil.mavlink_connection(dev, baud=int(baud), source_system=sysid,
                                                   source_component=compid)
        else:
            self.conn = mavutil.mavlink_connection(url, source_system=sysid, source_component=compid)
        self._hb = 0.0
        self._reset = 0

    def send(self, t_now, p_enu, R_enu_flu, v_body_flu, pos_sigma=0.05, vel_sigma=0.2,
             yaw_sigma=0.02, quality=100, reset=False):
        m = self.mav_mod
        if t_now - self._hb > 1.0:
            self.conn.mav.heartbeat_send(m.MAV_TYPE_ONBOARD_CONTROLLER, m.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            self._hb = t_now
        if reset:
            self._reset = (self._reset + 1) % 256
        p_ned, R_ned_frd = enu_flu_to_ned_frd(p_enu, R_enu_flu)
        q = rot_to_quat(R_ned_frd)
        v = T_FLU_FRD @ np.asarray(v_body_flu, float)          # body FRD
        pc = [float("nan")] * 21
        pc[0] = pc[6] = pc[11] = pos_sigma ** 2                 # x, y, z variances
        pc[15] = pc[18] = yaw_sigma ** 2                        # roll, pitch
        pc[20] = yaw_sigma ** 2                                 # yaw
        vc = [float("nan")] * 21
        vc[0] = vc[6] = vc[11] = vel_sigma ** 2
        self.conn.mav.odometry_send(
            0,                                   # time_usec: 0 -> PX4 stamps on arrival
            m.MAV_FRAME_LOCAL_NED, m.MAV_FRAME_BODY_FRD,
            float(p_ned[0]), float(p_ned[1]), float(p_ned[2]),
            [float(x) for x in q],
            float(v[0]), float(v[1]), float(v[2]),
            float("nan"), float("nan"), float("nan"),
            pc, vc, self._reset, m.MAV_ESTIMATOR_TYPE_VIO, int(quality))
