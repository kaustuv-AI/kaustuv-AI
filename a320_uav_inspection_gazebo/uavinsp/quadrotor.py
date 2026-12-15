"""6-DOF quadrotor model (x500-class) with motors, wind and a GNSS/IMU filter.

Dynamics (ENU world, FLU body):
    m p''   = R [0,0,T]^T - m g e_z - c_d (v - v_wind)
    J w'    = tau - w x J w
    R'      = R [w]x
Motors: X configuration, first-order lag (tau_m), thrust limited to
[0, F_max] each; yaw torque = +/- k_m * F_i.

Wind: mean wind + Ornstein-Uhlenbeck gust (a simple stand-in for the Dryden
model), sigma and correlation time configurable.

Navigation (what the controller "sees"): a per-axis linear Kalman filter
fusing IMU acceleration (prediction, 250 Hz) with GNSS position (update,
10 Hz). GNSS error = slowly wandering bias + white noise. Profiles:
  'rtk'  : ~2 cm  (RTK fix, used by inspection drones near aircraft)
  'gnss' : ~0.5-1.5 m (standard single-frequency GPS)
  'none' : perfect state (for controller tuning).
"""
import math
from dataclasses import dataclass

import numpy as np

from .pd_controller import G


@dataclass
class QuadParams:
    mass: float = 2.0                          # kg (x500 + camera)
    J: tuple = (0.0217, 0.0217, 0.040)         # kg m^2 (from PX4 x500 model)
    arm: float = 0.25                          # m, centre to motor
    f_max: float = 10.0                        # N per motor (thrust/weight ~2)
    k_m: float = 0.016                         # yaw torque per newton of thrust
    tau_motor: float = 0.03                    # s
    drag: float = 0.35                         # N per m/s (linear)


def _skew(w):
    return np.array([[0, -w[2], w[1]], [w[2], 0, -w[0]], [-w[1], w[0], 0]])


def euler_from_R(R):
    pitch = -math.asin(max(-1.0, min(1.0, R[2, 0])))
    roll = math.atan2(R[2, 1], R[2, 2])
    yaw = math.atan2(R[1, 0], R[0, 0])
    return np.array([roll, pitch, yaw])


def R_from_euler(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch),
                              math.sin(pitch), math.cos(yaw), math.sin(yaw))
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


class Quadrotor:
    def __init__(self, params=QuadParams(), p0=(0, 0, 0), yaw0=0.0):
        self.P = params
        self.J = np.diag(params.J)
        self.Jinv = np.linalg.inv(self.J)
        self.p = np.array(p0, float)
        self.v = np.zeros(3)
        self.R = R_from_euler(0, 0, yaw0)
        self.w = np.zeros(3)
        hover = params.mass * G / 4
        self.F = np.full(4, hover if p0[2] > 0.3 else 0.0)
        a = params.arm / math.sqrt(2)
        # motor positions (x, y) and spin direction (+1 CCW, -1 CW): X layout
        pos = np.array([[a, -a], [-a, a], [a, a], [-a, -a]])
        spin = np.array([1, 1, -1, -1])
        # [T, tau_x, tau_y, tau_z] = A @ F
        self.A = np.vstack([np.ones(4), pos[:, 1], -pos[:, 0], params.k_m * spin])
        self.Ainv = np.linalg.inv(self.A)
        self.acc = np.zeros(3)

    @property
    def euler(self):
        return euler_from_R(self.R)

    def mix(self, thrust, tau):
        """Allocate collective thrust + torques to the 4 motors (with saturation)."""
        F = self.Ainv @ np.concatenate([[thrust], tau])
        return np.clip(F, 0.0, self.P.f_max)

    def step(self, F_cmd, dt, wind=np.zeros(3)):
        P = self.P
        self.F += (F_cmd - self.F) * min(1.0, dt / P.tau_motor)
        u = self.A @ self.F
        T, tau = u[0], u[1:]
        f_world = self.R @ np.array([0.0, 0.0, T]) - P.drag * (self.v - wind)
        acc = f_world / P.mass - np.array([0.0, 0.0, G])
        self.acc = acc
        self.v = self.v + acc * dt
        self.p = self.p + self.v * dt
        if self.p[2] <= 0.0:                    # ground contact
            self.p[2] = 0.0
            self.v[:] = np.where(np.arange(3) == 2, max(self.v[2], 0.0), self.v * 0.5)
            if T < P.mass * G:
                self.w[:] = 0.0
        wdot = self.Jinv @ (tau - np.cross(self.w, self.J @ self.w))
        self.w = self.w + wdot * dt
        th = np.linalg.norm(self.w) * dt                 # exact rotation update
        if th > 1e-12:
            k = self.w * dt / th
            K = _skew(k)
            self.R = self.R @ (np.eye(3) + math.sin(th) * K + (1 - math.cos(th)) * K @ K)
        u_, _, vt = np.linalg.svd(self.R)                # keep R orthonormal
        self.R = u_ @ vt


class Wind:
    def __init__(self, mean=(2.0, 1.0, 0.0), sigma=0.8, tau=2.0, seed=0):
        self.mean = np.asarray(mean, float)
        self.sigma, self.tau = sigma, tau
        self.gust = np.zeros(3)
        self.rng = np.random.default_rng(seed)

    def step(self, dt):
        a = dt / self.tau
        self.gust += -a * self.gust + self.sigma * math.sqrt(2 * a) * self.rng.standard_normal(3)
        self.gust[2] *= 0.3
        return self.mean + self.gust


GNSS_PROFILES = {
    "rtk": dict(white=0.02, bias=0.01, bias_tau=60.0, rate=10.0),
    "gnss": dict(white=0.4, bias=0.8, bias_tau=60.0, rate=10.0),
    "none": None,
}


class GnssImuFilter:
    """Per-axis Kalman filter, state [p, v], input IMU accel, GNSS position."""

    def __init__(self, p0, profile="rtk", imu_noise=0.15, seed=0):
        self.cfg = GNSS_PROFILES[profile]
        self.rng = np.random.default_rng(seed + 100)
        self.x = np.zeros((3, 2))
        self.x[:, 0] = p0
        self.Pc = np.array([np.diag([1.0, 0.5]) for _ in range(3)])
        self.q_acc = imu_noise
        self.bias = np.zeros(3)
        self.t_gnss = 0.0
        self.last_fix = np.asarray(p0, float)

    def predict(self, acc_meas, dt):
        F = np.array([[1, dt], [0, 1]])
        B = np.array([0.5 * dt * dt, dt])
        Q = np.outer(B, B) * self.q_acc ** 2
        for k in range(3):
            self.x[k] = F @ self.x[k] + B * acc_meas[k]
            self.Pc[k] = F @ self.Pc[k] @ F.T + Q

    def gnss_update(self, p_true, t):
        c = self.cfg
        if t - self.t_gnss < 1.0 / c["rate"]:
            return False
        dt = t - self.t_gnss
        self.t_gnss = t
        a = dt / c["bias_tau"]
        self.bias += -a * self.bias + c["bias"] * math.sqrt(2 * a) * self.rng.standard_normal(3)
        z = p_true + self.bias + c["white"] * self.rng.standard_normal(3)
        self.last_fix = z
        Rm = max(c["white"], 0.01) ** 2
        H = np.array([1.0, 0.0])
        for k in range(3):
            S = H @ self.Pc[k] @ H + Rm
            K = self.Pc[k] @ H / S
            self.x[k] = self.x[k] + K * (z[k] - self.x[k, 0])
            self.Pc[k] = (np.eye(2) - np.outer(K, H)) @ self.Pc[k]
        return True

    @property
    def p(self):
        return self.x[:, 0].copy()

    @property
    def v(self):
        return self.x[:, 1].copy()
