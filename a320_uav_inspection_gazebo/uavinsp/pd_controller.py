"""Cascaded PD control of a multirotor (PDAC: PD Attitude/position Control).

Outer loop - PD position control (50 Hz), world frame ENU:
    a_cmd = a_ref + Kp (p_ref - p) + Kd (v_ref - v)          (feed-forward + PD)
    f     = a_cmd + g e_z                                    (gravity compensation)
    thrust direction b3 = f / |f|,  collective thrust T = m |f|
    -> desired roll, pitch for the commanded yaw (tilt limited)

Inner loop - PD attitude control (250-500 Hz), body frame FLU:
    tau = J [ Kp_att * e_angle - Kd_att * omega ]  (+ omega x J omega)

Gains are chosen from second-order error dynamics  e'' + Kd e' + Kp e = 0:
    Kp = wn^2,  Kd = 2 zeta wn
so the closed loop has natural frequency wn and damping ratio zeta.
The inner loop is designed ~8-10x faster than the outer loop (time-scale
separation), so the outer loop can treat attitude as (almost) instantaneous.

Conventions: ENU world, FLU body, ZYX Euler (yaw psi about z, pitch theta
about y, roll phi about x). Positive pitch here tilts the thrust towards +x
(nose down). `to_px4_attitude` converts to PX4's NED/FRD convention.
"""
import math
from dataclasses import dataclass

import numpy as np

G = 9.81


def pd_gains(wn, zeta=1.0):
    return wn * wn, 2.0 * zeta * wn


@dataclass
class PositionPDGains:
    wn_xy: float = 1.2         # rad/s
    wn_z: float = 1.6
    zeta: float = 0.9
    max_tilt_deg: float = 25.0
    max_acc_xy: float = 4.0    # m/s^2
    max_acc_up: float = 4.0
    max_acc_down: float = 3.0
    ki_xy: float = 0.0         # integral gain: 0 = pure PD (default, as specified)
    ki_z: float = 0.0          #   >0 adds an I-term to remove the wind/hover-thrust offset
    i_limit: float = 2.0       # anti-windup clamp on the integral contribution [m/s^2]

    @property
    def kp(self):
        return np.array([pd_gains(self.wn_xy, self.zeta)[0]] * 2 + [pd_gains(self.wn_z, self.zeta)[0]])

    @property
    def kd(self):
        return np.array([pd_gains(self.wn_xy, self.zeta)[1]] * 2 + [pd_gains(self.wn_z, self.zeta)[1]])


class PositionPD:
    """Outer loop: position/velocity error -> roll, pitch, yaw, thrust accel."""

    def __init__(self, gains=PositionPDGains()):
        self.g = gains
        self.kp, self.kd = gains.kp, gains.kd
        self.ki = np.array([gains.ki_xy, gains.ki_xy, gains.ki_z])
        self.i_term = np.zeros(3)

    def update(self, p, v, p_ref, v_ref, a_ref, yaw_ref, dt=0.02):
        e_p = np.asarray(p_ref) - np.asarray(p)
        e_v = np.asarray(v_ref) - np.asarray(v)
        if self.ki.any():
            self.i_term = np.clip(self.i_term + self.ki * e_p * dt, -self.g.i_limit, self.g.i_limit)
        a = np.asarray(a_ref) + self.kp * e_p + self.kd * e_v + self.i_term
        # saturate horizontal acceleration (keeps direction) and vertical
        axy = np.linalg.norm(a[:2])
        if axy > self.g.max_acc_xy:
            a[:2] *= self.g.max_acc_xy / axy
        a[2] = min(max(a[2], -self.g.max_acc_down), self.g.max_acc_up)
        f = a + np.array([0.0, 0.0, G])
        roll, pitch, thrust_acc = accel_to_attitude(f, yaw_ref, self.g.max_tilt_deg)
        return dict(roll=roll, pitch=pitch, yaw=yaw_ref, thrust_acc=thrust_acc,
                    acc_cmd=a, e_p=e_p, e_v=e_v)


def accel_to_attitude(f, yaw, max_tilt_deg=25.0):
    """Specific-force vector f (ENU, incl. gravity) -> roll, pitch [rad], |f|.

    With R = Rz(yaw) Ry(pitch) Rx(roll), the body z axis expressed in the
    yaw-rotated frame is (cos r sin p, -sin r, cos r cos p).
    """
    c, s = math.cos(yaw), math.sin(yaw)
    fx = c * f[0] + s * f[1]
    fy = -s * f[0] + c * f[1]
    fz = max(f[2], 0.1)
    tmax = math.radians(max_tilt_deg)
    # limit tilt while keeping the vertical component (altitude has priority)
    h = math.hypot(fx, fy)
    if h > fz * math.tan(tmax):
        k = fz * math.tan(tmax) / h
        fx, fy = fx * k, fy * k
    pitch = math.atan2(fx, fz)
    roll = math.atan2(-fy, math.hypot(fx, fz))
    return roll, pitch, math.sqrt(fx * fx + fy * fy + fz * fz)


@dataclass
class AttitudePDGains:
    wn_rp: float = 14.0        # rad/s  (~10x the position loop)
    wn_yaw: float = 5.0
    zeta: float = 0.8


class AttitudePD:
    """Inner loop: Euler-angle error + body rates -> body torques [N m]."""

    def __init__(self, J, gains=AttitudePDGains()):
        self.J = np.asarray(J, float)
        kp_rp, kd_rp = pd_gains(gains.wn_rp, gains.zeta)
        kp_y, kd_y = pd_gains(gains.wn_yaw, gains.zeta)
        self.kp = np.array([kp_rp, kp_rp, kp_y])
        self.kd = np.array([kd_rp, kd_rp, kd_y])

    def update(self, euler, omega, euler_ref):
        e = np.asarray(euler_ref, float) - np.asarray(euler, float)
        e[2] = (e[2] + math.pi) % (2 * math.pi) - math.pi        # wrap yaw error
        acc = self.kp * e - self.kd * np.asarray(omega)
        return self.J @ acc + np.cross(omega, self.J @ omega)


def to_px4_attitude(roll, pitch, yaw_enu):
    """ENU/FLU attitude [rad] -> PX4 NED/FRD (roll, pitch, yaw) [deg].

    Roll: same physical sense (right wing down positive in both).
    Pitch: FLU positive = nose down, FRD positive = nose up  -> sign flip.
    Yaw: ENU counter-clockwise from East -> NED clockwise from North.
    """
    yaw_ned = 90.0 - math.degrees(yaw_enu)
    yaw_ned = (yaw_ned + 180.0) % 360.0 - 180.0
    return math.degrees(roll), -math.degrees(pitch), yaw_ned


def heading_to_enu_yaw(heading_deg):
    """Compass heading (deg, clockwise from north) -> ENU yaw (rad)."""
    return math.radians(90.0 - heading_deg)
