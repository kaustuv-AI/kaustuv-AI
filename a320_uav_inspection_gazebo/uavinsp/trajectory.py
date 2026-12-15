"""Turn RRT* way-points into a smooth, time-parametrised reference trajectory.

Steps
  1. Densify the poly-line (0.5 m spacing).
  2. Corner smoothing with Chaikin corner cutting (converges to a quadratic
     B-spline). Every smoothing pass is collision-checked; if a pass would
     enter the safety margin it is rejected, so smoothing never makes the path
     unsafe.
  3. Speed profile along arc length s (time-optimal under limits):
        v(s) <= v_max
        v(s) <= sqrt(a_lat_max / kappa(s))        (cornering limit)
        |dv/dt| <= a_max                          (forward/backward pass)
     with v = 0 at both ends (UAV stops at every inspection view-point).
  4. Sample at a fixed dt -> p_ref(t), v_ref(t), a_ref(t) (feed-forward for
     the PD controller).
"""
from dataclasses import dataclass

import numpy as np


@dataclass
class Trajectory:
    t: np.ndarray        # (N,)
    p: np.ndarray        # (N,3) position  [m]
    v: np.ndarray        # (N,3) velocity  [m/s]
    a: np.ndarray        # (N,3) acceleration [m/s^2]
    tag: np.ndarray      # (N,) segment label (e.g. "transit_2", "hover_2")

    @property
    def duration(self):
        return float(self.t[-1] - self.t[0])

    def sample(self, t):
        """Linear interpolation of p, v, a at time t (clamped)."""
        t = min(max(t, self.t[0]), self.t[-1])
        i = int(np.searchsorted(self.t, t, side="right") - 1)
        i = min(max(i, 0), len(self.t) - 2)
        w = (t - self.t[i]) / (self.t[i + 1] - self.t[i])
        lerp = lambda x: (1 - w) * x[i] + w * x[i + 1]  # noqa: E731
        return lerp(self.p), lerp(self.v), lerp(self.a), self.tag[i]

    @staticmethod
    def concat(trajs):
        t0, ts, ps, vs, as_, tags = 0.0, [], [], [], [], []
        for k, tr in enumerate(trajs):
            sl = slice(1 if k else 0, None)       # drop duplicated joint sample
            ts.append(tr.t[sl] - tr.t[0] + t0)
            ps.append(tr.p[sl]); vs.append(tr.v[sl]); as_.append(tr.a[sl]); tags.append(tr.tag[sl])
            t0 = ts[-1][-1]
        return Trajectory(np.concatenate(ts), np.vstack(ps), np.vstack(vs), np.vstack(as_),
                          np.concatenate(tags))


def densify(path, spacing=0.5):
    out = [path[0]]
    for a, b in zip(path[:-1], path[1:]):
        n = max(1, int(np.ceil(np.linalg.norm(b - a) / spacing)))
        for k in range(1, n + 1):
            out.append(a + (b - a) * k / n)
    return np.array(out)


def chaikin(path, iterations=4, cm=None, check_step=0.25):
    """Chaikin corner cutting with end points kept; each pass collision-checked."""
    p = np.asarray(path, float)
    for _ in range(iterations):
        if len(p) < 3:
            break
        q = [p[0]]
        for a, b in zip(p[:-1], p[1:]):
            q.append(0.75 * a + 0.25 * b)
            q.append(0.25 * a + 0.75 * b)
        q.append(p[-1])
        q = np.array(q)
        if cm is not None and not all(cm.segment_free(a, b, check_step) for a, b in zip(q[:-1], q[1:])):
            break                                  # this pass would be unsafe: keep previous
        p = q
    return p


def _curvature(p):
    d1 = np.gradient(p, axis=0)
    d2 = np.gradient(d1, axis=0)
    num = np.linalg.norm(np.cross(d1, d2), axis=1)
    den = np.linalg.norm(d1, axis=1) ** 3 + 1e-12
    return num / den


def time_parametrize(path, v_max=3.0, a_max=1.5, a_lat_max=1.5, dt=0.02, tag="move"):
    """Time-optimal speed profile along the path with v=0 at both ends."""
    p = densify(path, 0.1)
    ds = np.linalg.norm(np.diff(p, axis=0), axis=1)
    s = np.concatenate([[0.0], np.cumsum(ds)])
    if s[-1] < 1e-6:
        return hover(p[0], 0.0, dt, tag)
    kappa = _curvature(p)
    v_lim = np.minimum(v_max, np.sqrt(a_lat_max / np.maximum(kappa, 1e-6)))
    v = v_lim.copy()
    v[0] = v[-1] = 0.0
    for i in range(1, len(v)):                     # forward pass (acceleration)
        v[i] = min(v[i], np.sqrt(v[i - 1] ** 2 + 2 * a_max * ds[i - 1]))
    for i in range(len(v) - 2, -1, -1):            # backward pass (braking)
        v[i] = min(v[i], np.sqrt(v[i + 1] ** 2 + 2 * a_max * ds[i]))
    v_avg = np.maximum((v[:-1] + v[1:]) / 2, 1e-3)
    t = np.concatenate([[0.0], np.cumsum(ds / v_avg)])
    tt = np.arange(0.0, t[-1] + dt, dt)
    tt[-1] = t[-1]
    pos = np.column_stack([np.interp(tt, t, p[:, k]) for k in range(3)])
    vel = np.gradient(pos, tt, axis=0)
    acc = np.gradient(vel, tt, axis=0)
    vel[0] = vel[-1] = 0.0
    acc = _smooth(acc, 9)
    return Trajectory(tt, pos, vel, acc, np.array([tag] * len(tt), dtype=object))


def hover(p, duration, dt=0.02, tag="hover"):
    n = max(2, int(round(duration / dt)) + 1)
    t = np.linspace(0.0, max(duration, dt), n)
    P = np.repeat(np.asarray(p, float)[None, :], n, axis=0)
    Z = np.zeros_like(P)
    return Trajectory(t, P, Z, Z.copy(), np.array([tag] * n, dtype=object))


def _smooth(x, k):
    if len(x) < k:
        return x
    w = np.ones(k) / k
    return np.column_stack([np.convolve(x[:, j], w, mode="same") for j in range(x.shape[1])])
