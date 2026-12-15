"""Closed-loop simulation: RRT* trajectory -> PD position -> PD attitude ->
mixer -> 6-DOF quadrotor, with wind and GNSS/IMU navigation.

Loop rates: dynamics 500 Hz, attitude PD 500 Hz, navigation filter predict
500 Hz / GNSS 10 Hz, position PD 50 Hz.
"""
import numpy as np

from .pd_controller import AttitudePD, PositionPD, PositionPDGains, AttitudePDGains
from .quadrotor import GnssImuFilter, Quadrotor, QuadParams, Wind


def simulate(plan, yaw_enu, params=QuadParams(), pos_gains=PositionPDGains(),
             att_gains=AttitudePDGains(), gnss="rtk", wind_mean=(2.0, 1.0, 0.0),
             wind_sigma=0.8, dt=0.002, ctrl_div=10, extra_time=4.0, seed=0):
    tr = plan.trajectory
    quad = Quadrotor(params, p0=tr.p[0], yaw0=yaw_enu)
    wind = Wind(wind_mean, wind_sigma, seed=seed)
    nav = GnssImuFilter(tr.p[0], gnss, seed=seed) if gnss != "none" else None
    pos_pd = PositionPD(pos_gains)
    att_pd = AttitudePD(quad.J, att_gains)
    rng = np.random.default_rng(seed + 7)

    n_steps = int((tr.duration + extra_time) / dt)
    log = {k: [] for k in ("t", "p_ref", "v_ref", "p", "v", "p_est", "euler", "euler_cmd",
                           "thrust", "motors", "wind", "clearance", "tag", "gnss_fix")}
    cmd = dict(roll=0.0, pitch=0.0, yaw=yaw_enu, thrust_acc=9.81)
    for i in range(n_steps):
        t = i * dt
        w = wind.step(dt)
        # --- navigation -----------------------------------------------------
        if nav is not None:
            acc_meas = quad.acc + 0.05 * rng.standard_normal(3)
            nav.predict(acc_meas, dt)
            nav.gnss_update(quad.p, t)
            p_est, v_est = nav.p, nav.v
        else:
            p_est, v_est = quad.p.copy(), quad.v.copy()
        # --- outer loop: PD position (50 Hz) ---------------------------------
        if i % ctrl_div == 0:
            p_ref, v_ref, a_ref, tag = tr.sample(t)
            cmd = pos_pd.update(p_est, v_est, p_ref, v_ref, a_ref, yaw_enu, dt * ctrl_div)
            if tag == "landing" and t > tr.t[-1] and quad.p[2] < 0.05:
                cmd["thrust_acc"] = 0.0                            # motors off on the ground
        # --- inner loop: PD attitude (500 Hz) --------------------------------
        euler = quad.euler
        tau = att_pd.update(euler, quad.w, (cmd["roll"], cmd["pitch"], cmd["yaw"]))
        thrust = params.mass * cmd["thrust_acc"]            # collective thrust T = m |f|
        F = quad.mix(thrust, tau)
        quad.step(F, dt, w)
        # --- log at 50 Hz ---------------------------------------------------------
        if i % ctrl_div == 0:
            log["t"].append(t); log["p_ref"].append(p_ref); log["v_ref"].append(v_ref)
            log["p"].append(quad.p.copy()); log["v"].append(quad.v.copy()); log["p_est"].append(p_est)
            log["euler"].append(euler); log["euler_cmd"].append((cmd["roll"], cmd["pitch"], cmd["yaw"]))
            log["thrust"].append(thrust); log["motors"].append(quad.F.copy()); log["wind"].append(w)
            log["clearance"].append(plan.cm.clearance(quad.p)); log["tag"].append(tag)
            log["gnss_fix"].append(nav.last_fix.copy() if nav is not None else quad.p.copy())
    out = {k: (np.array(v) if k != "tag" else np.array(v, dtype=object)) for k, v in log.items()}
    return out


def metrics(log, plan, margin):
    t, p, pr = log["t"], log["p"], log["p_ref"]
    err = np.linalg.norm(p - pr, axis=1)
    flying = np.array([not (str(g).startswith("takeoff") or str(g).startswith("landing")) for g in log["tag"]])
    hov = np.array([str(g).startswith("hover_") and g != "hover_0" for g in log["tag"]])
    photos = []
    for name, tp in plan.photo_times:
        i = int(np.argmin(np.abs(t - tp)))
        vp = dict(plan.viewpoints)[name]
        photos.append(dict(name=name, t=float(t[i]), err_m=float(np.linalg.norm(p[i] - vp)),
                           horiz_err_m=float(np.linalg.norm(p[i, :2] - vp[:2])),
                           vert_err_m=float(p[i, 2] - vp[2]), clearance_m=float(log["clearance"][i])))
    tilt = np.degrees(np.arccos(np.clip(np.cos(log["euler"][:, 0]) * np.cos(log["euler"][:, 1]), -1, 1)))
    return dict(
        flight_time_s=float(t[-1]),
        path_length_m=float(np.sum(np.linalg.norm(np.diff(p, axis=0), axis=1))),
        tracking_rms_m=float(np.sqrt(np.mean(err[flying] ** 2))),
        tracking_max_m=float(err[flying].max()),
        hover_rms_m=float(np.sqrt(np.mean(err[hov] ** 2))) if hov.any() else None,
        min_clearance_m=float(np.min(log["clearance"][flying])),
        safety_margin_m=margin,
        margin_violated=bool(np.min(log["clearance"][flying]) < margin - 0.5),
        max_speed_ms=float(np.linalg.norm(log["v"], axis=1).max()),
        max_tilt_deg=float(tilt.max()),
        motor_saturation_pct=(float(np.mean(np.any((log["motors"] >= 9.99) | (log["motors"] <= 0.01),
                                                    axis=1)[flying]) * 100)
                              if len(log.get("motors", [])) else None),
        landed_error_m=float(np.linalg.norm(p[-1, :2] - pr[-1, :2])),
        photos=photos,
    )
