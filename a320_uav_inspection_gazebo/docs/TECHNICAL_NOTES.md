# Technical notes: RRT* path planning and cascaded PD control for UAV inspection of an A320

This document explains every part of the system, the design decisions, and the results.

---

## 1. Problem statement

A multirotor UAV with a downward-looking camera must photograph four features of a parked Airbus A320: Nose, Left wing tip, Right wing tip and Tail fin.
- It flies **Nose → Left Wing → Right Wing → Tail → Nose** and back to its pad.
- It must never come closer than a **required separation of 3 m** to any part of the aircraft.

The system has three parts:
1. **Path planning (RRT\*):** finds collision-free 3-D paths between inspection view-points around the airframe.
2. **Trajectory generation:** turns the paths into smooth, time-parametrised references within speed and acceleration limits.
3. **PD control (PDAC: PD attitude/position control):** makes the vehicle follow the reference under wind and navigation error.

Navigation is GPS-based. All targets are tied to the aircraft's surveyed GPS position and heading.

---

## 2. System architecture

```
 aircraft GPS position + heading ─┐
 A320 dimensions ──► collision model (capsules + oriented boxes, signed distance)
                                  │
 inspection features ─► view-points (ENU, ≥ planning margin from every surface)
                                  │
                      RRT* per leg  ─►  shortcut  ─►  Chaikin smoothing  ─►  time-parametrisation
                                                                               │ p_ref, v_ref, a_ref
                                                                               ▼
  GNSS (RTK) + IMU ─► navigation filter ─► p, v ─►  PD POSITION loop (50 Hz)
                                                       │ roll_d, pitch_d, yaw_d, thrust
                                                       ▼
                                              PD ATTITUDE loop (500 Hz) ─► mixer ─► motors
```

| file | role |
|---|---|
| `uavinsp/aircraft.py` | A320 dimensions, inspection features, view-point altitudes, GPS waypoint conversion |
| `uavinsp/geo.py` | exact WGS-84 conversions GPS ↔ ECEF ↔ local ENU |
| `uavinsp/collision.py` | collision model with exact signed distances |
| `uavinsp/rrt_star.py` | RRT\* planner + shortcutting |
| `uavinsp/trajectory.py` | smoothing + time-optimal speed profile |
| `uavinsp/planner.py` | mission planner (all legs, hovers, take-off/landing) |
| `uavinsp/pd_controller.py` | cascaded PD controllers, frame conversions to PX4 |
| `uavinsp/quadrotor.py` | 6-DOF quadrotor, motors, wind, GNSS/IMU Kalman filter |
| `uavinsp/simulate.py` | closed-loop simulation + metrics |
| `sim/run_python_sim.py` | runs everything without PX4/Gazebo, makes all figures |
| `mission/rrt_pd_mission.py` | same planner + PD position loop flying the PX4 drone in Gazebo |
| `mission/gps_inspection_mission.py` | baseline: simple GPS waypoint mission (PX4's own controller) |

---

## 3. Frames and GPS

- **Aircraft datum:** the GPS position of the parked aircraft (mid-fuselage on the ground) plus its heading. On an apron it would be surveyed with RTK GNSS. In Gazebo it is the world's `<spherical_coordinates>` origin.
- **Local ENU frame** (East-North-Up, metres), origin at the datum. All planning happens here.
- **Body frame of the aircraft** (forward, right, up) → ENU via the heading ψ:
  `E = f·sinψ + r·cosψ`, `N = f·cosψ − r·sinψ`.
- **GPS ↔ ENU:** exact conversion through Earth-Centred Earth-Fixed (ECEF) coordinates on the WGS-84 ellipsoid (`geo.py`). Round-trip error is below 1 µm, checked by the unit tests.
- **PX4 link:** PX4 estimates position in a local NED frame whose origin is the EKF's GPS origin. The program reads that origin (lat/lon/alt), converts it into the aircraft ENU frame and adds it to every PX4 position, which ties the two frames together *through GPS*. In the Gazebo run the EKF origin was found at (E −0.01, N −34.73) m, matching the pad position (0, −35) m.

---

## 4. Collision model and safety margins

The A320 (length 37.57 m, span 35.80 m, height 11.76 m, fuselage Ø 3.95 m) is represented by:
- **capsules:** fuselage, engines;
- **oriented boxes:** wings (swept), winglets, swept fin, tailplane.

Each primitive has an exact **signed distance function**, so the planner can ask how far a point is from the aircraft, not only whether it is inside. The model matches the Gazebo model geometry, which is generated from the same numbers.

**Margins (error budget):**

| quantity | value | meaning |
|---|---|---|
| required separation | 3.0 m | must never be violated in flight |
| error budget | 0.5 m | expected tracking + navigation error |
| planning margin | 3.5 m | what RRT\* and the smoother enforce |

Planning exactly at the required separation is unsafe, because any tracking error eats into it. The first Gazebo run planned at 3.0 m and came within 2.08 m of the aircraft. With the error budget the closest approach was **3.56 m** in Gazebo and **3.51 m** in the Python simulation.

Flight envelope: 2 m ≤ altitude ≤ 20 m and |E|, |N| ≤ 45 m around the aircraft (a geofence).

**View-points** (camera looking straight down):

| point | ENU position (m) | clearance to surface |
|---|---|---|
| Nose | (0, 18.79, 9.0) | 4.06 m |
| Left Wing | (−17.9, −6.5, 9.0) | 4.00 m |
| Right Wing | (17.9, −6.5, 9.0) | 4.00 m |
| Tail | (0, −17.29, 16.5) | 3.93 m |

---

## 5. RRT\* path planning

**Algorithm (Karaman & Frazzoli 2011).** Each iteration does the following:
1. **Sample:** pick a random point in the envelope; with probability 0.08, use the goal instead (goal bias).
2. **Steer:** step at most 2.5 m from the nearest tree node towards the sample.
3. **Reject:** discard the new point if it, or the edge to it, comes closer than the planning margin. Edges are checked every 0.25 m.
4. **Choose parent:** among the neighbours within radius `r_n = min(γ (log n / n)^{1/3}, 3·step)`, pick the one with the lowest cost-to-come and a free edge.
5. **Rewire:** neighbours that become cheaper by going through the new node get it as their parent. The cost decrease propagates through their sub-trees.
6. **Connect:** if the goal is within reach with a free edge, record the solution. Keep iterating (anytime): rewiring keeps shortening the path.

If the straight line start→goal is already free, it is returned directly, because a straight line is the optimal path. This happens for Left Wing → Right Wing, which passes more than 3.5 m above the fuselage.

**Why RRT\* and not A\*?**
- It works in continuous 3-D without a grid, and its cost does not explode with resolution.
- It is *asymptotically optimal*, unlike plain RRT, whose first solution can be very poor.
- It is probabilistically complete.

**Post-processing:**
1. **Random shortcutting:** replace sub-paths by straight free segments.
2. **Chaikin corner cutting** (5 passes, converges to a quadratic B-spline). Each pass is collision-checked and rejected if unsafe.
3. **Time-optimal speed profile** along arc length *s*:
   - `v ≤ v_max` (3 m/s in the Python simulation, 2.5 m/s in Gazebo);
   - `v ≤ √(a_lat,max / κ(s))`, a cornering limit from the path curvature κ;
   - longitudinal acceleration ≤ 1.5 m/s², from a forward/backward pass;
   - v = 0 at every view-point, where it hovers 4 s for the photo.

**Results** (Gazebo run, 3000 iterations per leg, seed 1):

| leg | first solution | after RRT\* rewiring | after shortcut | min clearance | time |
|---|---|---|---|---|---|
| Pad → Nose | 60.0 m (it 50) | 58.4 m | 55.8 m | 4.1 m | 2.2 s |
| Nose → Left Wing | straight line | 31.0 m | 31.0 m | 4.0 m | 0.0 s |
| Left → Right Wing | straight line | 35.8 m | 35.8 m | 4.0 m | 0.0 s |
| Right Wing → Tail | 23.8 m (it 820) | 23.6 m | 22.3 m | 3.6 m | 2.0 s |
| Tail → Nose | 49.9 m (it 56) | 40.5 m (−19 %) | 38.1 m | 3.5 m | 1.9 s |
| Nose → Pad | 67.3 m (it 147) | 61.3 m (−9 %) | 57.1 m | 3.8 m | 1.9 s |

The whole mission (6 legs) plans in about 7 s on a laptop CPU. See `rrt_convergence.png` for cost vs. iteration.

---

## 6. Cascaded PD control (PDAC)

### 6.1 Outer loop: PD position control (50 Hz)

```
a_cmd = a_ref + Kp (p_ref − p) + Kd (v_ref − v)        feed-forward + PD
f     = a_cmd + g e_z                                  gravity compensation
T     = m |f|                                          collective thrust
roll, pitch from the direction of f for the commanded yaw (tilt ≤ 25°)
```

With ZYX Euler angles, the body z-axis in the yaw frame is `(cos φ sin θ, −sin φ, cos φ cos θ)`. Equating it with `f/|f|` gives
`θ = atan2(f_x, f_z)` and `φ = atan2(−f_y, √(f_x² + f_z²))`.

Gain design: each axis is a double integrator, so the error obeys `ë + Kd ė + Kp e = 0`. Choose `Kp = ω_n²`, `Kd = 2ζω_n`.

| axis | ω_n (rad/s) | ζ | Kp | Kd |
|---|---|---|---|---|
| horizontal | 1.2 | 0.9 | 1.44 | 2.16 |
| vertical | 1.6 | 0.9 | 2.56 | 2.88 |

Saturations: horizontal acceleration ≤ 4 m/s², climb ≤ 4 m/s², descent ≤ 3 m/s², tilt ≤ 25°. Altitude has priority when the tilt is limited.

### 6.2 Inner loop: PD attitude control (500 Hz, Python simulation)

```
τ = J [ Kp_att (η_ref − η) − Kd_att ω ] + ω × Jω
```

| axis | ω_n (rad/s) | ζ |
|---|---|---|
| roll / pitch | 14 | 0.8 |
| yaw | 5 | 0.8 |

The inner loop is about 10× faster than the outer loop (time-scale separation). That lets the outer loop treat attitude as almost instantaneous, which is the standard justification for cascaded multirotor control.

Mixer for the X configuration: `[T, τx, τy, τz]ᵀ = A F`. Motor thrusts are saturated to [0, 10 N] (thrust/weight ≈ 2) with a 30 ms first-order lag.

### 6.3 In PX4/Gazebo

- The PD position loop runs in `mission/rrt_pd_mission.py` at 50 Hz, like a companion computer. It sends `SET_ATTITUDE_TARGET` (roll, pitch, yaw, thrust) to PX4 in offboard mode.
- PX4's own attitude and rate loops stabilise the airframe. On a real autopilot the inner loop always stays on the flight controller.
- Frame conversion: ENU/FLU → NED/FRD gives `roll = φ`, `pitch = −θ`, `yaw_NED = 90° − ψ_ENU`.

### 6.4 Two engineering problems found and solved in Gazebo

1. **Altitude sag of 0.8 m.**
   - Cause: pure PD has a steady-state error when the gravity feed-forward is wrong: `e = Δa / Kp`.
   - The PX4 default hover throttle is 0.60, but this vehicle (x500 + camera payload) needed more.
   - Fix: *hover-thrust identification*. In steady PD hover the commanded throttle equals the true hover throttle, so the program holds position for 6 s and averages the command. Result: **0.741**. It then uses that as the feed-forward, and the controller stays pure PD.
2. **The drone lagged behind the reference while flying faster than it.**
   - Cause: Gazebo with software rendering ran at ~0.8× real time, but the reference was clocked by wall time.
   - Fix: the reference is clocked by the **autopilot's time**. PX4 SITL runs in lockstep with the simulator, and on real hardware the two clocks coincide.

Effect of the two fixes in Gazebo: tracking RMS 1.45 → **0.42 m**, max 3.16 → **0.98 m**, closest approach 2.08 → **3.56 m**.

---

## 7. Python simulation model

- **Vehicle:** 2.0 kg, J = diag(0.0217, 0.0217, 0.040) kg·m² (PX4 x500 values), arm 0.25 m.
- **Drag:** linear, 0.35 N/(m/s), on the air-relative velocity.
- **Wind:** mean (2, 1, 0) m/s plus an Ornstein–Uhlenbeck gust (σ = 0.8 m/s, τ = 2 s), a simple stand-in for the Dryden turbulence model.
- **Navigation:** per-axis Kalman filter, state [p, v]. IMU acceleration drives the prediction at 500 Hz; GNSS position drives the update at 10 Hz. GNSS error = slowly wandering bias + white noise:

| profile | white noise | bias | typical of |
|---|---|---|---|
| RTK | 2 cm | 1 cm | RTK fix |
| standard GPS | 0.4 m | 0.8 m | single-frequency GPS |

---

## 8. Results

### 8.1 Python simulation (RTK, wind 2.2 m/s + gusts, pure PD)

| metric | value |
|---|---|
| flight time | 125 s (incl. take-off/landing) |
| tracking RMS / max | 0.40 m / 0.77 m |
| hover RMS at view-points | 0.29 m |
| closest approach | 3.51 m (required 3.0) ✔ |
| max tilt | 19.7° (limit 25°), no motor saturation |
| landing error | 0.26 m |

### 8.2 Scenario comparison (`results_python_sim/comparison.png`)

| scenario | tracking RMS | hover RMS | closest approach |
|---|---|---|---|
| PD, RTK, no wind | 0.27 m | 0.08 m | 3.52 m ✔ |
| PD, RTK, wind | 0.40 m | 0.29 m | 3.51 m ✔ |
| **PD, standard GPS, wind** | 1.72 m | 1.75 m | **2.84 m ✘** |
| PID (Ki = 0.5), RTK, wind | 0.18 m | 0.25 m | 3.54 m ✔ |

Findings:
- **Navigation accuracy dominates safety near the airframe.** With ordinary GPS, the 3 m separation is violated even with the 0.5 m error budget. This supports using RTK GNSS (outdoors) or local positioning such as laser, UWB or vision (in hangars) for close-proximity aircraft inspection.
- **Wind causes a steady offset with pure PD:** about 0.25–0.3 m here, matching the prediction `drag·v_wind / (m·Kp) ≈ 0.27 m`. Adding an integral term removes most of it (tracking RMS 0.40 → 0.18 m). This is the classic PD vs. PID trade-off.

### 8.3 Gazebo + PX4 (RRT\* + PD position loop, offboard)

| point | position error at photo | clearance |
|---|---|---|
| Nose | 0.14 m | 4.11 m |
| Left Wing | 0.10 m | 4.02 m |
| Right Wing | 0.13 m | 4.08 m |
| Tail | 0.35 m | 4.03 m |
| Nose (return) | 0.49 m | 4.35 m |

Overall: tracking RMS 0.42 m, max 0.98 m, closest approach 3.56 m. All 5 photos were taken, and PX4 landed the drone on the pad.

---

## 9. How this relates to industry practice

Drone-based visual inspection of airliners is in use and being developed by aircraft manufacturers and MRO (maintenance, repair and overhaul) providers. Public examples:
- **Airbus** presented an automated inspection drone for hangar use in 2018.
- **Donecle** (France) builds autonomous inspection drones that use laser-based positioning inside hangars.
- **Mainblades** (Netherlands) works with airline engineering departments.

Exact procedures differ by company and are mostly not public. **Do not attribute a specific procedure to Boeing or any other company without a source.**

The design choices in this project mirror principles that these systems describe publicly:

| practice | in this project |
|---|---|
| Flight path generated automatically from the aircraft's geometry (digital model), not flown manually | view-points + RRT\* from the A320 model |
| Keep a fixed stand-off distance from the airframe; collision avoidance | 3 m required separation + 0.5 m error budget, signed-distance checks |
| Precise positioning near the aircraft (RTK GNSS outdoors; laser/UWB/vision in hangars where GPS is unavailable) | RTK vs. standard GPS comparison shows why |
| Geofence / flight envelope; altitude limits | 2–20 m, ±45 m box |
| Slow, smooth motion near the aircraft; stop to take each image | v ≤ 2.5–3 m/s, a ≤ 1.5 m/s², hover 4 s per image |
| Fail-safe behaviour (hold / return / land) | offboard stop → PX4 land, timeouts → RTL in the GPS mission |
| Images geo-tagged and tied to the aircraft frame for traceability | photo log with position, error and clearance per image |
| Drone images support, not replace, the certified inspector's decision | out of scope (no automatic damage detection) |

---

## 10. Limitations and possible extensions

- The aircraft model uses primitives, not a CAD mesh; the clearance is exact for the model, not the real aircraft.
- In Gazebo, PX4's attitude loop is used as the inner loop; the PD attitude loop is demonstrated in the Python simulation.
- Gazebo's GPS here is almost ideal, so real-world performance would be closer to the "standard GPS" or "RTK" Python scenarios.

Possible extensions:
- **Informed RRT\*** or **BIT\*** for faster convergence.
- **Minimum-snap trajectories** (Mellinger & Kumar 2011).
- **Coverage path planning** for full-surface inspection (Galceran & Carreras 2013).
- A **gimbal camera** for oblique views of the fuselage sides.
- **Automatic defect detection** (e.g. a CNN) on the photos.
- **Geometric SE(3) control** (Lee et al. 2010) for aggressive manoeuvres.

---

## 11. Likely viva questions (short answers)

1. **Why RRT\* instead of RRT?** RRT stops at the first, often zig-zag path. RRT\*'s choose-parent and rewire steps keep reducing the cost and converge towards the optimal path (e.g. Tail→Nose: 49.9 → 40.5 m).
2. **What is the neighbour radius?** `γ (log n / n)^{1/d}` with d = 3. It shrinks as the tree grows: large enough for asymptotic optimality, small enough to keep each iteration cheap.
3. **How do you guarantee the smoothed path is still safe?** Every smoothing pass is collision-checked at 0.25 m resolution and rejected if any point is inside the planning margin.
4. **How did you choose the PD gains?** From the second-order error dynamics: Kp = ω_n², Kd = 2ζω_n. Outer loop ω_n ≈ 1.2–1.6 rad/s, inner loop about 10× faster (14 rad/s), with ζ ≈ 0.8–0.9 for little overshoot.
5. **Why is there a steady-state error, and how could you remove it?** A constant disturbance (wind, or a wrong hover thrust) needs a constant correction force. A PD law only produces that from a non-zero error (`e = Δa/Kp`). Options: identify the feed-forward (as done for hover thrust), add wind feed-forward, or add an integral term (PID).
6. **How is GPS used?** All targets are GPS-referenced to the aircraft datum. The UAV's state comes from GNSS fused with the IMU in a filter (EKF2 in PX4, a Kalman filter in the Python simulation). The EKF origin's GPS position aligns PX4's local frame with the aircraft frame.
7. **What happens if something fails?** Timeouts and exceptions stop offboard control and hand over to PX4 (land / return-to-launch). The geofence and minimum altitude are also enforced in planning.
8. **Why stop at view-points?** It gives motion-blur-free images, and the trajectory has zero velocity there, so the position error at the photo is small (0.10–0.49 m in Gazebo).

---

## 12. GPS-denied navigation (hangar operation)

Inside a hangar GNSS is unavailable, and the magnetometer is useless next to tonnes of aluminium and steel.
The drone must still keep ≥ 3 m from the aircraft and know where each photo was taken, so it needs another
absolute position reference. The design follows common indoor-UAV practice: **visual-inertial odometry + fiducial
markers + the autopilot's EKF**.

```
 tracking camera / VIO ──► pose in VIO frame (drifts ~1 % of distance)
                                 │
 nadir camera ──► ArUco detection ──► absolute pose in aircraft frame (surveyed markers)
                                 │
                   FiducialCorrector: T(aircraft ← VIO) = yaw ψ + offset o   (blended, gated)
                                 │
              MAVLink ODOMETRY (LOCAL_NED, 30 Hz) ──► PX4 EKF2 (EV pos + vel + yaw)
                                 │
              local position = aircraft frame ──► RRT* + PD mission (unchanged)
```

### 12.1 Frames
* **Aircraft frame:** origin mid-fuselage on the floor; x = East / right wing, y = North / nose, z = up.
  All view-points, markers and defects are expressed in it. The inspection is therefore independent of where
  the aircraft is parked: re-survey the markers and fly.
* **VIO frame:** wherever the VIO started (position 0, heading +x). It is related to the aircraft frame by an
  unknown yaw and offset that drift slowly.
* PX4 uses NED / FRD. The bridge converts ENU / FLU → NED / FRD (`uavinsp/vio.py: enu_flu_to_ned_frd`) and sends
  quaternion, position, body velocity and covariances.

### 12.2 Absolute fix from an ArUco marker
For marker corners **X**ᵢ (surveyed, 3-D) and detected pixels **u**ᵢ, PnP solves for the camera pose. A single
0.75 m marker seen from 9 m spans only ~75 px, so the PnP tilt is poorly observable and couples into position
(≈ 0.4 m). The localiser therefore keeps only the PnP **yaw**, takes roll / pitch from the autopilot IMU
(±0.2°), and solves the camera position linearly from the bearing rays (`_position_from_rays`, least squares).
Three things that mattered:

* **IPPE plane:** OpenCV's planar IPPE solver assumes the marker plane is z = 0. The markers lie 6–35 mm above the
  datum, which was enough to make about one solve in seven fail or flip (height errors of up to 17 m). Fix: solve in a
  marker-centred frame and evaluate both IPPE candidates. After the fix, 14/15 flight photos gave a fix with
  no outliers.
* **Corner bias:** small, blurred markers are detected about 1.4 px inside their true edge, which biases the
  range (about 0.3 m too high at 9 m). This is corrected with `--corner-offset-px` (1.4 px in Gazebo; calibrate on the real camera).
* **Texture orientation:** the detected corner order is compared with the projection of the surveyed corners
  using the true pose. This caught a 180° texture rotation in the simulated markers.

### 12.3 Fiducial corrector
`p_aircraft = Rz(ψ)·p_vio + o`. Each accepted fix gives a measured (ψ, o). It is blended in with
α = 1 − e^(−Δt/τ), τ = 1 s, so the EKF sees no step. A fix is rejected (outlier gate) if it disagrees with the
current estimate by > 2 m or > 15° (wrong ID, mirrored solution). A blended correction > 0.5 m increments the
ODOMETRY `reset_counter`, so EKF2 re-aligns instead of rejecting the jump.

### 12.4 PX4 configuration (`px4/airframes/4020_gz_x500_inspect_vio`)
`EKF2_GPS_CTRL=0`, `SYS_HAS_GPS=0`, `EKF2_EV_CTRL=15` (EV horizontal + vertical position, velocity, yaw),
`EKF2_HGT_REF=3` (vision height), `EKF2_MAG_TYPE=5` (no magnetometer), `EKF2_EV_DELAY=20 ms`,
`COM_ARM_WO_GPS=1`. Note: PX4's *Hold* mode needs a **global** position, which does not exist without GPS.
Arming in Hold therefore fails. The mission arms directly in **offboard** mode on the ground, climbs with the PD
controller, and lands with *Land* mode (local position only).

### 12.5 Two more engineering problems found in Gazebo
* **Blocking planner:** RRT* (≈ 12 s for 6 legs) originally ran on the asyncio thread while the drone hovered.
  No setpoints were streamed, and the PX4 clock sample went stale. When the loop resumed, the trajectory clock had
  already advanced 12 s. The drone chased a reference 24 m ahead in a straight line and passed **1.0 m from
  the fin**. Fix: plan in a worker thread while the hover setpoint keeps streaming, and start the trajectory clock on a
  fresh telemetry sample. Result: closest approach 3.46 m.
* **Reference governor** (defence in depth): the trajectory time advances at rate s = clip(2 − e, 0, 1), where e is the
  tracking error in m. Above 1 m the reference slows, and at 2 m it stops. The drone can then never be pulled off the
  collision-checked corridor.

### 12.6 Results (verification flight, `results_gps_denied/`)
| | VIO only | VIO + ArUco → EKF2 |
|---|---|---|
| final / RMS position error | 2.6 m after 257 m (peak 3.3 m) | RMS 0.43 m, median 0.34 m |
| error at the 15 photos | – | 0.13–0.54 m |
| closest approach to the A320 | – | 3.46 m (≥ 3 m ✔) |

## 13. Defect detection, localisation and reporting

### 13.1 Detector
YOLOv8 (Ultralytics), classes *crack, dent, corrosion, missing fastener* (+ aliases from other datasets).
Photos > 1600 px are tiled with overlap and merged by NMS, so small defects keep their pixels.
The shipped weights are YOLOv8n trained on 1500 synthetic images (procedural aircraft skin, rivets, seams,
defects pasted on Gazebo backgrounds, photometric augmentation): val mAP50 0.87, precision 0.92, recall 0.79.
These weights only demonstrate the pipeline. For real use, train on the Roboflow aircraft-defect dataset plus
your own labelled hangar photos (`tools/train_yolo.py`).

### 13.2 Where is the defect on the aircraft?
For a box centre (u, v): ray in the camera frame **d**_c = K⁻¹[u, v, 1]ᵀ, rotated to the world with the photo's
EKF attitude and the camera mount, and starting at the camera position. It is intersected with an exact signed-distance model of
the A320 by sphere tracing (`uavinsp/surface_model.py`: cylinder fuselage, ellipsoid nose / tail cone,
wing and tail boxes, engines, fin). The output is the zone and part, the point on the aircraft, the station
("2.3 m aft of nose tip, 1.0 m right of centre"), and the size from the box and the ground sample distance
GSD = range / f, corrected for incidence angle. Detections whose ray hits the floor are logged but never
become findings. Detections of the same class within 1 m in different photos are merged into one **finding**.

### 13.3 Severity (screening)
Rule table (`aeroinspect/severity.py`, overridable in `config/severity.json`). Each class has a base level:
crack HIGH, missing fastener HIGH, corrosion MEDIUM, dent MEDIUM. The level is raised by the measured size:
a crack > 25 mm becomes CRITICAL, corrosion > 100 cm² and a dent > 150 mm go up one level. Nothing on primary
structure stays LOW. Detections below 55 % confidence are flagged for inspector review. The report states that this is a
screening aid. Disposition is by certified staff against the SRM / AMM.

### 13.4 Evaluation in simulation
Eight defect decals (dent, crack, corrosion, missing fastener) are projected onto the A320 model at known
positions (`models/a320_airliner/seeded_defects_ground_truth.json`). The session is compared with this ground
truth. Verification flight: **8/8 found, 0 false findings, position error mean 0.37 m, max 0.57 m**.
This error is dominated by the navigation error at the photo, which is why GPS-denied navigation accuracy
matters for the report.

### 13.5 More viva questions
* *Why not just use the VIO?* It drifts about 1 % of the distance (3.3 m peak here). Near an aircraft, that
  uses the whole safety margin. Markers bound the error.
* *Why external vision into EKF2 instead of flying on the VIO directly?* The EKF fuses it with the IMU at
  high rate, handles latency (`EKF2_EV_DELAY`), and keeps PX4's failsafes working.
* *Why not PnP roll and pitch?* They are poorly observable from one small marker. The IMU is far better.
* *How is a defect located without GPS?* Photo pose (EKF) + camera model + 3-D aircraft surface → ray-cast.
* *What limits the accuracy?* Navigation error at the photo (0.1–0.5 m), marker survey accuracy, and the
  camera calibration. The detector itself is limited by its training data.

## References

1. S. Karaman, E. Frazzoli, "Sampling-based algorithms for optimal motion planning", *International Journal of Robotics Research*, 30(7), 2011.
2. S. M. LaValle, "Rapidly-exploring random trees: A new tool for path planning", Tech. Rep. TR 98-11, Iowa State University, 1998.
3. G. M. Chaikin, "An algorithm for high-speed curve generation", *Computer Graphics and Image Processing*, 3(4), 1974.
4. D. Mellinger, V. Kumar, "Minimum snap trajectory generation and control for quadrotors", *IEEE ICRA*, 2011.
5. R. Mahony, V. Kumar, P. Corke, "Multirotor aerial vehicles: modeling, estimation, and control of quadrotor", *IEEE Robotics & Automation Magazine*, 19(3), 2012.
6. T. Lee, M. Leok, N. H. McClamroch, "Geometric tracking control of a quadrotor UAV on SE(3)", *IEEE CDC*, 2010.
7. R. W. Beard, T. W. McLain, *Small Unmanned Aircraft: Theory and Practice*, Princeton University Press, 2012.
8. E. Galceran, M. Carreras, "A survey on coverage path planning for robotics", *Robotics and Autonomous Systems*, 61(12), 2013.
9. L. Meier, D. Honegger, M. Pollefeys, "PX4: A node-based multithreaded open source robotics framework for deeply embedded platforms", *IEEE ICRA*, 2015.
10. Airbus, *A320 Aircraft Characteristics – Airport and Maintenance Planning*, section 2-1.
