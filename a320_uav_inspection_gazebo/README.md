# A320 UAV Camera Inspection — GPS Navigation in Gazebo (PX4)

Gazebo version of the MATLAB figure **"Step 15 – UAV Camera Inspection"**: a
quadcopter with a downward-looking camera flies a GPS route around an Airbus
A320 and photographs four inspection points.

```
take-off pad ──► Nose ──► Left Wing ──► Right Wing ──► Tail ──► Nose ──► return & land
```

At each point the drone does the following:
1. Flies at a safe **transit altitude of 20 m** (the A320 fin is 11.76 m tall) to the GPS coordinate above the point.
2. Descends to the **inspection altitude** (9–18 m).
3. Hovers for 3 s, then the camera takes a photo.
4. Climbs back to 20 m.

Every target is a **GPS coordinate** (latitude, longitude, altitude AMSL). The coordinates are computed from the aircraft's GPS position and heading. PX4 flies to them using its own GPS + IMU + barometer state estimate (EKF2).

## Result of the verified simulation run

| point | GPS target (lat, lon) | hover AGL | horizontal error | vertical error | photo |
|---|---|---|---|---|---|
| 1 Nose | 47.3981400, 8.5461637 | 10 m | 0.04 m | +0.20 m | `results/images/01_nose.png` |
| 2 Left Wing | 47.3979126, 8.5459266 | 9 m | 0.03 m | +0.20 m | `02_left_wing.png` |
| 3 Right Wing | 47.3979126, 8.5464009 | 9 m | 0.05 m | +0.07 m | `03_right_wing.png` |
| 4 Tail | 47.3978156, 8.5461637 | 18 m | 0.08 m | −0.02 m | `04_tail.png` |
| 5 Nose | 47.3981400, 8.5461637 | 10 m | 0.03 m | +0.10 m | `05_nose.png` |

Horizontal RMS error was **0.05 m**. All 5 photos were taken, and the drone returned and landed on its own.
The run used PX4 v1.15.4, Gazebo Harmonic (gz-sim 8.16) and MAVSDK-Python 3.17.4, headless on Ubuntu 24.04.

| file | what it is |
|---|---|
| `results/inspection_3d.png` | 3-D figure like the MATLAB one: aircraft, green feature points, red dashed planned route, blue flown GPS track, camera frustums |
| `results/inspection_top.png` | top view + bar chart of GPS accuracy at each photo |
| `results/inspection_photos_contact_sheet.png` | the 5 inspection photos |
| `results/inspection_chase_cam.mp4` | video from a camera following the drone |
| `results/flight_log.csv` | GPS track at 5 Hz (lat, lon, alt, heading, flight phase) |
| `results/inspection_results.csv`, `summary.json` | per-point target vs. achieved GPS position and errors |

## Folder layout

```
worlds/a320_inspection.sdf        Gazebo world: apron, A320, landing pad, observer camera,
                                  GPS datum (<spherical_coordinates>)
models/a320_airliner/             1:1-scale A320 built from primitives (generated)
models/x500_inspect_cam/          PX4 x500 quadcopter + nadir inspection camera + chase camera
mission/geo.py                    WGS-84 GPS <-> local East/North/Up conversion (exact, ECEF based)
mission/inspection_plan.py        A320 dimensions, inspection points, GPS waypoint generation,
                                  safety checks  <- edit this to change the route
mission/gps_inspection_mission.py THE NAVIGATION PROGRAM (MAVSDK -> PX4)
mission/camera_capture.py         saves photos from the Gazebo camera topic
mission/plot_results.py           draws the result figures
tools/make_a320_model.py          regenerates the A320 model from inspection_plan.py
tools/record_camera.py            records any camera topic to frames (for videos)
scripts/run_sim.sh                starts Gazebo + PX4 together
tests/test_plan.py                unit tests (no simulator needed): pytest tests
```

## How to run it on your own PC

**Recommended setup:** Ubuntu 22.04 (native, or WSL2 on Windows 11), 8 GB+ RAM. This is PX4's officially supported setup.

### 1. Install PX4 + Gazebo Harmonic (one time, ~30 min)

```bash
cd ~
git clone https://github.com/PX4/PX4-Autopilot.git --recursive -b v1.15.4
```

```bash
bash ~/PX4-Autopilot/Tools/setup/ubuntu.sh
```

The setup script installs Gazebo Harmonic and the build tools. **Reboot after it finishes**, then build and test PX4:

```bash
cd ~/PX4-Autopilot && make px4_sitl gz_x500
```

A Gazebo window with a drone should open. Type `commander takeoff` in the `pxh>` shell to check that it flies. Press Ctrl+C to quit.

### 2. Install the Python packages

```bash
sudo apt install python3-gz-transport13 python3-gz-msgs10
```

```bash
pip3 install "mavsdk<4" matplotlib numpy pillow pytest
```

`mavsdk<4` matters: MAVSDK-Python 4.x has a different API.

### 3. Get this project and run the unit tests

```bash
cd ~ && git clone -b claude/dazzling-clarke-lnl4iy https://github.com/kaustuv-AI/kaustuv-AI.git
```

```bash
cd ~/kaustuv-AI/a320_uav_inspection_gazebo && python3 -m pytest -q tests
```

### 4. Start the simulation (terminal 1)

```bash
cd ~/kaustuv-AI/a320_uav_inspection_gazebo && PX4_DIR=~/PX4-Autopilot ./scripts/run_sim.sh
```

Gazebo opens with the A320 and the drone on the orange "H" pad 35 m behind the tail. Wait for `Ready for takeoff!` in the PX4 shell.
Tip: to follow the drone, right-click it in Gazebo and choose **Follow**.

### 5. Fly the GPS inspection mission (terminal 2)

```bash
cd ~/kaustuv-AI/a320_uav_inspection_gazebo/mission && python3 gps_inspection_mission.py --out ../results
```

### 6. Make the figures

```bash
cd ~/kaustuv-AI/a320_uav_inspection_gazebo/mission && python3 plot_results.py --out ../results
```

Optional: open **QGroundControl** while the simulation runs. It connects automatically and shows the drone moving on the GPS map.

### Useful mission options

```
--heading 35        aircraft parked with nose at 35 deg (route rotates with it)
--lat/--lon         aircraft GPS position (e.g. surveyed with RTK on a real apron)
--transit 22        transit altitude AGL [m]
--speed 3           cruise speed [m/s]
--dwell 5           hover time before each photo [s]
--no-camera         fly without saving photos
```

To change the route or add points (for example the engines or the landing gear), edit `INSPECTION_POINTS` in `mission/inspection_plan.py`. Then run `python3 tools/make_a320_model.py` so the green markers in Gazebo match.

## How the GPS navigation works (for the report / viva)

1. **Reference frame.** The aircraft's parked GPS position is the datum: the `<spherical_coordinates>` of the Gazebo world. Inspection features are defined in the aircraft body frame (forward, right, up), using the A320's real dimensions: length 37.57 m, span 35.80 m, height 11.76 m.
2. **Body → local ENU.** A 2-D rotation by the aircraft heading ψ converts body-frame offsets to local East/North:
   `E = f·sinψ + r·cosψ`, `N = f·cosψ − r·sinψ`.
3. **ENU → GPS.** The exact WGS-84 conversion goes ENU → ECEF → geodetic (`mission/geo.py`). It is accurate to 1 µm, which is checked in the unit tests.
4. **Guidance.** Each waypoint is sent as MAVLink `MAV_CMD_DO_REPOSITION` (MAVSDK `action.goto_location(lat, lon, alt_amsl, yaw)`). PX4's position controller flies there at `MPC_XY_CRUISE` speed.
5. **Navigation / state estimation.** PX4's EKF2 fuses the simulated GNSS (Gazebo NavSat sensor), IMU, barometer and magnetometer.
6. **Arrival check.** The waypoint counts as reached when the drone's own GPS position stays within 1.0 m horizontally and 0.8 m vertically for the dwell time. The distance is a geodesic distance, not degrees.
7. **Safety.** Before take-off, the program checks that the transit altitude clears the fin by at least 4 m and that every hover point is at least 4 m above the surface. Each leg has a time limit. Any error triggers **Return-To-Launch**.

## Troubleshooting

| problem | fix |
|---|---|
| `Connection using udp:// is deprecated` | Harmless warning. |
| Gazebo black or very slow in a VM / WSL | `export LIBGL_ALWAYS_SOFTWARE=1`, or run `HEADLESS=1 ./scripts/run_sim.sh` and watch in QGroundControl |
| `[WARN] camera disabled` | `sudo apt install python3-gz-transport13 python3-gz-msgs10` |
| Mission waits forever at "Waiting for GPS fix" | PX4 not started or not ready yet. Wait for `Ready for takeoff!` |
| Build errors on Ubuntu 24.04 | `CMake < 3.5 removed` → use CMake 3.x. `-Werror=dangling-pointer` (GCC 13) → `export CXXFLAGS="-Wno-error=dangling-pointer"` before `make`. `IndexError` in `px_update_git_header.py` (shallow clone) → `git -C platforms/nuttx/NuttX/nuttx tag nuttx-11.0.0` |

## References

- L. Meier, D. Honegger, M. Pollefeys, *"PX4: A node-based multithreaded open source robotics framework for deeply embedded platforms"*, IEEE ICRA 2015.
- N. Koenig, A. Howard, *"Design and use paradigms for Gazebo, an open-source multi-robot simulator"*, IEEE/RSJ IROS 2004.
- E. Galceran, M. Carreras, *"A survey on coverage path planning for robotics"*, Robotics and Autonomous Systems 61(12), 2013.
- Airbus, *A320 Aircraft Characteristics – Airport and Maintenance Planning*, section 2-1 (general dimensions).
- MAVLink common message set: `MAV_CMD_DO_REPOSITION`; MAVSDK-Python `Action.goto_location`.
