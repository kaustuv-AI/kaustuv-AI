# A320 UAV Camera Inspection: RRT* Path Planning + PD Control (GPS, PX4, Gazebo)

A quadcopter with a downward-looking camera inspects a parked Airbus A320. It flies

```
pad ──► Nose ──► Left Wing ──► Right Wing ──► Tail ──► Nose ──► pad
```

The system works in three stages:
- **RRT\* planning:** finds collision-free 3-D paths around the airframe, keeping at least 3 m from the aircraft.
- **Smoothing and timing:** turns those paths into smooth, time-parametrised trajectories.
- **Cascaded PD control (PD position + PD attitude):** makes the drone follow them. Targets are referenced to the aircraft's GPS position.

Full theory, design and results: **[docs/TECHNICAL_NOTES.md](docs/TECHNICAL_NOTES.md)**.

## Results at a glance

| | Python simulation (RTK, wind) | Gazebo + PX4 |
|---|---|---|
| tracking error RMS / max | 0.40 m / 0.77 m | 0.42 m / 0.98 m |
| position error at photos | 0.16–0.38 m | 0.10–0.49 m |
| closest approach to A320 (required ≥ 3 m) | 3.51 m ✔ | 3.56 m ✔ |
| planning time (6 legs) | ~7 s | ~8 s |

Scenario comparison: with standard (non-RTK) GPS, the closest approach drops to 2.84 m, which **violates the 3 m separation**. That shows why precise positioning is needed near an aircraft. See `results_python_sim/comparison.png`.

| folder | contents |
|---|---|
| `results_python_sim/` | 3-D / top-view figures with RRT\* trees, tracking + clearance plots, PD attitude response, RRT\* convergence, scenario comparison, animation (`rrt_pd_animation.mp4`), logs, planned path as GPS way-points |
| `results_gazebo_rrt_pd/` | same figures from the Gazebo + PX4 flight, 5 inspection photos, chase-camera video (`rrt_pd_chase_cam.mp4`) |
| `results/` | baseline: simple GPS waypoint mission flown by PX4's own controller |

## Folder layout

```
uavinsp/                 the library
  aircraft.py            A320 dimensions, inspection points, view-points, GPS way-points
  geo.py                 WGS-84 GPS <-> local East/North/Up
  collision.py           A320 collision model (signed distance = clearance)
  rrt_star.py            RRT* planner + shortcutting
  trajectory.py          Chaikin smoothing + time-optimal speed profile
  planner.py             whole mission: all legs, hovers, take-off/landing
  pd_controller.py       cascaded PD controller (position -> attitude), PX4 conversions
  quadrotor.py           6-DOF quadrotor, motors, wind, GNSS/IMU Kalman filter
  simulate.py            closed-loop simulation + metrics
  plotting.py            all figures
  camera_capture.py      saves photos from the Gazebo camera
  px4.py                 MAVSDK import helper
sim/run_python_sim.py    PART A: everything in Python (no PX4 needed)
mission/rrt_pd_mission.py        PART B: RRT* + PD flying the PX4 drone in Gazebo
mission/gps_inspection_mission.py  PART C: baseline GPS waypoint mission
mission/plot_results.py          figures for PART C
worlds/, models/         Gazebo world (apron, A320, pad, cameras) and drone/aircraft models
scripts/run_sim.sh       starts Gazebo + PX4
tools/                   model generator, camera recorder
tests/                   unit tests (pytest)
docs/TECHNICAL_NOTES.md  theory, design decisions, results, viva questions
```

---

## PART A: Python simulation (works right away, no PX4/Gazebo)

Works on Windows, macOS or Linux with Python 3.9+.

```bash
pip install numpy matplotlib pytest
```

```bash
cd a320_uav_inspection_gazebo && python -m pytest -q tests
```

```bash
python sim/run_python_sim.py --compare --animate
```

The run takes about 1–2 minutes and writes everything to `results_python_sim/`. `--animate` needs ffmpeg installed; leave it out otherwise.

Useful options:

```
--gnss rtk|gnss|none   navigation accuracy (RTK, standard GPS, perfect)
--wind 3 0             mean wind East North [m/s]      --gust 1.0  gust strength
--ki 0.5               add an integral term (PID) for comparison; default 0 = pure PD
--margin 3 --budget 0.5   required separation and error budget [m]
--heading 30           aircraft parked with its nose at 30 degrees
--iters 5000           RRT* iterations per leg         --seed 7   another random tree
```

---

## PART B: Gazebo + PX4 (RRT* + PD position control in offboard mode)

### B1. Install PX4 + Gazebo Harmonic (one time)
Use Ubuntu 22.04 (or WSL2 on Windows 11).

```bash
cd ~ && git clone https://github.com/PX4/PX4-Autopilot.git --recursive -b v1.15.4
```

```bash
bash ~/PX4-Autopilot/Tools/setup/ubuntu.sh
```

Reboot, then:

```bash
cd ~/PX4-Autopilot && make px4_sitl gz_x500
```

A Gazebo window with a drone opens. `commander takeoff` in the `pxh>` shell should make it fly. Press Ctrl+C.

### B2. Python packages

```bash
sudo apt install -y python3-gz-transport13 python3-gz-msgs10
```

```bash
pip3 install "mavsdk<4" numpy matplotlib pillow pytest
```

### B3. Run
Put the project folder in your home directory. Terminal 1 (wait for `Ready for takeoff!`):

```bash
cd ~/a320_uav_inspection_gazebo && PX4_DIR=~/PX4-Autopilot ./scripts/run_sim.sh
```

Terminal 2:

```bash
cd ~/a320_uav_inspection_gazebo && python3 mission/rrt_pd_mission.py
```

What happens:
1. PX4 takes off to 3 m.
2. RRT\* plans all legs.
3. The program holds for 6 s to identify the hover throttle.
4. The PD controller flies the route in offboard mode, taking a photo at each view-point.
5. PX4 lands on the pad.

Results go to `results_gazebo_rrt_pd/`. In Gazebo, right-click the drone and choose **Follow** to watch it.

### PART C (baseline): simple GPS waypoint mission

```bash
cd ~/a320_uav_inspection_gazebo/mission && python3 gps_inspection_mission.py --out ../results && python3 plot_results.py --out ../results
```

---

## Troubleshooting

| problem | fix |
|---|---|
| `./scripts/run_sim.sh: Permission denied` | `chmod +x scripts/run_sim.sh` |
| Gazebo black or very slow (VM / WSL) | `export LIBGL_ALWAYS_SOFTWARE=1`, or run with `HEADLESS=1` in front of the command. The mission and figures still work. |
| `[WARN] camera disabled` | `sudo apt install python3-gz-transport13 python3-gz-msgs10` |
| Error about `System` / `connect` | `pip3 install "mavsdk<4"` |
| Stuck at "Waiting for vehicle" | PX4 not ready yet; wait for `Ready for takeoff!` |
| `Connection using udp:// is deprecated` | harmless warning |
| PX4 build errors on Ubuntu 24.04 | CMake 4 → use CMake 3.x. GCC 13 `-Werror=dangling-pointer` → `export CXXFLAGS="-Wno-error=dangling-pointer"`. Shallow clone `IndexError` → `git -C platforms/nuttx/NuttX/nuttx tag nuttx-11.0.0` |

Tested with PX4 v1.15.4, Gazebo Harmonic (gz-sim 8.16), MAVSDK-Python 3.17, Python 3.11.
