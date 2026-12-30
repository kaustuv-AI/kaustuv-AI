# A320 UAV Visual Inspection: GPS-denied navigation, RRT* + PD control, YOLOv8 defect detection and reporting

A quadcopter with a downward-looking camera inspects a parked Airbus A320 **inside a hangar, without GPS**.
It flies

```
pad ──► Nose ──► Left Wing ──► Right Wing ──► Tail ──► Nose ──► pad
```

The pipeline has five stages:

1. **Navigation without GPS:** visual-inertial odometry (VIO) plus ArUco floor markers surveyed in the aircraft frame.
   The vision bridge fuses them and feeds PX4's EKF2 as *external vision*, with GNSS and magnetometer switched off.
2. **RRT\* path planning:** finds collision-free 3-D paths around the airframe with ≥ 3 m separation,
   then smooths and time-parametrises them.
3. **Cascaded PD control (PD position + PD attitude):** flies the trajectory in PX4 offboard mode. A reference governor
   stops the trajectory if the tracking error grows.
4. **YOLOv8 defect detection:** finds cracks, dents, corrosion and missing fasteners in the inspection photos.
   Each detection is ray-cast from the photo pose onto a 3-D model of the A320 to get its zone, position on the
   aircraft and approximate size.
5. **AeroInspect web app and report:** inspector review (confirm / false positive), defect map, Word / HTML / CSV / ZIP report.

Everything runs offline on the drone's companion computer or a laptop, with no cloud API.
Theory and design: **[docs/TECHNICAL_NOTES.md](docs/TECHNICAL_NOTES.md)**. Real-drone guide:
**[docs/FIELD_DEPLOYMENT.md](docs/FIELD_DEPLOYMENT.md)**.

## Results at a glance: GPS-denied flight in Gazebo + PX4 (verification run)

| | result |
|---|---|
| GNSS | **disabled** (`EKF2_GPS_CTRL=0`, `SYS_HAS_GPS=0`, magnetometer off) |
| navigation error, VIO only (no markers) | grows to 2.6–3.3 m after 257 m (≈ 1 % of distance) |
| navigation error, VIO + ArUco fixes (whole flight) | RMS 0.43 m, median 0.34 m |
| navigation error at the 15 inspection photos | 0.13–0.54 m |
| trajectory tracking RMS / max | 0.57 m / 1.16 m |
| closest approach to the A320 (required ≥ 3 m) | **3.46 m ✔** |
| seeded defects found (8 decals on nose, wings, tailplane) | **8 / 8**, 0 false findings |
| defect position error on the aircraft | mean 0.37 m, max 0.57 m |
| YOLOv8n speed (CPU, 1280x960 photos) | ~250 ms / photo |

`results_gps_denied/`: `gps_denied_navigation.png` (VIO-only drift vs marker-corrected), 3-D / top-view / tracking
figures, flight and bridge logs, ArUco detections. `sessions/<id>/report/`: the generated inspection report.

> The included detector (`aeroinspect/models/defects.pt`) is trained on **synthetic** defect images
> (val mAP50 0.87) only to prove the pipeline. Retrain it on the Roboflow aircraft-defect dataset before field
> use (section D).

---

## PART D: GPS-denied inspection with YOLO and report (main deliverable)

### D1. Extra packages

```bash
pip3 install -r requirements.txt
```

### D2. Fly the GPS-denied mission in Gazebo
Terminal 1 starts Gazebo, PX4 with the GPS-denied airframe and the vision bridge. Wait for `Ready for takeoff!`:

```bash
cd ~/a320_uav_inspection_gazebo && NAV=vision PX4_DIR=~/PX4-Autopilot ./scripts/run_sim.sh
```

Terminal 2:

```bash
cd ~/a320_uav_inspection_gazebo && python3 mission/gps_denied_inspection.py --registration VT-SIM --inspector "Your name"
```

The mission:
1. Waits for the EKF to align on the pad marker.
2. Takes off in offboard mode and plans the RRT\* legs.
3. Flies them with the PD controller and takes 3 photos at every view-point.
4. Lands.
5. Runs YOLO on all photos, locates every defect on the aircraft and writes the report to `sessions/<id>/report/`.

Then:

```bash
python3 tools/plot_gps_denied.py
```

**One command for everything** (start the simulation, wait until PX4 is ready, fly, analyse, report). If
something is wrong, it runs the diagnosis automatically:

```bash
PX4_DIR=~/PX4-Autopilot ./scripts/run_gps_denied.sh
```

To diagnose a running simulation from a second terminal:

```bash
python3 tools/check_sim.py
```

### D2b. Windows (WSL2) and slow PCs

| symptom | cause | fix |
|---|---|---|
| `aruco hits 0` while the drone stands on the pad | **normal**: the camera is 17 cm above the pad marker and sees only a part of it | nothing to fix. Hits start right after take-off |
| `Preflight Fail: ekf2 missing data` once, right after PX4 starts | **normal**: EKF2 is still starting | it disappears after a few seconds |
| never `Ready for takeoff!` | PX4 gets no vision data: the bridge is not running, has crashed, or was started without `--start-pose` | start only with `scripts/run_sim.sh` / `scripts/run_gps_denied.sh` and read `results_gps_denied/sim_bridge.txt` |
| camera photos black / blank (`tools/check_sim.py` says *blank*) | the camera sensor does not render with the WSL2 graphics driver | `SOFTGL=1 ./scripts/run_gps_denied.sh` (software rendering: always works, slower), or fix the GPU driver (next rows) |
| real-time factor 0.3–0.5 (bottom-right of the Gazebo window) | software rendering (no GPU), Gazebo window open, or project on `/mnt/c` | not an error: PX4 runs in lock-step and the results are the same; the flight just takes longer. To speed it up: run without the window (default of `run_gps_denied.sh`); copy the project to `~` (Linux disk); in Windows PowerShell run `wsl --update` and install the latest GPU driver; then in Ubuntu `sudo add-apt-repository -y ppa:kisak/kisak-mesa && sudo apt update && sudo apt -y upgrade`; laptops with Intel + NVIDIA: `export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA` |
| numpy / OpenCV version conflict warnings from pip | `opencv-python` 5.x wants numpy 2, other packages want numpy 1.26 | `pip uninstall -y opencv-python opencv-contrib-python` then `pip install -r requirements.txt` (installs OpenCV 4.10 + numpy 1.26, tested; never install both `opencv-python` and `opencv-contrib-python`) |
| `FutureWarning: The 'mavsdk' package has been renamed` | harmless message from MAVSDK | ignore it (the project pins `mavsdk<4`) |

Tested here at 0.4 x real time with a slowed-down simulator: PX4 became ready, the flight and the report were completed.

### D3. Inspection app (works with drone photos or any uploaded photos / videos)

```bash
python3 -m aeroinspect.app
```

Open http://localhost:5000. You can:
- create an inspection (aircraft ID, registration, type, zone, inspector, hangar);
- add media: drag in photos, a folder or videos (frames taken every 1 s), or tick *add sample images*;
- run **Analyze all images**;
- filter by defect type or critical only, and see the boxes on each photo;
- review every finding (**Confirm** / **False +**);
- download the **Word report**, HTML report, CSV or **ZIP**.

UAV flight sessions also show the navigation data, the drone position for every photo and the defect map.
The drone can push photos live with `POST /api/ingest` (photo + pose JSON).

Command-line alternative:

```bash
python3 -m aeroinspect.pipeline --new path/to/photos_or_video
```

### D4. Train the detector on the Roboflow dataset
Download *aircraft-defects-8plvs* version 2 from Roboflow in **YOLOv8** format and unzip it. Then (GPU recommended; free Google Colab works):

```bash
python3 tools/train_yolo.py --data path/to/data.yaml --model yolov8s.pt --epochs 100 --imgsz 1024
```

Easiest way: follow **[docs/COLAB_TRAINING.md](docs/COLAB_TRAINING.md)** (copy-paste cells for Google Colab, GPU runtime), or upload `tools/train_on_colab.ipynb` to Colab and run the cells top to bottom. It uploads the project zip, downloads the dataset, trains and downloads the model.

The best weights go to `aeroinspect/models/defects.pt` together with a model card (mAP, per-class AP) that
appears in the report. Class names such as `Crack`, `Dent`, `missing-rivet` are mapped automatically. To regenerate
the synthetic pipeline-test dataset: `python3 tools/make_synthetic_dataset.py`.

### D5. Tests

```bash
python3 -m pytest tests -q
```

The 20 tests cover frames, the VIO-drift corrector, the ArUco localiser, ray-casting, severity and the report.

---

## Earlier stages: GPS version (outdoor apron)

### Results at a glance (GPS / RTK)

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
  vio.py                 VIO drift model, fiducial corrector (VIO frame -> aircraft frame), MAVLink ODOMETRY sender
  aruco_localizer.py     absolute pose from ArUco floor markers (PnP + IMU tilt)
  camera_model.py        pinhole camera, pixel -> ray, GSD; loads config/camera.json
  surface_model.py       exact A320 surface (signed distance) for ray-casting defects onto the aircraft
  gz_truth.py            simulator ground truth (evaluation only)
aeroinspect/             inspection software (YOLO -> location on aircraft -> severity -> report)
  detector.py            YOLOv8 wrapper (tiling for large photos, class-name mapping)
  localize.py            detection box + photo pose -> zone, position on aircraft, size
  severity.py            screening severity rules (editable: config/severity.json)
  session.py             one inspection: media, detections, findings, ground-truth check
  report.py              defect map, Word / HTML / CSV / ZIP report
  pipeline.py            batch analysis (CLI)
  app.py, templates/     AeroInspect web app (Flask)
  models/defects.pt      trained detector + model card
nav/vision_bridge.py     GPS-denied navigation: VIO + ArUco -> PX4 EKF2 external vision
mission/gps_denied_inspection.py  PART D: GPS-denied RRT* + PD mission with photos + analysis
px4/airframes/           PX4 airframe with GNSS off / external vision on
config/                  fiducials.json (surveyed markers), camera.json (camera calibration)
sim/run_python_sim.py    PART A: everything in Python (no PX4 needed)
mission/rrt_pd_mission.py        PART B: RRT* + PD flying the PX4 drone in Gazebo
mission/gps_inspection_mission.py  PART C: baseline GPS waypoint mission
mission/plot_results.py          figures for PART C
worlds/, models/         Gazebo world (apron, A320, pad, cameras) and drone/aircraft models
scripts/run_sim.sh       starts Gazebo + PX4
tools/                   A320/marker/dataset generators, YOLO training, figures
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
