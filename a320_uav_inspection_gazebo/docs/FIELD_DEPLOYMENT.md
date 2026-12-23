# Field deployment: GPS-denied hangar inspection drone

This guide takes the system from the Gazebo simulation to a real drone in a hangar.
The same code runs in both. Only the data sources change:

| | Simulation | Real drone |
|---|---|---|
| visual-inertial odometry (VIO) | Gazebo odometry + drift model (`--source gz`) | tracking camera, e.g. Intel RealSense T265 / ZED Mini / OpenVINS on a stereo camera (`--source udp-json`) |
| marker fixes | Gazebo nadir camera | the same nadir inspection camera (or a 2nd downward camera) |
| flight controller link | PX4 SITL UDP | Pixhawk TELEM2 UART at 921600 baud |
| YOLO | CPU | Jetson Orin Nano (GPU) or the ground-station laptop |

## 1. Hardware

| item | suggestion | why |
|---|---|---|
| frame | 450–550 mm quad (e.g. Holybro X500 v2), prop guards | same class as the simulated x500 |
| flight controller | Pixhawk 6C / 6X running PX4 v1.15 | identical firmware to the simulation |
| companion computer | NVIDIA Jetson Orin Nano 8 GB (or Raspberry Pi 5 with YOLO on the ground station) | runs the vision bridge, mission and YOLO |
| VIO camera | Intel RealSense T265 (or D435i + OpenVINS, ZED Mini) | metric pose at 100–200 Hz without GPS |
| inspection camera | global-shutter USB camera, 1280x960, ~70° HFOV, looking down | must match `config/camera.json` (calibrate!) |
| distance sensor | downward 1-D lidar (TF-Luna / Lightware) | height backup over the floor |
| floor markers | ArUco DICT_4X4_50, printed 1.0 x 1.0 m (code 0.75 m), matte | absolute fixes that stop VIO drift |

## 2. Markers: print, place, survey

```bash
python3 tools/make_fiducials.py            # markers_print/aruco_XX.png (print at 1.0 m) + config/fiducials.json
```

1. Print on matte vinyl, 1.0 m outer size (code area 0.75 m), and tape the markers flat on the hangar floor.
   Glossy prints reflect the hangar lights and are not detected.
2. Put them where the camera looks during the mission: under the take-off pad, under every
   inspection view-point and along the transits. Use `config/fiducials.json` as the layout. One marker
   in view at a time is enough. Two is better.
3. Survey each marker centre and yaw in the **aircraft frame**: origin = mid-fuselage on the floor,
   x/East = right wing, y/North = nose, as in the simulation. A measuring tape from the nose-gear
   and main-gear axles is good to about 2 cm. A total station is better. Write the values into
   `config/fiducials.json`.
4. The navigation is aircraft-relative, so the drone flies the same path wherever the aircraft is parked.
   If the aircraft moves, re-survey the markers.

## 3. PX4 parameters (no GPS)

Load `px4/airframes/4020_gz_x500_inspect_vio` values on the real vehicle (QGroundControl → Parameters):

| parameter | value | meaning |
|---|---|---|
| `EKF2_GPS_CTRL` | 0 | GPS not used |
| `SYS_HAS_GPS` | 0 | no GPS fitted |
| `EKF2_EV_CTRL` | 15 | fuse external-vision horizontal + vertical position, velocity and yaw |
| `EKF2_HGT_REF` | 3 | height reference = vision |
| `EKF2_MAG_TYPE` | 5 | magnetometer off (steel hangar, aircraft = huge magnetic disturbance) |
| `EKF2_EV_DELAY` | measure | camera → EKF latency (ms); tune with the PX4 log `estimator_aid_src_ev_*` |
| `EKF2_EVP_NOISE` / `EVV` / `EVA` | 0.05 / 0.20 / 0.05 | used only when the bridge sends no covariance |
| `COM_ARM_WO_GPS` | 1 | allow arming without GPS |
| `MAV_1_CONFIG` | TELEM 2 | MAVLink to the companion computer |
| `SER_TEL2_BAUD` | 921600 | |

Pre-flight check: with the drone on the pad, QGroundControl must show the local position ≈ the pad
coordinates from `config/fiducials.json`, e.g. (0, −35).

## 4. Software on the companion computer

```bash
# Ubuntu 22.04 / JetPack 6
pip install -r requirements.txt           # mavsdk, pymavlink, opencv-contrib-python, ultralytics, flask, python-docx ...
# share the one Pixhawk UART between the bridge and the mission: mavlink-router
#   /etc/mavlink-router/main.conf : [UartEndpoint fc] Device=/dev/ttyTHS1 Baud=921600
#                                   [UdpEndpoint mission] Mode=Normal Address=127.0.0.1 Port=14540
#                                   [UdpEndpoint vision]  Mode=Server Address=127.0.0.1 Port=14280
mavlink-routerd &
python3 nav/vision_bridge.py --source udp-json --vio-port 5800 --camera 0 --fix aruco \
        --fc udpout:127.0.0.1:14280
python3 mission/gps_denied_inspection.py --connect udp://:14540 --no-truth \
        --registration VT-XXX --aircraft-id MSN-XXXX --inspector "Name"
python3 -m aeroinspect.app                # inspection web app: http://<jetson-ip>:5000
```

The VIO driver (RealSense / ZED / OpenVINS / ORB-SLAM3 ...) sends one UDP JSON datagram per pose to
port 5800: `{"p": [x, y, z], "q": [w, x, y, z], "v": [vx, vy, vz]}`. Position and orientation are
ENU in the VIO's own frame, with any start position and heading. Velocity is in the body frame (FLU). The bridge
aligns that frame to the aircraft frame with the marker fixes. On a real drone there is no simulator truth,
so run the mission with `--no-truth`.

Calibrate the inspection camera (OpenCV chessboard) and put `K` and the distortion into
`config/camera.json`. Set the corner bias to 0 for a sharp real camera
(`--corner-offset-px 0`, the default outside Gazebo).

## 5. Detector: train on the real Roboflow dataset

The synthetic-defect model shipped in `aeroinspect/models/defects.pt` only proves that the pipeline works.
**Retrain on real photos before field use.** The Roboflow aircraft-defect dataset is used here
(project `aircraft-defects-8plvs`, version 2):

```bash
# a) Roboflow website: Download Dataset -> YOLOv8 -> unzip
python3 tools/train_yolo.py --data path/to/data.yaml --model yolov8s.pt --epochs 100 --imgsz 1024 --device 0
# b) or download from the script (needs an API key from Roboflow -> Settings -> API keys)
export ROBOFLOW_API_KEY=xxxx
python3 tools/train_yolo.py --roboflow <workspace>/aircraft-defects-8plvs/2 --model yolov8s.pt --epochs 100 --device 0
```

* A free Google Colab GPU trains 100 epochs in about 1 hour. Copy `aeroinspect/models/defects.pt` and the model card back.
* Class names are mapped automatically, so `Crack`, `dent`, `missing-rivet`, `Corrosion` and the like all work (`aeroinspect/detector.py`).
* Add your own hangar photos to Roboflow, label them and retrain. This "domain adaptation" step makes
  the largest single difference in field accuracy.

## 6. Field test procedure (suggested)

1. **Ground test:** carry the drone by hand over the markers. Check that the `[bridge] ... |err|` line and QGC agree with the tape-measured position.
2. **Tethered hover** 2 m over the pad: offboard hold for 60 s, position drift < 0.2 m.
3. **Single leg** pad → nose at reduced speed (`--vmax 0.5`) with a safety pilot on the RC.
   Releasing the switch to Position mode takes back control.
4. **Full mission.** Then open the session in the app, review every finding (Confirm / False +) and generate the report.

## 7. Safety

* The inspection is a **screening aid**. Every finding must be verified by certified staff and
  dispositioned against the SRM / AMM. The report says so explicitly.
* 3 m minimum separation from the aircraft is enforced by the planner. It plans with
  3 m + 0.5 m navigation-error budget. The **reference governor** in the mission slows or stops the trajectory if tracking error grows above 1 m.
* RC safety pilot always on the sticks. Geofence the hangar (`GF_*` parameters).
* If marker fixes are lost (> 5 s, `[bridge]` shows no new fixes), VIO drift is roughly 1 % of the
  distance flown, so return to the pad, which is over a marker.
