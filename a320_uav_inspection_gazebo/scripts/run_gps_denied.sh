#!/usr/bin/env bash
# One command for the whole GPS-denied demo:
#   simulation -> wait until PX4 is ready -> fly the mission -> YOLO -> report.
#
#   PX4_DIR=~/PX4-Autopilot ./scripts/run_gps_denied.sh
#
# Options (environment variables):
#   GUI=1        show the Gazebo window (default: no window, faster)
#   SOFTGL=1     force software rendering (use when the drone camera images are
#                black on your PC, e.g. some WSL2 setups; slower but always works)
#   FIX=sim      navigation fixes without the camera (if rendering cannot be fixed;
#                photos for YOLO still need the camera)
#   WAIT_MIN=15  minutes to wait for PX4 "Ready for takeoff!" (default 15)
#   REG=VT-ABC INSPECTOR="Name"   report fields
set -uo pipefail
PROJECT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"
OUT="$PROJECT/results_gps_denied"
SIM_LOG="$OUT/sim_log.txt"
BRIDGE_LOG="$OUT/sim_bridge.txt"
WAIT_MIN="${WAIT_MIN:-15}"
mkdir -p "$OUT"
cd "$PROJECT"

stop_all() {
  pkill -f "nav/vision_bridge.py" 2>/dev/null; pkill -x px4 2>/dev/null
  pkill -f "gz sim" 2>/dev/null; pkill -f "scripts/run_sim.sh" 2>/dev/null
  sleep 2
}

echo "== 1/6 checks and clean-up =="
[ -x "$PX4_DIR/build/px4_sitl_default/bin/px4" ] || { echo "PX4 not built in $PX4_DIR (make px4_sitl)"; exit 1; }
python3 - <<'EOF' || { echo "-> pip install -r requirements.txt"; exit 1; }
import cv2, numpy, mavsdk, pymavlink, ultralytics  # noqa
from gz.transport13 import Node  # noqa
print("python packages OK, OpenCV", cv2.__version__, "numpy", numpy.__version__)
EOF
case "$PROJECT" in /mnt/*) echo "WARNING: project is on the Windows drive ($PROJECT) - copy it to ~ for speed";; esac
stop_all
if [ -n "${SOFTGL:-}" ]; then export LIBGL_ALWAYS_SOFTWARE=1; echo "software rendering ON"; fi

echo "== 2/6 starting Gazebo + PX4 (GPS-denied) in the background =="
if [ -n "${GUI:-}" ]; then H=""; else H=1; fi
( HEADLESS=$H NAV=vision PX4_DIR="$PX4_DIR" FIX="${FIX:-aruco}" BRIDGE_LOG="$BRIDGE_LOG" \
  ./scripts/run_sim.sh > "$SIM_LOG" 2>&1 & )

echo -n "waiting for 'Ready for takeoff!' (up to $WAIT_MIN min) "
ok=""
for i in $(seq 1 $((WAIT_MIN * 12))); do
  if grep -q "Ready for takeoff" "$SIM_LOG" 2>/dev/null; then ok=1; break; fi
  if ! pgrep -x px4 >/dev/null && [ "$i" -gt 24 ]; then echo; echo "PX4 stopped - see $SIM_LOG"; break; fi
  echo -n "."; sleep 5
done
echo
if [ -z "$ok" ]; then
  echo "PX4 is not ready. Last lines of the logs:"
  tail -n 8 "$SIM_LOG"; echo "--- bridge:"; tail -n 4 "$BRIDGE_LOG" 2>/dev/null
  echo "== running the diagnosis =="
  python3 tools/check_sim.py --bridge-log "$BRIDGE_LOG"
  stop_all; exit 1
fi
echo "PX4 ready (GNSS off, position from the vision bridge)"

echo "== 3/6 camera check =="
python3 tools/check_sim.py --bridge-log "$BRIDGE_LOG" --no-px4 || \
  echo "(continuing: the flight works, but black photos mean YOLO will find nothing)"

echo "== 4/6 flying the inspection mission (RRT* + PD, no GPS) =="
python3 mission/gps_denied_inspection.py --registration "${REG:-VT-SIM}" \
        --inspector "${INSPECTOR:-Simulation}" --out "$OUT"
rc=$?

echo "== 5/6 navigation figure =="
python3 tools/plot_gps_denied.py "$OUT" || true

echo "== 6/6 stopping the simulation =="
stop_all
[ $rc -eq 0 ] && echo "Done. Report: sessions/<newest>/report/  - or open the app:  python3 -m aeroinspect.app"
exit $rc
