#!/usr/bin/env bash
# Start Gazebo (A320 inspection world) + PX4 SITL with the x500 inspection drone.
#
#   PX4_DIR=~/PX4-Autopilot ./scripts/run_sim.sh            # with Gazebo GUI
#   HEADLESS=1 PX4_DIR=~/PX4-Autopilot ./scripts/run_sim.sh # no GUI (server only)
#   NAV=vision PX4_DIR=~/PX4-Autopilot ./scripts/run_sim.sh # GPS-DENIED: VIO + ArUco,
#                                                             GNSS switched off in PX4
#
# Then, in a second terminal:
#   GPS:        python3 mission/rrt_pd_mission.py
#   GPS-denied: python3 mission/gps_denied_inspection.py
set -euo pipefail
PROJECT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"
WORLD=a320_inspection
SPAWN_POSE="${SPAWN_POSE:-0,-35,0.3,0,0,1.5708}"   # landing pad, 35 m south of the aircraft

[ -x "$PX4_DIR/build/px4_sitl_default/bin/px4" ] || {
  echo "PX4 SITL not built. Run:  cd $PX4_DIR && make px4_sitl" >&2; exit 1; }

export GZ_SIM_RESOURCE_PATH="$PROJECT/models:$PX4_DIR/Tools/simulation/gz/models:$PX4_DIR/Tools/simulation/gz/worlds${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"

cleanup() {
  pkill -f "gz sim.*$WORLD" 2>/dev/null || true; pkill -x px4 2>/dev/null || true
  [ -n "${BRIDGE_PID:-}" ] && kill "$BRIDGE_PID" 2>/dev/null || true
}
trap cleanup EXIT INT TERM

# 1) Gazebo
if [ -n "${HEADLESS:-}" ]; then
  gz sim -s -r --headless-rendering "$PROJECT/worlds/$WORLD.sdf" &
else
  gz sim -r "$PROJECT/worlds/$WORLD.sdf" &
fi
echo "Waiting for Gazebo world '$WORLD' ..."
for _ in $(seq 1 120); do
  gz topic -l 2>/dev/null | grep -q "^/world/$WORLD/clock" && break
  sleep 1
done

# 2) PX4 SITL attached to the running Gazebo
if [ "${NAV:-gps}" = "vision" ]; then
  # GPS-denied: our airframe (GNSS off, external vision on) + VIO drone model
  cp "$PROJECT/px4/airframes/4020_gz_x500_inspect_vio" \
     "$PX4_DIR/build/px4_sitl_default/etc/init.d-posix/airframes/"
  AUTOSTART=4020; MODEL=gz_x500_inspect_vio
  # the pose bridge (VIO error model + ArUco fixes -> MAVLink ODOMETRY)
  python3 "$PROJECT/nav/vision_bridge.py" --source gz --fix "${FIX:-aruco}" \
          --start-pose "${START_POSE:-0,-35,90}" > "${BRIDGE_LOG:-/tmp/vision_bridge.out}" 2>&1 &
  BRIDGE_PID=$!
  echo "vision bridge pid $BRIDGE_PID (log ${BRIDGE_LOG:-/tmp/vision_bridge.out})"
else
  AUTOSTART=4010; MODEL=gz_x500_inspect_cam      # airframe 4010 (x500 + camera), GPS
fi
cd "$PX4_DIR/build/px4_sitl_default"
export PX4_GZ_STANDALONE=1 PX4_SYS_AUTOSTART=$AUTOSTART PX4_SIM_MODEL=$MODEL \
       PX4_GZ_WORLD=$WORLD PX4_GZ_MODEL_POSE="$SPAWN_POSE"
if [ -n "${HEADLESS:-}" ]; then
  ./bin/px4 -d
else
  ./bin/px4                   # interactive 'pxh>' shell
fi
