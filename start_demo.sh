#!/usr/bin/env bash
# One-command live demo: Hikrobot MVS camera + armor detector + panel viewer.
#
#   ./start_demo.sh                 # default 15 ms exposure
#   EXPOSURE_US=3000 ./start_demo.sh
#
# The viewer shows original | detection result | message content.
# Press q in the window (or Ctrl+C here) to stop everything.
set -eo pipefail
cd "$(dirname "$0")"

source /opt/ros/humble/setup.bash

if [ ! -f install/setup.bash ]; then
  echo "[start_demo] first run, building..."
  colcon build
fi
source install/setup.bash

CAM_BIN="$PWD/install/armor_camera/lib/armor_camera/mvs_camera_node"
DET_BIN="$PWD/install/armor_detector_ros/lib/armor_detector_ros/armor_detector_node"

# A previous run may have left a node holding the camera (exclusive access).
for BIN in "$CAM_BIN" "$DET_BIN"; do
  STALE=$(pgrep -f "$BIN" || true)
  if [ -n "$STALE" ]; then
    echo "[start_demo] cleaning stale node(s): $STALE"
    kill -TERM $STALE 2>/dev/null || true
    sleep 1
  fi
done

EXPOSURE_US=${EXPOSURE_US:-15000.0}
GAIN_DB=${GAIN_DB:-0.0}
CONFIG=${CONFIG:-$PWD/src/armor_detector/config/camera.yaml}

echo "[start_demo] config=${CONFIG}"
echo "[start_demo] camera exposure=${EXPOSURE_US} us, gain=${GAIN_DB} dB"
ros2 launch armor_detector_ros mvs.launch.py \
  config:="${CONFIG}" exposure_us:="${EXPOSURE_US}" gain_db:="${GAIN_DB}" &
LAUNCH_PID=$!

sleep 4
echo "[start_demo] opening /armor_detection/panel, press q to quit"
python3 tools/view_topic.py --topic /armor_detection/panel --width 1200 &
VIEW_PID=$!

cleanup() {
  kill -TERM "${VIEW_PID}" 2>/dev/null || true
  kill -INT "${LAUNCH_PID}" 2>/dev/null || true
  sleep 1
  pkill -TERM -f "${CAM_BIN}" 2>/dev/null || true
  pkill -TERM -f "${DET_BIN}" 2>/dev/null || true
  wait 2>/dev/null || true
}
trap cleanup EXIT INT TERM

wait "${VIEW_PID}" || true
