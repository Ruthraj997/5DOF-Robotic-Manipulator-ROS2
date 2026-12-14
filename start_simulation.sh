#!/usr/bin/env bash
set -eo pipefail

WS_DIR="/home/ruthraj/arm_ws"

if pgrep -f "gz sim server" >/dev/null 2>&1 || pgrep -f "fully_description.*gazebo\.launch\.py" >/dev/null 2>&1; then
  echo "[ERROR] Gazebo simulation is already running. Run $WS_DIR/stop_all.sh first."
  exit 1
fi

set +u
source /opt/ros/jazzy/setup.bash
if [ ! -f "$WS_DIR/install/setup.bash" ]; then
  echo "[ERROR] Workspace not built. Run: cd $WS_DIR && colcon build --symlink-install"
  exit 1
fi
source "$WS_DIR/install/setup.bash"
set -u

export GZ_SIM_RESOURCE_PATH="$WS_DIR/install/fully_description/share${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"

echo "[INFO] Starting Gazebo Harmonic simulation + ros2_control controllers..."
ros2 launch fully_description gazebo.launch.py "$@" &
LAUNCH_PID=$!

cleanup() {
  echo ""
  echo "[INFO] Stopping simulation..."
  kill -INT "$LAUNCH_PID" 2>/dev/null || true
  wait "$LAUNCH_PID" 2>/dev/null || true
  echo "[INFO] Simulation stopped."
}
trap cleanup INT TERM

wait "$LAUNCH_PID"
