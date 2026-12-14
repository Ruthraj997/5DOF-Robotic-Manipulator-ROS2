#!/usr/bin/env bash
set -eo pipefail

WS_DIR="/home/ruthraj/arm_ws"

if pgrep -f "rviz2.*fully_moveit_config/config/moveit\.rviz" >/dev/null 2>&1; then
  echo "[ERROR] MoveIt RViz is already running."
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

echo "[INFO] Starting RViz2 with MoveIt MotionPlanning panel (use_sim_time:=true)..."
ros2 launch fully_moveit_config moveit_rviz.launch.py use_sim_time:=true "$@" &
LAUNCH_PID=$!

cleanup() {
  echo ""
  echo "[INFO] Stopping RViz2..."
  kill -INT "$LAUNCH_PID" 2>/dev/null || true
  wait "$LAUNCH_PID" 2>/dev/null || true
  echo "[INFO] RViz2 stopped."
}
trap cleanup INT TERM

wait "$LAUNCH_PID"
