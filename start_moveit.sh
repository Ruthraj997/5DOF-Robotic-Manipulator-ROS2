#!/usr/bin/env bash
set -eo pipefail

WS_DIR="/home/ruthraj/arm_ws"

if pgrep -f "moveit_ros_move_group/move_group" >/dev/null 2>&1; then
  echo "[ERROR] MoveGroup is already running. Avoid duplicate MoveGroup instances (run $WS_DIR/stop_all.sh if needed)."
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

echo "[INFO] Starting MoveIt 2 MoveGroup (connecting to Gazebo controllers, use_sim_time:=true)..."
ros2 launch fully_moveit_config move_group.launch.py use_sim_time:=true "$@" &
LAUNCH_PID=$!

cleanup() {
  echo ""
  echo "[INFO] Stopping MoveGroup..."
  kill -INT "$LAUNCH_PID" 2>/dev/null || true
  wait "$LAUNCH_PID" 2>/dev/null || true
  echo "[INFO] MoveGroup stopped."
}
trap cleanup INT TERM

wait "$LAUNCH_PID"
