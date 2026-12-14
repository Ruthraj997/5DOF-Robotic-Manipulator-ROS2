#!/usr/bin/env bash
set -eo pipefail

WS_DIR="/home/ruthraj/arm_ws"

if pgrep -f "gz sim server" >/dev/null 2>&1 || pgrep -f "moveit_ros_move_group/move_group" >/dev/null 2>&1; then
  echo "[ERROR] Existing simulation or MoveGroup process detected. Run $WS_DIR/stop_all.sh first."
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

echo "[INFO] Starting complete system (Gazebo + ros2_control + MoveGroup + RViz)..."
echo "[INFO] Tip: pass use_rviz:=false to skip RViz or headless:=true for headless Gazebo."
ros2 launch fully_moveit_config bringup.launch.py "$@" &
LAUNCH_PID=$!

cleanup() {
  echo ""
  echo "[INFO] Shutting down complete manipulator stack..."
  kill -INT "$LAUNCH_PID" 2>/dev/null || true
  wait "$LAUNCH_PID" 2>/dev/null || true
  echo "[INFO] Shutdown complete."
}
trap cleanup INT TERM

wait "$LAUNCH_PID"
