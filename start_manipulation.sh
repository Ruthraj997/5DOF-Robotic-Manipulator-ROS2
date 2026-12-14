#!/usr/bin/env bash
set -eo pipefail

WS_DIR="/home/ruthraj/arm_ws"

if pgrep -f "fully_manipulation.*manipulation\.launch\.py" >/dev/null 2>&1; then
  echo "[ERROR] Manipulation node is already running. Run $WS_DIR/stop_all.sh if needed."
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

echo "[INFO] Starting Pick-and-Place Manipulation node (pass gui:=true for operator GUI)..."
ros2 launch fully_manipulation manipulation.launch.py "$@" &
LAUNCH_PID=$!

cleanup() {
  echo ""
  echo "[INFO] Stopping manipulation node..."
  kill -INT "$LAUNCH_PID" 2>/dev/null || true
  wait "$LAUNCH_PID" 2>/dev/null || true
  echo "[INFO] Manipulation node stopped."
}
trap cleanup INT TERM

wait "$LAUNCH_PID"
