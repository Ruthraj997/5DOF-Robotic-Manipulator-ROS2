#!/usr/bin/env bash
set -uo pipefail

echo "[INFO] Stopping manipulator simulation, MoveIt, and RViz processes..."

PATTERNS=(
  "fully_moveit_config.*bringup\.launch\.py"
  "fully_moveit_config.*move_group\.launch\.py"
  "fully_moveit_config.*moveit_rviz\.launch\.py"
  "fully_description.*gazebo\.launch\.py"
  "fully_manipulation.*manipulation\.launch\.py"
  "gripper_mimic_bridge"
  "pick_and_place"
  "manipulator_control_panel"
  "moveit_ros_move_group/move_group"
  "rviz2.*fully_moveit_config"
  "ros_gz_bridge.*parameter_bridge.*/clock@rosgraph_msgs/msg/Clock"
  "controller_manager.*spawner.*(joint_state_broadcaster|arm_controller|gripper_controller)"
  "gz sim.*empty\.sdf"
  "gz sim server"
  "gz sim gui"
)

stop_pattern() {
  local pat="$1"
  local pids
  pids=$(pgrep -f "$pat" 2>/dev/null || true)
  if [ -n "$pids" ]; then
    echo "  Stopping ($pat): $pids"
    kill -INT $pids 2>/dev/null || true
  fi
}

for pat in "${PATTERNS[@]}"; do
  stop_pattern "$pat"
done

# Also stop robot_state_publisher only if it belongs to fully_manipulator/fully_description
for pid in $(pgrep -f "robot_state_publisher" 2>/dev/null || true); do
  if tr '\0' ' ' < "/proc/$pid/cmdline" 2>/dev/null | grep -qE "fully_description|fully_manipulator|fully_test|launch_params"; then
    # Verify it is not an unrelated robot_state_publisher by checking open files/cwd or stopping only if launch was ours
    echo "  Stopping robot_state_publisher: $pid"
    kill -INT "$pid" 2>/dev/null || true
  fi
done

sleep 2

for pat in "${PATTERNS[@]}"; do
  pids=$(pgrep -f "$pat" 2>/dev/null || true)
  if [ -n "$pids" ]; then
    kill -TERM $pids 2>/dev/null || true
  fi
done

sleep 1
echo "[INFO] Done."
