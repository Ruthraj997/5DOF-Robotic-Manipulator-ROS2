"""Gripper actuation through MoveIt 2 gripper_controller + Gazebo DetachableJoint attach/detach."""

import time
from std_msgs.msg import Empty

from fully_manipulation.robot_controller import RobotController


class GripperController:
    """Controls the symmetric two-finger gripper and Gazebo physics grasp attachment."""

    def __init__(
        self,
        controller: RobotController,
        open_pos: float = 0.65,
        close_pos: float = 0.14,
    ) -> None:
        self._ctrl = controller
        self._node = controller.node
        self.open_pos = float(open_pos)
        self.close_pos = float(close_pos)
        self._attach_pub = self._node.create_publisher(
            Empty, '/fully_manipulator/gripper/attach', 10
        )
        self._detach_pub = self._node.create_publisher(
            Empty, '/fully_manipulator/gripper/detach', 10
        )

    def _move_gripper(self, target_rad: float) -> bool:
        target = max(-0.25, min(0.785398, float(target_rad)))
        return self._ctrl.plan_and_execute_joints(
            joint_positions=[target],
            group_name='gripper',
            joint_names=['gripper_gear_1_joint'],
            pipeline_id='ompl',
            velocity_scaling=0.8,
            acceleration_scaling=0.8,
            allowed_planning_time=3.0,
            num_planning_attempts=3,
            tolerance=0.015,
        )

    def open_gripper(self, position: float = None) -> bool:
        """Open both gripper fingers symmetrically."""
        pos = self.open_pos if position is None else float(position)
        self._node.get_logger().info(f'Opening gripper to {pos:.3f} rad.')
        return self._move_gripper(pos)

    def close_gripper(self, position: float = None) -> bool:
        """Close both gripper fingers physically onto target object."""
        pos = self.close_pos if position is None else float(position)
        self._node.get_logger().info(f'Closing gripper to {pos:.3f} rad for physical contact.')
        return self._move_gripper(pos)

    def get_gear_position(self) -> float:
        js = self._ctrl.get_current_joint_state()
        if js is not None:
            m = dict(zip(js.name, js.position))
            if 'gripper_gear_1_joint' in m:
                return float(m['gripper_gear_1_joint'])
        return float('nan')

    def attach_gazebo(self) -> None:
        """Activate Gazebo DetachableJoint ONLY AFTER GraspDetector verifies dual-finger contact."""
        self._attach_pub.publish(Empty())
        time.sleep(0.15)
        self._node.get_logger().info('Triggered Gazebo DetachableJoint attach (post-verification).')

    def detach_gazebo(self) -> None:
        """Release Gazebo DetachableJoint so object falls/settles under gravity."""
        self._detach_pub.publish(Empty())
        time.sleep(0.15)
        self._node.get_logger().info('Triggered Gazebo DetachableJoint detach.')
