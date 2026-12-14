#!/usr/bin/env python3
"""Mirror active gripper_gear_1_joint position to Gazebo JointPositionControllers for mimic joints."""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, Float64


MIMIC_MULTIPLIERS = {
    'gripper_gear_2_joint': 1.0,
    'connector_1_joint': -0.5,
    'connector_2_joint': -0.5,
    'finger_1_joint': 0.8,
    'finger_2_joint': 0.8,
}


class GripperMimicBridge(Node):
    """Subscribes to /joint_states and drives Gazebo mimic joint controllers."""

    def __init__(self) -> None:
        super().__init__('gripper_mimic_bridge')
        self._pubs = {
            jname: self.create_publisher(
                Float64, f'/fully_manipulator/mimic/{jname}/cmd_pos', 10
            )
            for jname in MIMIC_MULTIPLIERS
        }
        self._detach_pub = self.create_publisher(
            Empty, '/fully_manipulator/gripper/detach', 10
        )
        self._initial_detach_count = 0
        self._detach_timer = self.create_timer(0.5, self._publish_initial_detach)
        self.create_subscription(JointState, '/joint_states', self._on_joint_states, 10)
        self.get_logger().info('Gripper mimic bridge active for Gazebo Harmonic.')

    def _publish_initial_detach(self) -> None:
        # Ensure DetachableJoint starts detached once Gazebo and test_cube finish spawning.
        self._detach_pub.publish(Empty())
        self._initial_detach_count += 1
        if self._initial_detach_count >= 10:
            self._detach_timer.cancel()

    def _on_joint_states(self, msg: JointState) -> None:
        try:
            idx = msg.name.index('gripper_gear_1_joint')
        except ValueError:
            return
        q = float(msg.position[idx])
        for jname, mult in MIMIC_MULTIPLIERS.items():
            out = Float64()
            out.data = q * mult
            self._pubs[jname].publish(out)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GripperMimicBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
