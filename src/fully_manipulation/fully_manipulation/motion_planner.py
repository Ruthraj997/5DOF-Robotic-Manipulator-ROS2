"""High-level MoveIt 2 motion planning wrappers with retry/recovery and Cartesian vertical moves."""

from typing import List, Optional, Sequence, Tuple

import numpy as np
from geometry_msgs.msg import PoseStamped

from fully_manipulation.robot_controller import RobotController


class MotionPlanner:
    """Provides reusable arm planning primitives with OMPL + Cartesian execution."""

    def __init__(
        self,
        controller: RobotController,
        home_joints: Sequence[float] = (0.0, 0.0, 0.0, 0.0, 0.0),
        velocity_scaling: float = 0.5,
        acceleration_scaling: float = 0.5,
        planning_time: float = 5.0,
        planning_attempts: int = 5,
    ) -> None:
        self._ctrl = controller
        self._node = controller.node
        self.home_joints = [float(v) for v in home_joints]
        self.velocity_scaling = float(velocity_scaling)
        self.acceleration_scaling = float(acceleration_scaling)
        self.planning_time = float(planning_time)
        self.planning_attempts = int(planning_attempts)

    def get_current_pose(self, use_grasp_center: bool = True) -> Optional[PoseStamped]:
        return self._ctrl.get_current_pose(use_grasp_center=use_grasp_center)

    def calculate_fk(self, joint_positions: Sequence[float]) -> Tuple[np.ndarray, np.ndarray]:
        return self._ctrl.calculate_fk(joint_positions)

    def calculate_ik(
        self,
        target_xyz: Sequence[float],
        enforce_vertical_tool: bool = True,
        yaw_align: float = 0.0,
        q_seed: Optional[Sequence[float]] = None,
    ) -> Optional[List[float]]:
        return self._ctrl.calculate_ik(
            target_xyz=target_xyz,
            enforce_vertical_tool=enforce_vertical_tool,
            yaw_align=yaw_align,
            q_seed=q_seed,
        )

    def move_to_joint_state(
        self,
        joint_positions: Sequence[float],
        pipeline_id: str = 'ompl',
        velocity_scaling: Optional[float] = None,
        acceleration_scaling: Optional[float] = None,
    ) -> bool:
        """Move arm to joint_positions with automatic recovery retry if planning fails."""
        vel = velocity_scaling if velocity_scaling is not None else self.velocity_scaling
        acc = acceleration_scaling if acceleration_scaling is not None else self.acceleration_scaling

        ok = self._ctrl.plan_and_execute_joints(
            joint_positions=joint_positions,
            group_name='arm',
            pipeline_id=pipeline_id,
            velocity_scaling=vel,
            acceleration_scaling=acc,
            allowed_planning_time=self.planning_time,
            num_planning_attempts=self.planning_attempts,
        )
        if ok or self._ctrl.stop_requested:
            return ok

        self._node.get_logger().warn('Primary OMPL plan failed; retrying with extended planning time.')
        return self._ctrl.plan_and_execute_joints(
            joint_positions=joint_positions,
            group_name='arm',
            pipeline_id='ompl',
            velocity_scaling=max(0.25, vel * 0.7),
            acceleration_scaling=max(0.25, acc * 0.7),
            allowed_planning_time=self.planning_time * 2.0,
            num_planning_attempts=max(10, self.planning_attempts * 2),
        )

    def move_home(self) -> bool:
        """Move arm to configured safe home joint configuration."""
        self._node.get_logger().info(f'Moving arm to home joints: {self.home_joints}')
        return self.move_to_joint_state(self.home_joints)

    def move_to_pose(
        self,
        target_xyz: Sequence[float],
        vertical_tool: bool = True,
        yaw_align: float = 0.0,
    ) -> bool:
        """Solve IK for target_xyz and plan collision-free trajectory through MoveIt OMPL."""
        seed = self._ctrl.get_current_arm_positions()
        q_target = self.calculate_ik(
            target_xyz=target_xyz,
            enforce_vertical_tool=vertical_tool,
            yaw_align=yaw_align,
            q_seed=seed,
        )
        if q_target is None:
            self._node.get_logger().error(f'No valid IK found for target pose {target_xyz}')
            return False
        return self.move_to_joint_state(q_target)

    def move_cartesian_vertical(
        self,
        target_z: float,
        xy: Optional[Sequence[float]] = None,
        yaw_align: float = 0.0,
        steps: int = 8,
        duration_sec: float = 1.6,
    ) -> bool:
        """Move TCP vertically in a straight Cartesian line to target_z at constant XY."""
        cur_pose = self.get_current_pose(use_grasp_center=True)
        if cur_pose is None:
            self._node.get_logger().error('Cannot read current pose for Cartesian move.')
            return False

        x = float(xy[0]) if xy is not None else cur_pose.pose.position.x
        y = float(xy[1]) if xy is not None else cur_pose.pose.position.y
        z0 = cur_pose.pose.position.z

        zs = np.linspace(z0, float(target_z), max(2, steps) + 1)[1:]
        waypoints = [[x, y, float(z)] for z in zs]
        return self._ctrl.execute_cartesian_waypoints(
            waypoints_xyz=waypoints,
            yaw_align=yaw_align,
            duration_sec=duration_sec,
        )
