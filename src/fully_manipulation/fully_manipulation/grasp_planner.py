"""Dynamic grasp & placement pose calculator with workspace validation and live target re-planning."""

from dataclasses import dataclass
import math
from typing import List, Optional, Sequence, Tuple

import numpy as np
from scipy.spatial.transform import Rotation

from fully_manipulation.object_tracker import ObjectPoseClient
from fully_manipulation.robot_controller import GRASP_OFFSET_IN_WRIST, RobotController


@dataclass
class GraspPlan:
    """Computed waypoints and joint solutions for grasping a tracked object."""

    object_xyz: Tuple[float, float, float]
    pre_grasp_xyz: Tuple[float, float, float]
    grasp_xyz: Tuple[float, float, float]
    lift_xyz: Tuple[float, float, float]
    yaw_align: float
    q_pre_grasp: List[float]
    q_grasp: List[float]


class GraspPlanner:
    """Computes reachable grasp trajectories from live object poses and relative transforms."""

    MIN_RADIUS_M = 0.125
    MAX_RADIUS_M = 0.245

    def __init__(
        self,
        controller: RobotController,
        tracker: ObjectPoseClient,
        pre_grasp_clearance: float = 0.070,
        grasp_z_offset: float = 0.004,
        lift_z: float = 0.105,
        place_z_offset: float = 0.008,
    ) -> None:
        self._ctrl = controller
        self._node = controller.node
        self._tracker = tracker
        self.pre_grasp_clearance = float(pre_grasp_clearance)
        self.grasp_z_offset = float(grasp_z_offset)
        self.lift_z = float(lift_z)
        self.place_z_offset = float(place_z_offset)

    def get_dynamic_target_xyz(self, lookahead_sec: float = 0.5) -> Optional[Tuple[float, float, float]]:
        """Read latest tracked object XYZ, applying linear velocity lookahead only if moving."""
        xyz = self._tracker.get_latest_xyz()
        if xyz is None:
            return None
        if self._tracker.is_moving():
            pred = self._tracker.predict_xyz(lookahead_sec=lookahead_sec)
            if pred is not None:
                return pred
        return xyz

    def check_reachable_xy(self, xyz: Sequence[float]) -> Tuple[bool, str]:
        r = math.hypot(float(xyz[0]), float(xyz[1]))
        if r < self.MIN_RADIUS_M:
            return False, f'Target radius {r:.3f}m < min {self.MIN_RADIUS_M:.3f}m'
        if r > self.MAX_RADIUS_M:
            return False, f'Target radius {r:.3f}m > max {self.MAX_RADIUS_M:.3f}m'
        return True, f'Radius {r:.3f}m within workspace'

    def plan_grasp(
        self,
        object_xyz: Optional[Sequence[float]] = None,
        retry_offset_xy: Tuple[float, float] = (0.0, 0.0),
    ) -> Tuple[Optional[GraspPlan], str]:
        """Compute verified pre-grasp, grasp, and lift coordinates + IK solutions."""
        raw_xyz = (
            (float(object_xyz[0]), float(object_xyz[1]), float(object_xyz[2]))
            if object_xyz is not None
            else self.get_dynamic_target_xyz()
        )
        if raw_xyz is None:
            return None, 'No fresh tracked pose available for grasp calculation.'

        tx = raw_xyz[0] + float(retry_offset_xy[0])
        ty = raw_xyz[1] + float(retry_offset_xy[1])
        tz = raw_xyz[2]

        ok_r, r_msg = self.check_reachable_xy([tx, ty, tz])
        if not ok_r:
            return None, r_msg

        yaw = math.atan2(ty, tx)
        pre_z = max(tz + self.pre_grasp_clearance, 0.080)
        grasp_z = max(tz + self.grasp_z_offset, 0.020)
        lift_z = max(self.lift_z, pre_z + 0.015)

        pre_xyz = (tx, ty, pre_z)
        grasp_xyz = (tx, ty, grasp_z)
        lift_xyz = (tx, ty, lift_z)

        q_seed = self._ctrl.get_current_arm_positions()
        q_pre = self._ctrl.calculate_ik(
            pre_xyz, enforce_vertical_tool=True, yaw_align=yaw, q_seed=q_seed
        )
        if q_pre is None:
            return None, f'Pre-grasp pose {pre_xyz} unreachable by 5-DOF IK.'
        if not self._ctrl.check_state_validity(q_pre, group_name='arm'):
            return None, f'Pre-grasp state in collision at {pre_xyz}.'

        q_grasp = self._ctrl.calculate_ik(
            grasp_xyz, enforce_vertical_tool=True, yaw_align=yaw, q_seed=q_pre
        )
        if q_grasp is None:
            return None, f'Grasp pose {grasp_xyz} unreachable by 5-DOF IK.'

        return (
            GraspPlan(
                object_xyz=raw_xyz,
                pre_grasp_xyz=pre_xyz,
                grasp_xyz=grasp_xyz,
                lift_xyz=lift_xyz,
                yaw_align=yaw,
                q_pre_grasp=q_pre,
                q_grasp=q_grasp,
            ),
            f'Calculated grasp plan for ({tx:.3f}, {ty:.3f}, {tz:.3f})',
        )

    def target_shifted(self, reference_xyz: Sequence[float], threshold_m: float = 0.012) -> bool:
        """Return True if live tracked cube moved beyond threshold_m from reference_xyz."""
        cur = self._tracker.get_latest_xyz()
        if cur is None:
            return False
        dist = math.sqrt(
            (cur[0] - float(reference_xyz[0])) ** 2
            + (cur[1] - float(reference_xyz[1])) ** 2
            + (cur[2] - float(reference_xyz[2])) ** 2
        )
        return dist > float(threshold_m)

    def compute_relative_transform_in_wrist(
        self,
    ) -> Tuple[Tuple[float, float, float], Tuple[float, float, float, float]]:
        """Preserve actual live cube pose relative to wrist_link when attaching after grasp."""
        q_now = self._ctrl.get_current_arm_positions()
        ps = self._tracker.get_latest_pose()
        if q_now is None or ps is None:
            return (
                (float(GRASP_OFFSET_IN_WRIST[0]), float(GRASP_OFFSET_IN_WRIST[1]), float(GRASP_OFFSET_IN_WRIST[2])),
                (0.0, 0.0, 0.0, 1.0),
            )
        t_wrist, _ = self._ctrl.calculate_fk(q_now)
        t_cube = np.eye(4)
        p = ps.pose.position
        o = ps.pose.orientation
        t_cube[:3, 3] = [p.x, p.y, p.z]
        quat_norm = math.sqrt(o.x * o.x + o.y * o.y + o.z * o.z + o.w * o.w)
        if quat_norm > 1e-6:
            t_cube[:3, :3] = Rotation.from_quat([o.x / quat_norm, o.y / quat_norm, o.z / quat_norm, o.w / quat_norm]).as_matrix()

        t_rel = np.linalg.inv(t_wrist) @ t_cube
        pos_rel = (float(t_rel[0, 3]), float(t_rel[1, 3]), float(t_rel[2, 3]))
        q_rel = Rotation.from_matrix(t_rel[:3, :3]).as_quat()
        return pos_rel, (float(q_rel[0]), float(q_rel[1]), float(q_rel[2]), float(q_rel[3]))
