"""Low-level ROS 2 / MoveIt 2 interface, exact 5-DOF FK/IK, and trajectory execution."""

import threading
import time
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np
from scipy.optimize import minimize
from scipy.spatial.transform import Rotation

import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.node import Node

from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (
    Constraints,
    JointConstraint,
    MoveItErrorCodes,
    RobotState,
    RobotTrajectory,
)
from moveit_msgs.srv import (
    GetCartesianPath,
    GetPositionFK,
    GetPositionIK,
    GetStateValidity,
)
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

ARM_JOINTS = ['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5']
ARM_BOUNDS = [
    (-3.13, 3.13),
    (-1.55, 1.55),
    (-2.07, 2.07),
    (-3.12, 3.12),
    (-1.54, 1.54),
]
GRASP_OFFSET_IN_WRIST = np.array([0.00971, -0.01175, 0.11225], dtype=float)


def _make_transform(xyz: Sequence[float], rpy: Sequence[float]) -> np.ndarray:
    t = np.eye(4)
    t[:3, :3] = Rotation.from_euler('xyz', rpy).as_matrix()
    t[:3, 3] = xyz
    return t


class RobotController:
    """Shared MoveIt 2 action/service client and 5-DOF kinematics interface."""

    def __init__(self, node: Node, bg_spin: bool = True) -> None:
        self.node = node
        self.cb_group = ReentrantCallbackGroup()
        self._bg_spin = bg_spin
        self._stop_requested = threading.Event()

        self._js_lock = threading.Lock()
        self._latest_js: Optional[JointState] = None

        self._js_sub = node.create_subscription(
            JointState,
            '/joint_states',
            self._on_joint_states,
            10,
            callback_group=self.cb_group,
        )

        self._move_ac = ActionClient(
            node, MoveGroup, '/move_action', callback_group=self.cb_group
        )
        self._exec_ac = ActionClient(
            node, ExecuteTrajectory, '/execute_trajectory', callback_group=self.cb_group
        )
        self._ik_cli = node.create_client(
            GetPositionIK, '/compute_ik', callback_group=self.cb_group
        )
        self._fk_cli = node.create_client(
            GetPositionFK, '/compute_fk', callback_group=self.cb_group
        )
        self._val_cli = node.create_client(
            GetStateValidity, '/check_state_validity', callback_group=self.cb_group
        )
        self._cart_cli = node.create_client(
            GetCartesianPath, '/compute_cartesian_path', callback_group=self.cb_group
        )

        self._active_goal_handle = None
        self._goal_lock = threading.Lock()

    def _on_joint_states(self, msg: JointState) -> None:
        with self._js_lock:
            self._latest_js = msg

    def request_stop(self) -> None:
        """Signal abort and cancel any active MoveGroup or ExecuteTrajectory goal."""
        self._stop_requested.set()
        with self._goal_lock:
            if self._active_goal_handle is not None:
                try:
                    self._active_goal_handle.cancel_goal_async()
                except Exception as exc:
                    self.node.get_logger().warn(f'Failed canceling goal: {exc}')

    def clear_stop(self) -> None:
        """Clear abort flag before starting a new sequence."""
        self._stop_requested.clear()

    @property
    def stop_requested(self) -> bool:
        return self._stop_requested.is_set()

    def wait_future(self, future, timeout_sec: float = 15.0) -> bool:
        """Wait for a ROS 2 future without deadlocking under a background executor."""
        deadline = time.monotonic() + timeout_sec
        while not future.done():
            if self._stop_requested.is_set():
                return False
            if time.monotonic() > deadline:
                return False
            if self._bg_spin:
                time.sleep(0.01)
            else:
                rclpy.spin_once(self.node, timeout_sec=0.02)
        return future.done()

    def wait_for_servers(self, timeout_sec: float = 10.0) -> bool:
        """Ensure MoveIt action servers and key services are reachable."""
        ok = (
            self._move_ac.wait_for_server(timeout_sec=timeout_sec)
            and self._exec_ac.wait_for_server(timeout_sec=timeout_sec)
            and self._val_cli.wait_for_service(timeout_sec=timeout_sec)
        )
        if ok:
            self.node.get_logger().info('MoveIt action & validation servers connected.')
        else:
            self.node.get_logger().error('Timed out waiting for MoveIt servers.')
        return ok

    def get_current_joint_state(self, timeout_sec: float = 3.0) -> Optional[JointState]:
        """Return latest JointState message from /joint_states."""
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            with self._js_lock:
                if self._latest_js is not None:
                    return self._latest_js
            if self._bg_spin:
                time.sleep(0.02)
            else:
                rclpy.spin_once(self.node, timeout_sec=0.02)
        return None

    def get_current_arm_positions(self, timeout_sec: float = 3.0) -> Optional[List[float]]:
        """Return ordered [joint_1..joint_5] positions."""
        js = self.get_current_joint_state(timeout_sec=timeout_sec)
        if js is None:
            return None
        name_to_pos: Dict[str, float] = dict(zip(js.name, js.position))
        try:
            return [float(name_to_pos[j]) for j in ARM_JOINTS]
        except KeyError:
            return None

    @staticmethod
    def calculate_fk(joint_positions: Sequence[float]) -> Tuple[np.ndarray, np.ndarray]:
        """Compute exact 4x4 world->wrist_link and world->grasp_center transforms."""
        q1, q2, q3, q4, q5 = [float(x) for x in joint_positions]
        t = _make_transform([0.0, 0.0, 0.0], [np.pi / 2.0, 0.0, 0.0])
        t = t @ _make_transform([0.0, 0.056, 0.0], [0.0, q1, 0.0])
        t = t @ _make_transform([-0.017, 0.04028, -0.01391], [0.0, np.pi / 2.0, 0.0])
        t = t @ _make_transform([0.0, 0.0, 0.0], [0.0, 0.0, q2])
        t = t @ _make_transform([0.0, 0.120, 0.021], [0.0, 0.0, np.pi / 2.0])
        t = t @ _make_transform([0.0, 0.0, 0.0], [0.0, 0.0, q3])
        t = t @ _make_transform([0.08975, 0.0003, 0.0055], [np.pi / 2.0, 0.0, np.pi / 2.0])
        t = t @ _make_transform([0.0, 0.0, 0.0], [0.0, 0.0, q4])
        t = t @ _make_transform([0.0, 0.018017, 0.0255], [0.0, 0.0, -np.pi / 2.0])
        t = t @ _make_transform([0.0, 0.0, 0.0], [-q5, 0.0, 0.0])
        t_wrist = t.copy()
        t_grasp = t @ _make_transform(GRASP_OFFSET_IN_WRIST, [0.0, 0.0, 0.0])
        return t_wrist, t_grasp

    def calculate_fk_moveit(
        self,
        joint_positions: Optional[Sequence[float]] = None,
        link_name: str = 'tcp_link',
    ) -> Optional[PoseStamped]:
        """Query MoveIt /compute_fk service for link pose in world frame."""
        if not self._fk_cli.wait_for_service(timeout_sec=2.0):
            return None
        req = GetPositionFK.Request()
        req.header.frame_id = 'world'
        req.fk_link_names = [link_name]
        if joint_positions is not None:
            rs = RobotState()
            rs.joint_state.name = list(ARM_JOINTS)
            rs.joint_state.position = [float(x) for x in joint_positions]
            req.robot_state = rs
        else:
            js = self.get_current_joint_state()
            if js is not None:
                req.robot_state.joint_state = js
        fut = self._fk_cli.call_async(req)
        if not self.wait_future(fut, timeout_sec=3.0):
            return None
        res = fut.result()
        if res is None or res.error_code.val != MoveItErrorCodes.SUCCESS or not res.pose_stamped:
            return None
        return res.pose_stamped[0]

    def get_current_pose(self, use_grasp_center: bool = True) -> Optional[PoseStamped]:
        """Return current TCP/grasp-center or wrist_link PoseStamped in world frame."""
        q = self.get_current_arm_positions()
        if q is None:
            return None
        t_wrist, t_grasp = self.calculate_fk(q)
        t = t_grasp if use_grasp_center else t_wrist
        ps = PoseStamped()
        ps.header.frame_id = 'world'
        ps.header.stamp = self.node.get_clock().now().to_msg()
        ps.pose.position.x = float(t[0, 3])
        ps.pose.position.y = float(t[1, 3])
        ps.pose.position.z = float(t[2, 3])
        quat = Rotation.from_matrix(t[:3, :3]).as_quat()
        ps.pose.orientation.x = float(quat[0])
        ps.pose.orientation.y = float(quat[1])
        ps.pose.orientation.z = float(quat[2])
        ps.pose.orientation.w = float(quat[3])
        return ps

    def calculate_ik(
        self,
        target_xyz: Sequence[float],
        enforce_vertical_tool: bool = True,
        yaw_align: float = 0.0,
        q_seed: Optional[Sequence[float]] = None,
        max_pos_err: float = 0.012,
    ) -> Optional[List[float]]:
        """Solve 5-DOF IK for grasp_center at target_xyz; falls back to MoveIt /compute_ik."""
        if enforce_vertical_tool:
            target = np.asarray(target_xyz, dtype=float)
            seed_arr = np.asarray(q_seed, dtype=float) if q_seed is not None else None
            seeds: List[List[float]] = []
            if seed_arr is not None:
                seeds.append(seed_arr.tolist())
            for dq1 in (np.pi / 2.0, -np.pi / 2.0):
                q1_0 = float((np.arctan2(target[1], target[0]) + dq1 + np.pi) % (2.0 * np.pi) - np.pi)
                seeds.append([q1_0, -0.6, -1.1, 0.0, -1.3])
                seeds.append([q1_0, 0.6, 1.1, 0.0, 1.3])
                seeds.append([q1_0, 0.3, -1.9, 0.0, -1.4])
                seeds.append([q1_0, -0.3, 1.9, 0.0, 1.4])

            x_des = np.array([np.cos(yaw_align), np.sin(yaw_align), 0.0], dtype=float)
            z_down = np.array([0.0, 0.0, -1.0], dtype=float)

            def objective(q: np.ndarray) -> float:
                _, t_grasp = self.calculate_fk(q)
                pos_err = float(np.sum((t_grasp[:3, 3] - target) ** 2))
                z_err = float(np.sum((t_grasp[:3, 2] - z_down) ** 2))
                x_err = min(
                    float(np.sum((t_grasp[:3, 0] - x_des) ** 2)),
                    float(np.sum((t_grasp[:3, 0] + x_des) ** 2)),
                )
                cont = float(np.sum((q - seed_arr) ** 2)) if seed_arr is not None else 0.0
                return 10000.0 * pos_err + 12.0 * z_err + 0.5 * x_err + 0.02 * cont

            best_res = None
            for idx_s, s in enumerate(seeds):
                res = minimize(
                    objective,
                    s,
                    method='L-BFGS-B',
                    bounds=ARM_BOUNDS,
                    options={'ftol': 1e-13, 'gtol': 1e-10},
                )
                if best_res is None or res.fun < best_res.fun:
                    best_res = res
                # Fast path: if q_seed already converged accurately on the same branch, stop searching
                if idx_s == 0 and seed_arr is not None:
                    _, tg0 = self.calculate_fk(best_res.x)
                    if float(np.linalg.norm(tg0[:3, 3] - target)) <= 0.002 and tg0[2, 2] < -0.95:
                        break

            if best_res is not None:
                _, tg = self.calculate_fk(best_res.x)
                err = float(np.linalg.norm(tg[:3, 3] - target))
                if err <= max_pos_err:
                    return [float(v) for v in best_res.x]
                self.node.get_logger().warn(
                    f'Vertical-tool 5-DOF IK err={err*1000:.2f}mm > {max_pos_err*1000:.1f}mm; trying MoveIt /compute_ik'
                )

        return self.calculate_ik_moveit(target_xyz)

    def calculate_ik_moveit(self, target_xyz: Sequence[float]) -> Optional[List[float]]:
        """Query MoveIt /compute_ik for wrist_link position."""
        if not self._ik_cli.wait_for_service(timeout_sec=2.0):
            return None
        req = GetPositionIK.Request()
        req.ik_request.group_name = 'arm'
        req.ik_request.avoid_collisions = True
        req.ik_request.pose_stamped.header.frame_id = 'world'
        req.ik_request.pose_stamped.pose.position.x = float(target_xyz[0])
        req.ik_request.pose_stamped.pose.position.y = float(target_xyz[1])
        req.ik_request.pose_stamped.pose.position.z = float(target_xyz[2]) + 0.112
        req.ik_request.pose_stamped.pose.orientation.x = 1.0
        req.ik_request.pose_stamped.pose.orientation.w = 0.0
        js = self.get_current_joint_state()
        if js is not None:
            req.ik_request.robot_state.joint_state = js
        fut = self._ik_cli.call_async(req)
        if not self.wait_future(fut, timeout_sec=3.0):
            return None
        res = fut.result()
        if res is None or res.error_code.val != MoveItErrorCodes.SUCCESS:
            return None
        mapping = dict(zip(res.solution.joint_state.name, res.solution.joint_state.position))
        return [float(mapping[j]) for j in ARM_JOINTS]

    def check_state_validity(
        self, joint_positions: Sequence[float], group_name: str = 'arm'
    ) -> bool:
        """Validate collision-free state against MoveIt PlanningScene."""
        req = GetStateValidity.Request()
        req.group_name = group_name
        rs = RobotState()
        rs.joint_state.name = list(ARM_JOINTS)
        rs.joint_state.position = [float(v) for v in joint_positions]
        req.robot_state = rs
        fut = self._val_cli.call_async(req)
        if not self.wait_future(fut, timeout_sec=3.0):
            return False
        res = fut.result()
        return bool(res is not None and res.valid)

    def plan_and_execute_joints(
        self,
        joint_positions: Sequence[float],
        group_name: str = 'arm',
        joint_names: Optional[Sequence[str]] = None,
        pipeline_id: str = 'ompl',
        velocity_scaling: float = 0.5,
        acceleration_scaling: float = 0.5,
        allowed_planning_time: float = 5.0,
        num_planning_attempts: int = 5,
        tolerance: float = 0.01,
    ) -> bool:
        """Plan and execute a joint-space goal through MoveIt /move_action."""
        if self.stop_requested:
            return False
        names = list(joint_names) if joint_names is not None else list(ARM_JOINTS)
        if len(names) != len(joint_positions):
            raise ValueError('joint_names and joint_positions length mismatch')

        goal = MoveGroup.Goal()
        goal.request.group_name = group_name
        goal.request.pipeline_id = pipeline_id
        goal.request.allowed_planning_time = float(allowed_planning_time)
        goal.request.num_planning_attempts = int(num_planning_attempts)
        goal.request.max_velocity_scaling_factor = float(velocity_scaling)
        goal.request.max_acceleration_scaling_factor = float(acceleration_scaling)
        goal.planning_options.plan_only = False
        goal.planning_options.replan = True
        goal.planning_options.replan_attempts = 2

        c = Constraints()
        for jn, val in zip(names, joint_positions):
            jc = JointConstraint()
            jc.joint_name = jn
            jc.position = float(val)
            jc.tolerance_above = tolerance
            jc.tolerance_below = tolerance
            jc.weight = 1.0
            c.joint_constraints.append(jc)
        goal.request.goal_constraints.append(c)

        send_fut = self._move_ac.send_goal_async(goal)
        if not self.wait_future(send_fut, timeout_sec=8.0):
            self.node.get_logger().error('Timed out sending MoveGroup goal.')
            return False
        gh = send_fut.result()
        if gh is None or not gh.accepted:
            self.node.get_logger().error('MoveGroup rejected goal.')
            return False

        with self._goal_lock:
            self._active_goal_handle = gh
        try:
            res_fut = gh.get_result_async()
            if not self.wait_future(res_fut, timeout_sec=allowed_planning_time + 25.0):
                self.node.get_logger().error('MoveGroup goal timed out or stopped.')
                return False
            res = res_fut.result().result
        finally:
            with self._goal_lock:
                self._active_goal_handle = None

        if res.error_code.val != MoveItErrorCodes.SUCCESS:
            self.node.get_logger().error(
                f'MoveGroup failed for group {group_name}: code={res.error_code.val}'
            )
            return False
        return True

    def execute_joint_waypoints(
        self,
        joint_waypoints: Sequence[Sequence[float]],
        duration_sec: float = 3.0,
        min_dt: float = 0.08,
    ) -> bool:
        """Execute pre-validated collision-free joint waypoints via MoveIt ExecuteTrajectory."""
        if self.stop_requested or not joint_waypoints:
            return False

        fresh_start = self.get_current_arm_positions()
        if fresh_start is None:
            self.node.get_logger().error('No /joint_states available for trajectory execution.')
            return False

        full_wps: List[List[float]] = [list(fresh_start)] + [list(q) for q in joint_waypoints]
        traj = RobotTrajectory()
        traj.joint_trajectory.joint_names = list(ARM_JOINTS)
        n_seg = max(1, len(full_wps) - 1)
        dt = max(float(min_dt), float(duration_sec) / n_seg)

        for idx, q in enumerate(full_wps):
            pt_msg = JointTrajectoryPoint()
            pt_msg.positions = [float(v) for v in q]
            pt_msg.time_from_start = Duration(seconds=idx * dt).to_msg()
            traj.joint_trajectory.points.append(pt_msg)

        exec_goal = ExecuteTrajectory.Goal()
        exec_goal.trajectory = traj
        send_fut = self._exec_ac.send_goal_async(exec_goal)
        if not self.wait_future(send_fut, timeout_sec=5.0):
            self.node.get_logger().error('Timed out sending ExecuteTrajectory goal.')
            return False
        gh = send_fut.result()
        if gh is None or not gh.accepted:
            self.node.get_logger().error('ExecuteTrajectory goal rejected.')
            return False

        with self._goal_lock:
            self._active_goal_handle = gh
        try:
            res_fut = gh.get_result_async()
            total_t = n_seg * dt
            if not self.wait_future(res_fut, timeout_sec=total_t + 20.0):
                self.node.get_logger().error('ExecuteTrajectory timed out or stopped.')
                return False
            res = res_fut.result().result
        finally:
            with self._goal_lock:
                self._active_goal_handle = None

        if res.error_code.val != MoveItErrorCodes.SUCCESS:
            self.node.get_logger().error(f'ExecuteTrajectory failed: code={res.error_code.val}')
            return False
        return True

    def execute_cartesian_waypoints(
        self,
        waypoints_xyz: Sequence[Sequence[float]],
        yaw_align: float = 0.0,
        duration_sec: float = 1.6,
    ) -> bool:
        """Execute collision-checked straight-line Cartesian waypoints via MoveIt ExecuteTrajectory."""
        if self.stop_requested:
            return False
        seed = self.get_current_arm_positions()
        if seed is None:
            self.node.get_logger().error('No /joint_states available for Cartesian move.')
            return False

        computed_qs: List[List[float]] = []
        prev_q = seed
        for pt in waypoints_xyz:
            q = self.calculate_ik(
                pt, enforce_vertical_tool=True, yaw_align=yaw_align, q_seed=prev_q
            )
            if q is None:
                self.node.get_logger().error(f'Cartesian waypoint unreachable: {pt}')
                return False
            if not self.check_state_validity(q, group_name='arm'):
                self.node.get_logger().error(f'Cartesian waypoint in collision: {pt}')
                return False
            computed_qs.append(q)
            prev_q = q

        return self.execute_joint_waypoints(computed_qs, duration_sec=duration_sec, min_dt=0.15)
