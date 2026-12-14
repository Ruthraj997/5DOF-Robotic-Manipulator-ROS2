"""Configurable circular trajectory planner & validator with 5-DOF joint-limit and collision awareness."""

from dataclasses import dataclass
import math
import threading
import time
from typing import Callable, List, Optional, Sequence, Tuple

import numpy as np
from std_msgs.msg import Float32

from fully_manipulation.grasp_detector import GraspDetector
from fully_manipulation.robot_controller import ARM_BOUNDS, RobotController


@dataclass
class CircularPlanResult:
    """Validated joint-space circular trajectory or largest safe reachable arc."""

    feasible_full_360: bool
    achieved_degrees: float
    requested_degrees: float
    cartesian_waypoints: List[Tuple[float, float, float]]
    joint_waypoints: List[List[float]]
    limitation_reason: str


class CircularTrajectoryPlanner:
    """Generates, validates, and executes circular transport paths respecting 5-DOF limits."""

    def __init__(
        self,
        controller: RobotController,
        grasp_detector: Optional[GraspDetector] = None,
    ) -> None:
        self._ctrl = controller
        self._node = controller.node
        self._detector = grasp_detector
        self._progress_pub = self._node.create_publisher(
            Float32, '/pick_and_place/circular_progress', 10
        )

    def _publish_progress(self, pct: float) -> None:
        msg = Float32()
        msg.data = float(max(0.0, min(100.0, pct)))
        self._progress_pub.publish(msg)

    @staticmethod
    def _within_bounds_margin(q: Sequence[float], q1_margin: float = 0.005) -> Tuple[bool, str]:
        for idx, (val, (lo, hi)) in enumerate(zip(q, ARM_BOUNDS)):
            m = q1_margin if idx == 0 else -1e-4
            if val < (lo + m) or val > (hi - m):
                return False, f'joint_{idx + 1}={val:.3f}rad near limit [{lo:.2f}, {hi:.2f}]'
        return True, ''

    def plan_circle(
        self,
        center_xy: Sequence[float] = (0.0, 0.0),
        radius: float = 0.19,
        height: float = 0.085,
        clockwise: bool = False,
        num_waypoints: int = 36,
        start_xy: Optional[Sequence[float]] = None,
        max_arc_deg: float = 360.0,
    ) -> CircularPlanResult:
        """Compute full 360-deg circle or largest continuous collision-free reachable arc."""
        cx, cy = float(center_xy[0]), float(center_xy[1])
        r = max(0.02, float(radius))
        z = max(0.055, float(height))
        n_pts = max(8, int(num_waypoints))
        req_deg = max(15.0, min(360.0, float(max_arc_deg)))

        if start_xy is not None:
            theta0 = math.atan2(float(start_xy[1]) - cy, float(start_xy[0]) - cx)
        else:
            pose = self._ctrl.get_current_pose(use_grasp_center=True)
            if pose is not None:
                theta0 = math.atan2(pose.pose.position.y - cy, pose.pose.position.x - cx)
            else:
                theta0 = 0.0

        direction = -1.0 if clockwise else 1.0
        q_seed = self._ctrl.get_current_arm_positions()
        if q_seed is None:
            return CircularPlanResult(False, 0.0, req_deg, [], [], 'No /joint_states available.')

        # Pre-check entry point on the circle starting continuously from q_seed
        x0 = cx + r * math.cos(theta0)
        y0 = cy + r * math.sin(theta0)
        q_entry = self._ctrl.calculate_ik(
            [x0, y0, z],
            enforce_vertical_tool=True,
            yaw_align=math.atan2(y0, x0),
            q_seed=q_seed,
            max_pos_err=0.015,
        )
        if q_entry is None or not self._ctrl.check_state_validity(q_entry, group_name='arm'):
            return CircularPlanResult(
                False,
                0.0,
                req_deg,
                [],
                [],
                f'Circle entry ({x0:.3f}, {y0:.3f}, {z:.3f}) unreachable or in collision.',
            )

        ok_e, e_msg = self._within_bounds_margin(q_entry)
        if not ok_e:
            return CircularPlanResult(False, 0.0, req_deg, [], [], f'Circle entry {e_msg}')

        cart_wps: List[Tuple[float, float, float]] = [(x0, y0, z)]
        joint_wps: List[List[float]] = [q_entry]
        prev_q = q_entry
        achieved_deg = 0.0
        limit_reason = 'Full requested circular arc reachable.'

        step_deg = req_deg / float(n_pts)
        max_step_jump = max(0.45, 2.5 * math.radians(step_deg))

        for i in range(1, n_pts + 1):
            deg = i * step_deg
            theta = theta0 + direction * math.radians(deg)
            xi = cx + r * math.cos(theta)
            yi = cy + r * math.sin(theta)
            yaw_i = math.atan2(yi, xi)

            qi = self._ctrl.calculate_ik(
                [xi, yi, z],
                enforce_vertical_tool=True,
                yaw_align=yaw_i,
                q_seed=prev_q,
                max_pos_err=0.015,
            )
            if qi is None:
                limit_reason = f'IK unreachable at {deg:.1f} deg ({xi:.3f}, {yi:.3f}, {z:.3f}).'
                break

            ok_b, b_msg = self._within_bounds_margin(qi)
            if not ok_b:
                limit_reason = f'5-DOF joint limit reached at {deg:.1f} deg: {b_msg}.'
                break

            max_dq = max(abs(a - b) for a, b in zip(qi, prev_q))
            if max_dq > max_step_jump:
                limit_reason = (
                    f'Joint discontinuity ({max_dq:.2f} rad > {max_step_jump:.2f}) at {deg:.1f} deg '
                    f'(5-DOF joint_1 cannot wrap continuously through +/-pi).'
                )
                break

            if not self._ctrl.check_state_validity(qi, group_name='arm'):
                limit_reason = f'Self/obstacle collision at {deg:.1f} deg ({xi:.3f}, {yi:.3f}, {z:.3f}).'
                break

            cart_wps.append((xi, yi, z))
            joint_wps.append(qi)
            prev_q = qi
            achieved_deg = deg

        full_360 = achieved_deg >= (req_deg - 1e-3) and req_deg >= 359.0
        return CircularPlanResult(
            feasible_full_360=full_360,
            achieved_degrees=float(achieved_deg),
            requested_degrees=float(req_deg),
            cartesian_waypoints=cart_wps,
            joint_waypoints=joint_wps,
            limitation_reason=limit_reason,
        )

    def execute_circular_transport(
        self,
        center_xy: Sequence[float] = (0.0, 0.0),
        radius: float = 0.19,
        height: float = 0.11,
        clockwise: bool = False,
        num_waypoints: int = 36,
        speed_scale: float = 0.5,
        verify_attached: bool = True,
        min_safe_arc_deg: float = 45.0,
        status_cb: Optional[Callable[[str], None]] = None,
    ) -> Tuple[bool, CircularPlanResult]:
        """Plan and execute circular trajectory (full 360° or largest safe arc)."""
        self._publish_progress(0.0)
        plan = self.plan_circle(
            center_xy=center_xy,
            radius=radius,
            height=height,
            clockwise=clockwise,
            num_waypoints=num_waypoints,
        )

        if plan.achieved_degrees < min_safe_arc_deg or len(plan.joint_waypoints) < 3:
            if status_cb:
                status_cb(f'Circular path infeasible ({plan.achieved_degrees:.1f}°): {plan.limitation_reason}')
            return False, plan

        if not plan.feasible_full_360:
            msg = (
                f'5-DOF constraint: full 360° infeasible ({plan.limitation_reason}); '
                f'executing largest safe reachable arc of {plan.achieved_degrees:.1f}°.'
            )
            self._node.get_logger().warn(msg)
            if status_cb:
                status_cb(msg)
        else:
            msg = f'Executing full {plan.achieved_degrees:.1f}° circular trajectory ({len(plan.joint_waypoints)} pts).'
            self._node.get_logger().info(msg)
            if status_cb:
                status_cb(msg)

        # Move smoothly to circle entry waypoint first if needed
        entry_ok = self._ctrl.plan_and_execute_joints(
            plan.joint_waypoints[0],
            group_name='arm',
            pipeline_id='ompl',
            velocity_scaling=max(0.2, min(0.8, float(speed_scale))),
            acceleration_scaling=0.5,
            allowed_planning_time=5.0,
            num_planning_attempts=5,
        )
        if not entry_ok:
            return False, plan

        arc_rad = math.radians(plan.achieved_degrees)
        arc_len = max(0.05, float(radius) * arc_rad)
        nom_speed = 0.05 + 0.15 * max(0.1, min(1.0, float(speed_scale)))
        duration_sec = max(3.0, arc_len / nom_speed)

        stop_monitor = threading.Event()
        attachment_lost = threading.Event()

        def _monitor_loop():
            t0 = time.monotonic()
            while not stop_monitor.is_set() and not self._ctrl.stop_requested:
                frac = min(0.99, (time.monotonic() - t0) / max(0.5, duration_sec))
                self._publish_progress(100.0 * frac)
                if verify_attached and self._detector is not None:
                    if not self._detector.verify_cube_attached_during_motion(max_rel_drift=0.065):
                        attachment_lost.set()
                        self._ctrl.request_stop()
                        self._node.get_logger().error('Cube detachment detected during circular transport!')
                        break
                time.sleep(0.2)

        mon_thread = threading.Thread(target=_monitor_loop, daemon=True)
        mon_thread.start()
        try:
            ok = self._ctrl.execute_joint_waypoints(
                plan.joint_waypoints[1:],
                duration_sec=duration_sec,
                min_dt=0.08,
            )
        finally:
            stop_monitor.set()
            mon_thread.join(timeout=1.0)

        if attachment_lost.is_set() or not ok:
            return False, plan

        self._publish_progress(100.0)
        return True, plan
