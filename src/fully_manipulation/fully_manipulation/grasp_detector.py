"""Gazebo contact-sensor and geometry-based grasp verification and release verification."""

from dataclasses import dataclass
import math
import threading
import time
from typing import Optional, Tuple

from ros_gz_interfaces.msg import Contacts
from std_msgs.msg import String

from fully_manipulation.object_tracker import ObjectPoseClient
from fully_manipulation.robot_controller import RobotController


@dataclass
class GraspCheckResult:
    """Detailed outcome of a physical grasp verification check."""

    grasped: bool
    finger_1_contact: bool
    finger_2_contact: bool
    cube_distance_m: Optional[float]
    gear_pos_rad: Optional[float]
    reason: str


class GraspDetector:
    """Verifies physical finger-1 & finger-2 contacts, grasp stability, and clean release."""

    def __init__(
        self,
        controller: RobotController,
        tracker: ObjectPoseClient,
        target_model: str = 'test_cube',
        contact_window_sec: float = 0.45,
        max_grasp_dist_m: float = 0.048,
    ) -> None:
        self._ctrl = controller
        self._node = controller.node
        self._tracker = tracker
        self.target_model = str(target_model)
        self.contact_window_sec = float(contact_window_sec)
        self.max_grasp_dist_m = float(max_grasp_dist_m)

        self._lock = threading.Lock()
        self._f1_last_wall: float = 0.0
        self._f2_last_wall: float = 0.0
        self._f1_count: int = 0
        self._f2_count: int = 0
        self._last_verify_text: str = 'IDLE'

        cb_group = getattr(self._node, 'cb_group', None)
        self._node.create_subscription(
            Contacts, '/finger_1/contact', self._on_f1, 20, callback_group=cb_group
        )
        self._node.create_subscription(
            Contacts, '/finger_2/contact', self._on_f2, 20, callback_group=cb_group
        )
        self._contact_pub = self._node.create_publisher(String, '/grasp_detector/contacts', 10)
        self._node.create_timer(0.2, self._publish_contact_state, callback_group=cb_group)

    def _matches_target(self, msg: Contacts) -> int:
        hits = 0
        for c in msg.contacts:
            if self.target_model in c.collision1.name or self.target_model in c.collision2.name:
                hits += 1
        return hits

    def _on_f1(self, msg: Contacts) -> None:
        hits = self._matches_target(msg)
        with self._lock:
            if hits > 0:
                self._f1_last_wall = time.monotonic()
                self._f1_count = hits
            else:
                self._f1_count = 0

    def _on_f2(self, msg: Contacts) -> None:
        hits = self._matches_target(msg)
        with self._lock:
            if hits > 0:
                self._f2_last_wall = time.monotonic()
                self._f2_count = hits
            else:
                self._f2_count = 0

    def get_finger_contacts(self) -> Tuple[bool, bool]:
        now = time.monotonic()
        with self._lock:
            f1 = (now - self._f1_last_wall) <= self.contact_window_sec and self._f1_count > 0
            f2 = (now - self._f2_last_wall) <= self.contact_window_sec and self._f2_count > 0
        return f1, f2

    def _publish_contact_state(self) -> None:
        f1, f2 = self.get_finger_contacts()
        msg = String()
        msg.data = f'F1:{"CONTACT" if f1 else "NONE"} | F2:{"CONTACT" if f2 else "NONE"} | {self._last_verify_text}'
        self._contact_pub.publish(msg)

    def _measure_grasp_gap(self) -> Tuple[Optional[float], Optional[float]]:
        js = self._ctrl.get_current_joint_state()
        gear = None
        if js is not None:
            mapping = dict(zip(js.name, js.position))
            if 'gripper_gear_1_joint' in mapping:
                gear = float(mapping['gripper_gear_1_joint'])

        pose = self._ctrl.get_current_pose(use_grasp_center=True)
        cube_xyz = self._tracker.get_latest_xyz(max_age_sec=1.5)
        dist = None
        if pose is not None and cube_xyz is not None:
            gp = pose.pose.position
            dist = math.sqrt(
                (gp.x - cube_xyz[0]) ** 2
                + (gp.y - cube_xyz[1]) ** 2
                + (gp.z - cube_xyz[2]) ** 2
            )
        return dist, gear

    def verify_grasp(self, timeout_sec: float = 1.8, hold_sec: float = 0.25) -> GraspCheckResult:
        """Verify BOTH fingers physically contact test_cube within grasp envelope before attaching."""
        deadline = time.monotonic() + float(timeout_sec)
        both_since: Optional[float] = None
        last_res = GraspCheckResult(False, False, False, None, None, 'Pending')

        while time.monotonic() < deadline and not self._ctrl.stop_requested:
            f1, f2 = self.get_finger_contacts()
            dist, gear = self._measure_grasp_gap()
            in_region = dist is not None and dist <= self.max_grasp_dist_m
            gear_ok = gear is None or (0.04 <= gear <= 0.50)

            if f1 and f2 and in_region and gear_ok:
                if both_since is None:
                    both_since = time.monotonic()
                if (time.monotonic() - both_since) >= hold_sec:
                    res = GraspCheckResult(
                        grasped=True,
                        finger_1_contact=True,
                        finger_2_contact=True,
                        cube_distance_m=dist,
                        gear_pos_rad=gear,
                        reason=(
                            f'Verified dual-finger grasp (F1=True, F2=True, '
                            f'dist={dist*1000:.1f}mm, gear={gear:.3f}rad)'
                        ),
                    )
                    self._last_verify_text = 'VERIFIED'
                    self._node.get_logger().info(res.reason)
                    return res
            else:
                both_since = None

            last_res = GraspCheckResult(
                grasped=False,
                finger_1_contact=f1,
                finger_2_contact=f2,
                cube_distance_m=dist,
                gear_pos_rad=gear,
                reason=(
                    f'Grasp verification failed: F1={f1}, F2={f2}, '
                    f'dist={f"{dist*1000:.1f}mm" if dist is not None else "N/A"}, '
                    f'gear={f"{gear:.3f}" if gear is not None else "N/A"}'
                ),
            )
            time.sleep(0.05)

        self._last_verify_text = 'FAILED'
        self._node.get_logger().warn(last_res.reason)
        return last_res

    def verify_lift_stability(
        self, expected_min_z: float = 0.055, max_rel_drift: float = 0.050
    ) -> Tuple[bool, str]:
        """Confirm cube lifted off the ground and stays held at grasp center."""
        time.sleep(0.15)
        cube_xyz = self._tracker.get_latest_xyz(max_age_sec=1.5)
        if cube_xyz is None:
            return False, 'Object pose lost during lift stability check.'
        dist, _ = self._measure_grasp_gap()
        if cube_xyz[2] < expected_min_z:
            return False, f'Cube failed to lift: z={cube_xyz[2]:.4f}m < {expected_min_z:.4f}m'
        if dist is None or dist > max_rel_drift:
            return (
                False,
                f'Cube slipped during lift: grasp distance={f"{dist:.4f}m" if dist is not None else "N/A"}',
            )
        return True, f'Lift stable: cube z={cube_xyz[2]:.4f}m, grasp dist={dist*1000:.1f}mm'

    def verify_cube_attached_during_motion(self, max_rel_drift: float = 0.055) -> bool:
        """Check during transport that cube tracks the gripper grasp center."""
        dist, _ = self._measure_grasp_gap()
        return dist is not None and dist <= max_rel_drift

    def verify_release(
        self, max_cube_z: float = 0.045, min_sep_from_grasp: float = 0.025
    ) -> Tuple[bool, str]:
        """Verify cube rests on ground after release/detach and does not follow rising wrist."""
        time.sleep(0.25)
        cube_xyz = self._tracker.get_latest_xyz(max_age_sec=1.5)
        if cube_xyz is None:
            return False, 'Object pose lost during release verification.'
        dist, _ = self._measure_grasp_gap()
        if cube_xyz[2] > max_cube_z:
            return False, f'Cube still elevated after release: z={cube_xyz[2]:.4f}m > {max_cube_z:.4f}m'
        if dist is not None and dist < min_sep_from_grasp:
            return False, f'Cube still stuck near wrist after retreat: sep={dist*1000:.1f}mm'
        self._last_verify_text = 'RELEASED'
        return True, f'Release verified: cube on ground z={cube_xyz[2]:.4f}m, wrist sep={(dist or 0)*1000:.1f}mm'
