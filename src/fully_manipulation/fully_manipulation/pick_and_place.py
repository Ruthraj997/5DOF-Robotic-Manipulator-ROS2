"""18-state Contact-Verified Pick-and-Place & Circular Transport state machine."""

import argparse
from enum import Enum
import math
import threading
import time
from typing import Optional, Sequence, Tuple

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger

from fully_manipulation.circular_trajectory import CircularTrajectoryPlanner
from fully_manipulation.grasp_detector import GraspDetector
from fully_manipulation.grasp_planner import GraspPlan, GraspPlanner
from fully_manipulation.gripper_controller import GripperController
from fully_manipulation.motion_planner import MotionPlanner
from fully_manipulation.object_manager import ObjectManager, ObjectTarget
from fully_manipulation.object_tracker import ObjectPoseClient
from fully_manipulation.planning_scene import GRIPPER_TOUCH_LINKS, PlanningSceneManager
from fully_manipulation.robot_controller import RobotController


class ManipState(str, Enum):
    """Explicit state machine states for physically verified manipulation."""

    IDLE = 'IDLE'
    DETECT_OBJECT = 'DETECT_OBJECT'
    UPDATE_OBJECT_POSE = 'UPDATE_OBJECT_POSE'
    CALCULATE_GRASP_POSE = 'CALCULATE_GRASP_POSE'
    PLAN_PRE_GRASP = 'PLAN_PRE_GRASP'
    APPROACH = 'APPROACH'
    CLOSE_GRIPPER = 'CLOSE_GRIPPER'
    VERIFY_GRASP = 'VERIFY_GRASP'
    ATTACH_OBJECT = 'ATTACH_OBJECT'
    LIFT = 'LIFT'
    CIRCULAR_TRANSPORT = 'CIRCULAR_TRANSPORT'
    PLACE_APPROACH = 'PLACE_APPROACH'
    LOWER_OBJECT = 'LOWER_OBJECT'
    RELEASE = 'RELEASE'
    DETACH_OBJECT = 'DETACH_OBJECT'
    VERIFY_RELEASE = 'VERIFY_RELEASE'
    RETURN_HOME = 'RETURN_HOME'
    COMPLETE = 'COMPLETE'
    RETRY_RECOVERY = 'RETRY_RECOVERY'
    ERROR = 'ERROR'


class PickAndPlacePipeline:
    """Reusable high-level manipulation API coordinating tracking, grasping, circular motion, and MoveIt."""

    def __init__(
        self,
        controller: RobotController,
        planner: MotionPlanner,
        gripper: GripperController,
        scene: PlanningSceneManager,
        objects: ObjectManager,
        tracker: ObjectPoseClient,
        grasp_detector: GraspDetector,
        grasp_planner: GraspPlanner,
        circular_planner: CircularTrajectoryPlanner,
        pre_grasp_z: float = 0.090,
        grasp_z: float = 0.024,
        lift_z: float = 0.105,
        place_z: float = 0.028,
        use_obstacle: bool = False,
        obstacle_id: str = 'barrier_wall',
        obstacle_position: Sequence[float] = (0.13, 0.13, 0.075),
        obstacle_size: Sequence[float] = (0.04, 0.04, 0.15),
        max_grasp_retries: int = 2,
        enable_circular_transport: bool = True,
        circular_center: Sequence[float] = (0.0, 0.0),
        circular_radius: float = 0.19,
        circular_height: float = 0.085,
        circular_clockwise: bool = False,
        circular_waypoints: int = 36,
        circular_speed: float = 0.5,
        status_cb=None,
        state_cb=None,
    ) -> None:
        self.ctrl = controller
        self.planner = planner
        self.gripper = gripper
        self.scene = scene
        self.objects = objects
        self.tracker = tracker
        self.detector = grasp_detector
        self.grasp_planner = grasp_planner
        self.circular = circular_planner
        self.node = controller.node

        self.pre_grasp_z = float(pre_grasp_z)
        self.grasp_z = float(grasp_z)
        self.lift_z = float(lift_z)
        self.place_z = float(place_z)
        self.use_obstacle = bool(use_obstacle)
        self.obstacle_id = obstacle_id
        self.obstacle_position = [float(v) for v in obstacle_position]
        self.obstacle_size = [float(v) for v in obstacle_size]
        self.max_grasp_retries = int(max_grasp_retries)

        self.enable_circular_transport = bool(enable_circular_transport)
        self.circular_center = [float(v) for v in circular_center]
        self.circular_radius = float(circular_radius)
        self.circular_height = float(circular_height)
        self.circular_clockwise = bool(circular_clockwise)
        self.circular_waypoints = int(circular_waypoints)
        self.circular_speed = float(circular_speed)

        self._status_cb = status_cb
        self._state_cb = state_cb
        self.state = ManipState.IDLE
        self._scene_initialized = False

    def _set_state(self, new_state: ManipState, message: Optional[str] = None) -> None:
        self.state = new_state
        if self._state_cb is not None:
            self._state_cb(new_state.value)
        if message:
            self._status(f'[{new_state.value}] {message}')

    def _status(self, msg: str) -> None:
        self.node.get_logger().info(msg)
        if self._status_cb is not None:
            self._status_cb(msg)

    # ---- Exposed reusable API ----
    def move_home(self) -> bool:
        return self.planner.move_home()

    def open_gripper(self) -> bool:
        return self.gripper.open_gripper()

    def close_gripper(self) -> bool:
        return self.gripper.close_gripper()

    def get_current_pose(self):
        return self.planner.get_current_pose()

    def calculate_ik(self, target_xyz: Sequence[float], yaw_align: float = 0.0):
        return self.planner.calculate_ik(target_xyz, enforce_vertical_tool=True, yaw_align=yaw_align)

    def calculate_fk(self, joint_positions: Sequence[float]):
        return self.planner.calculate_fk(joint_positions)

    def move_to_pose(self, target_xyz: Sequence[float], yaw_align: float = 0.0) -> bool:
        return self.planner.move_to_pose(target_xyz, vertical_tool=True, yaw_align=yaw_align)

    def move_to_joint_state(self, joint_positions: Sequence[float]) -> bool:
        return self.planner.move_to_joint_state(joint_positions)

    def add_collision_object(
        self, obj_id: str, size: Sequence[float], position: Sequence[float]
    ) -> bool:
        return self.scene.add_collision_object(obj_id=obj_id, size=size, position=position)

    def attach_object(self, obj_id: str) -> bool:
        return self.scene.attach_object(obj_id=obj_id)

    def detach_object(self, obj_id: str) -> bool:
        return self.scene.detach_object(obj_id=obj_id)

    def sync_scene(self, obj_xyz: Sequence[float]) -> bool:
        """Ensure ground plane, live cube pose, and optional obstacle exist in MoveIt PlanningScene."""
        if not self._scene_initialized:
            if not self.scene.setup_ground_plane():
                return False
            self._scene_initialized = True
        self.scene.detach_object(self.objects.object_id)
        if not self.scene.add_collision_object(
            obj_id=self.objects.object_id,
            size=self.objects.cube_size,
            position=obj_xyz,
        ):
            return False
        if self.use_obstacle:
            if not self.scene.add_collision_object(
                obj_id=self.obstacle_id,
                size=self.obstacle_size,
                position=self.obstacle_position,
            ):
                return False
        else:
            self.scene.remove_collision_object(self.obstacle_id)
        return True

    def execute_pick(self) -> Tuple[bool, Optional[GraspPlan]]:
        """States 1-10: Detect -> Track -> Plan -> Approach -> Close -> Verify Contact -> Attach -> Lift."""
        attempt = 0
        retry_offsets = [(0.0, 0.0), (0.004, 0.0), (-0.004, 0.004)]

        while attempt <= self.max_grasp_retries and not self.ctrl.stop_requested:
            offset_xy = retry_offsets[min(attempt, len(retry_offsets) - 1)]

            self._set_state(ManipState.DETECT_OBJECT, 'Waiting for fresh object pose from tracker...')
            pose_msg = self.tracker.wait_for_fresh_pose(timeout_sec=4.0)
            if pose_msg is None:
                self._set_state(ManipState.ERROR, 'Object detection failed: /object_tracker/object_pose missing/stale.')
                return False, None

            self._set_state(ManipState.UPDATE_OBJECT_POSE, 'Reading latest object coordinates & updating PlanningScene...')
            live_xyz = self.grasp_planner.get_dynamic_target_xyz(lookahead_sec=0.4)
            if live_xyz is None or not self.sync_scene(live_xyz):
                self._set_state(ManipState.ERROR, 'Failed syncing PlanningScene with live cube pose.')
                return False, None

            self._set_state(
                ManipState.CALCULATE_GRASP_POSE,
                f'Calculating grasp IK for live pose ({live_xyz[0]:.3f}, {live_xyz[1]:.3f}, {live_xyz[2]:.3f}) [attempt {attempt + 1}]',
            )
            plan, msg = self.grasp_planner.plan_grasp(object_xyz=live_xyz, retry_offset_xy=offset_xy)
            if plan is None:
                self._set_state(ManipState.ERROR, f'Grasp calculation failed: {msg}')
                return False, None

            self._set_state(ManipState.PLAN_PRE_GRASP, f'Opening gripper & moving above target {plan.pre_grasp_xyz}')
            self.gripper.detach_gazebo()
            self.scene.allow_collision(self.objects.object_id, GRIPPER_TOUCH_LINKS, allow=False)
            if not self.open_gripper():
                self._set_state(ManipState.ERROR, 'Failed to open gripper before pre-grasp.')
                return False, None
            if not self.move_to_joint_state(plan.q_pre_grasp):
                self._set_state(ManipState.ERROR, 'Failed to move arm to pre-grasp pose.')
                return False, None

            # Dynamic target check before committing to Cartesian descent
            if self.grasp_planner.target_shifted(plan.object_xyz, threshold_m=0.012):
                self._set_state(ManipState.UPDATE_OBJECT_POSE, 'Target moved during pre-grasp; replanning approach...')
                attempt += 1
                continue

            self._set_state(ManipState.APPROACH, f'Descending slowly toward cube z={plan.grasp_xyz[2]:.3f}m')
            self.scene.allow_collision(self.objects.object_id, GRIPPER_TOUCH_LINKS, allow=True)
            if not self.planner.move_cartesian_vertical(
                target_z=plan.grasp_xyz[2],
                xy=[plan.grasp_xyz[0], plan.grasp_xyz[1]],
                yaw_align=plan.yaw_align,
                steps=8,
                duration_sec=1.8,
            ):
                self.scene.allow_collision(self.objects.object_id, GRIPPER_TOUCH_LINKS, allow=False)
                self._set_state(ManipState.ERROR, 'Cartesian approach failed.')
                return False, None

            self._set_state(ManipState.CLOSE_GRIPPER, 'Closing both fingers physically onto cube...')
            if not self.close_gripper():
                self._set_state(ManipState.ERROR, 'Gripper close action failed.')
                return False, None

            self._set_state(ManipState.VERIFY_GRASP, 'Checking dual-finger contact sensors & grasp envelope...')
            chk = self.detector.verify_grasp(timeout_sec=1.8, hold_sec=0.25)
            if chk.grasped:
                self._set_state(ManipState.ATTACH_OBJECT, f'{chk.reason} -> attaching cube...')
                pos_rel, quat_rel = self.grasp_planner.compute_relative_transform_in_wrist()
                self.gripper.attach_gazebo()
                if not self.scene.attach_object(
                    obj_id=self.objects.object_id,
                    size=self.objects.cube_size,
                    offset_in_link=pos_rel,
                    orientation_xyzw=quat_rel,
                ):
                    self.gripper.detach_gazebo()
                    self._set_state(ManipState.ERROR, 'MoveIt PlanningScene attach failed.')
                    return False, None

                self._set_state(ManipState.LIFT, f'Lifting cube vertically to z={plan.lift_xyz[2]:.3f}m...')
                if not self.planner.move_cartesian_vertical(
                    target_z=plan.lift_xyz[2],
                    xy=[plan.grasp_xyz[0], plan.grasp_xyz[1]],
                    yaw_align=plan.yaw_align,
                    steps=8,
                    duration_sec=1.8,
                ):
                    self._set_state(ManipState.ERROR, 'Vertical lift failed.')
                    return False, None

                ok_lift, lift_msg = self.detector.verify_lift_stability(
                    expected_min_z=max(0.050, plan.lift_xyz[2] - 0.045)
                )
                if not ok_lift:
                    self._set_state(ManipState.RETRY_RECOVERY, f'Lift check failed ({lift_msg}); releasing & retrying...')
                    self.gripper.detach_gazebo()
                    self.detach_object(self.objects.object_id)
                    self.open_gripper()
                    attempt += 1
                    continue

                self._status(lift_msg)
                return True, plan

            # Contact verification failed -> DO NOT attach -> recover & retry
            attempt += 1
            if attempt <= self.max_grasp_retries:
                self._set_state(ManipState.RETRY_RECOVERY, f'{chk.reason}; opening gripper & retrying ({attempt}/{self.max_grasp_retries})')
                self.open_gripper()
                self.planner.move_cartesian_vertical(
                    target_z=plan.pre_grasp_xyz[2],
                    xy=[plan.grasp_xyz[0], plan.grasp_xyz[1]],
                    yaw_align=plan.yaw_align,
                    steps=5,
                    duration_sec=1.0,
                )
            else:
                self._set_state(ManipState.ERROR, f'Grasp aborted after retries: {chk.reason}')
                self.open_gripper()
                self.planner.move_cartesian_vertical(
                    target_z=plan.pre_grasp_xyz[2],
                    xy=[plan.grasp_xyz[0], plan.grasp_xyz[1]],
                    yaw_align=plan.yaw_align,
                    steps=5,
                    duration_sec=1.0,
                )
                self.scene.allow_collision(self.objects.object_id, GRIPPER_TOUCH_LINKS, allow=False)
                return False, None

        self._set_state(ManipState.ERROR, 'Pick stopped or retries exhausted.')
        return False, None

    def execute_circular_stage(self) -> bool:
        """State 11: Transport grasped object through validated 360° or largest safe circular arc."""
        self._set_state(
            ManipState.CIRCULAR_TRANSPORT,
            f'Planning circular path center={self.circular_center[:2]} r={self.circular_radius:.2f}m z={self.circular_height:.2f}m cw={self.circular_clockwise}',
        )
        ok, plan_res = self.circular.execute_circular_transport(
            center_xy=self.circular_center[:2],
            radius=self.circular_radius,
            height=self.circular_height,
            clockwise=self.circular_clockwise,
            num_waypoints=self.circular_waypoints,
            speed_scale=self.circular_speed,
            verify_attached=True,
            status_cb=self._status,
        )
        if not ok:
            self._set_state(
                ManipState.ERROR,
                f'Circular transport failed ({plan_res.achieved_degrees:.1f}°): {plan_res.limitation_reason}',
            )
            return False
        self._status(
            f'Circular transport completed ({plan_res.achieved_degrees:.1f}° of {plan_res.requested_degrees:.0f}°).'
        )
        return True

    def execute_place(self, place_xyz: Sequence[float]) -> bool:
        """States 12-17: Place Approach -> Lower -> Release -> Detach -> Verify Release -> Home."""
        px, py, pz = [float(v) for v in place_xyz]
        yaw_place = math.atan2(py, px)

        self._set_state(ManipState.PLACE_APPROACH, f'Moving to pre-place above ({px:.3f}, {py:.3f}, {self.lift_z:.3f})')
        if not self.move_to_pose([px, py, self.lift_z], yaw_align=yaw_place):
            self._set_state(ManipState.ERROR, 'Failed moving to place approach pose.')
            return False

        self._set_state(ManipState.LOWER_OBJECT, f'Lowering object gently to place z={self.place_z:.3f}m')
        if not self.planner.move_cartesian_vertical(
            target_z=self.place_z, xy=[px, py], yaw_align=yaw_place, steps=8, duration_sec=1.6
        ):
            self._set_state(ManipState.ERROR, 'Cartesian lowering failed.')
            return False

        self._set_state(ManipState.RELEASE, 'Opening gripper to release cube physically...')
        if not self.open_gripper():
            self._set_state(ManipState.ERROR, 'Failed to open gripper during release.')
            return False

        self._set_state(ManipState.DETACH_OBJECT, 'Detaching Gazebo DetachableJoint & PlanningScene after release...')
        self.gripper.detach_gazebo()
        self.detach_object(self.objects.object_id)
        settled_xyz = self.tracker.get_latest_xyz() or (px, py, pz)
        self.scene.add_collision_object(
            obj_id=self.objects.object_id, size=self.objects.cube_size, position=settled_xyz
        )
        self.scene.allow_collision(self.objects.object_id, GRIPPER_TOUCH_LINKS, allow=False)

        if not self.planner.move_cartesian_vertical(
            target_z=self.lift_z, xy=[px, py], yaw_align=yaw_place, steps=6, duration_sec=1.2
        ):
            self._set_state(ManipState.ERROR, 'Failed retracting wrist upward after release.')
            return False

        self._set_state(ManipState.VERIFY_RELEASE, 'Verifying cube remained on ground & separated from wrist...')
        ok_rel, rel_msg = self.detector.verify_release()
        if not ok_rel:
            self._set_state(ManipState.ERROR, rel_msg)
            return False
        self._status(rel_msg)

        self._set_state(ManipState.RETURN_HOME, 'Returning arm to Home position...')
        if not self.move_home():
            self._set_state(ManipState.ERROR, 'Failed returning arm to Home.')
            return False

        return True

    def execute_pick_and_place(
        self, swap_after: bool = False, run_circular: Optional[bool] = None
    ) -> bool:
        """Run full 18-state manipulation sequence."""
        self.ctrl.clear_stop()
        use_circ = self.enable_circular_transport if run_circular is None else bool(run_circular)

        ok_pick, plan = self.execute_pick()
        if not ok_pick or plan is None:
            return False

        if use_circ:
            if not self.execute_circular_stage():
                return False

        place_xyz = list(self.objects.place_position)
        if not self.execute_place(place_xyz):
            return False

        if swap_after:
            self.objects.set_pick_position(place_xyz)
            self.objects.set_place_position(list(plan.object_xyz))

        self._set_state(ManipState.COMPLETE, 'Manipulation cycle COMPLETE!')
        return True


class PickAndPlaceNode(Node):
    """ROS 2 node hosting 18-state PickAndPlacePipeline, services, and state publishers."""

    def __init__(self) -> None:
        super().__init__('pick_and_place_node')
        self.cb_group = ReentrantCallbackGroup()

        self.declare_parameter('home_joints', [0.0, 0.0, 0.0, 0.0, 0.0])
        self.declare_parameter('pick_position', [0.22, 0.00, 0.02])
        self.declare_parameter('place_position', [0.00, 0.22, 0.02])
        self.declare_parameter('cube_id', 'test_cube')
        self.declare_parameter('cube_size', [0.04, 0.04, 0.04])
        self.declare_parameter('pre_grasp_z', 0.090)
        self.declare_parameter('grasp_z', 0.024)
        self.declare_parameter('lift_z', 0.105)
        self.declare_parameter('place_z', 0.028)
        self.declare_parameter('gripper_open_pos', 0.65)
        self.declare_parameter('gripper_close_pos', 0.14)
        self.declare_parameter('use_obstacle', False)
        self.declare_parameter('obstacle_id', 'barrier_wall')
        self.declare_parameter('obstacle_position', [0.13, 0.13, 0.075])
        self.declare_parameter('obstacle_size', [0.04, 0.04, 0.15])
        self.declare_parameter('velocity_scaling', 0.5)
        self.declare_parameter('acceleration_scaling', 0.5)
        self.declare_parameter('planning_time', 5.0)
        self.declare_parameter('planning_attempts', 5)
        self.declare_parameter('max_grasp_retries', 2)
        self.declare_parameter('enable_circular_transport', True)
        self.declare_parameter('circular_center', [0.0, 0.0])
        self.declare_parameter('circular_radius', 0.19)
        self.declare_parameter('circular_height', 0.085)
        self.declare_parameter('circular_clockwise', False)
        self.declare_parameter('circular_waypoints', 36)
        self.declare_parameter('circular_speed', 0.5)

        self._status_pub = self.create_publisher(String, '/pick_and_place/status', 10)
        self._state_pub = self.create_publisher(String, '/pick_and_place/state', 10)
        self._busy_lock = threading.Lock()
        self._running = False

        self.ctrl = RobotController(self, bg_spin=True)
        self.scene = PlanningSceneManager(self.ctrl)
        self.tracker_client = ObjectPoseClient(self, stale_timeout_sec=1.5)
        self.detector = GraspDetector(
            self.ctrl,
            self.tracker_client,
            target_model=str(self.get_parameter('cube_id').value),
        )
        self.planner = MotionPlanner(
            self.ctrl,
            home_joints=self.get_parameter('home_joints').value,
            velocity_scaling=self.get_parameter('velocity_scaling').value,
            acceleration_scaling=self.get_parameter('acceleration_scaling').value,
            planning_time=self.get_parameter('planning_time').value,
            planning_attempts=self.get_parameter('planning_attempts').value,
        )
        self.grasp_planner = GraspPlanner(
            self.ctrl,
            self.tracker_client,
            lift_z=self.get_parameter('lift_z').value,
        )
        self.circular_planner = CircularTrajectoryPlanner(self.ctrl, self.detector)
        self.gripper = GripperController(
            self.ctrl,
            open_pos=self.get_parameter('gripper_open_pos').value,
            close_pos=self.get_parameter('gripper_close_pos').value,
        )
        self.objects = ObjectManager(
            object_id=self.get_parameter('cube_id').value,
            pick_position=self.get_parameter('pick_position').value,
            place_position=self.get_parameter('place_position').value,
            cube_size=self.get_parameter('cube_size').value,
        )
        self.pipeline = PickAndPlacePipeline(
            controller=self.ctrl,
            planner=self.planner,
            gripper=self.gripper,
            scene=self.scene,
            objects=self.objects,
            tracker=self.tracker_client,
            grasp_detector=self.detector,
            grasp_planner=self.grasp_planner,
            circular_planner=self.circular_planner,
            pre_grasp_z=self.get_parameter('pre_grasp_z').value,
            grasp_z=self.get_parameter('grasp_z').value,
            lift_z=self.get_parameter('lift_z').value,
            place_z=self.get_parameter('place_z').value,
            use_obstacle=self.get_parameter('use_obstacle').value,
            obstacle_id=self.get_parameter('obstacle_id').value,
            obstacle_position=self.get_parameter('obstacle_position').value,
            obstacle_size=self.get_parameter('obstacle_size').value,
            max_grasp_retries=self.get_parameter('max_grasp_retries').value,
            enable_circular_transport=self.get_parameter('enable_circular_transport').value,
            circular_center=self.get_parameter('circular_center').value,
            circular_radius=self.get_parameter('circular_radius').value,
            circular_height=self.get_parameter('circular_height').value,
            circular_clockwise=self.get_parameter('circular_clockwise').value,
            circular_waypoints=self.get_parameter('circular_waypoints').value,
            circular_speed=self.get_parameter('circular_speed').value,
            status_cb=self._publish_status,
            state_cb=self._publish_state,
        )

        self.create_service(Trigger, '/pick_and_place/run', self._srv_run, callback_group=self.cb_group)
        self.create_service(Trigger, '/pick_and_place/grasp_only', self._srv_grasp, callback_group=self.cb_group)
        self.create_service(Trigger, '/pick_and_place/circular_transport', self._srv_circular, callback_group=self.cb_group)
        self.create_service(Trigger, '/pick_and_place/home', self._srv_home, callback_group=self.cb_group)
        self.create_service(Trigger, '/pick_and_place/open_gripper', self._srv_open, callback_group=self.cb_group)
        self.create_service(Trigger, '/pick_and_place/close_gripper', self._srv_close, callback_group=self.cb_group)
        self.create_service(Trigger, '/pick_and_place/add_obstacle', self._srv_add_obs, callback_group=self.cb_group)
        self.create_service(Trigger, '/pick_and_place/remove_obstacle', self._srv_rem_obs, callback_group=self.cb_group)
        self.create_service(Trigger, '/pick_and_place/stop', self._srv_stop, callback_group=self.cb_group)

        self.create_timer(0.5, lambda: self._publish_state(self.pipeline.state.value), callback_group=self.cb_group)
        self._last_param_place = list(self.get_parameter('place_position').value)

    def _publish_status(self, text: str) -> None:
        self._status_pub.publish(String(data=text))

    def _publish_state(self, state_name: str) -> None:
        self._state_pub.publish(String(data=state_name))

    def _sync_params_from_ros(self) -> None:
        self.objects.set_pick_position(self.get_parameter('pick_position').value)
        cur_param_place = [float(v) for v in self.get_parameter('place_position').value]
        if cur_param_place != self._last_param_place:
            self.objects.set_place_position(cur_param_place)
            self._last_param_place = list(cur_param_place)
        self.pipeline.use_obstacle = bool(self.get_parameter('use_obstacle').value)
        self.pipeline.obstacle_position = [float(v) for v in self.get_parameter('obstacle_position').value]
        self.pipeline.obstacle_size = [float(v) for v in self.get_parameter('obstacle_size').value]
        self.pipeline.enable_circular_transport = bool(self.get_parameter('enable_circular_transport').value)
        self.pipeline.circular_center = [float(v) for v in self.get_parameter('circular_center').value]
        self.pipeline.circular_radius = float(self.get_parameter('circular_radius').value)
        self.pipeline.circular_height = float(self.get_parameter('circular_height').value)
        self.pipeline.circular_clockwise = bool(self.get_parameter('circular_clockwise').value)
        self.pipeline.circular_waypoints = int(self.get_parameter('circular_waypoints').value)
        self.pipeline.circular_speed = float(self.get_parameter('circular_speed').value)

    def _run_guarded(self, fn, label: str) -> Trigger.Response:
        resp = Trigger.Response()
        with self._busy_lock:
            if self._running:
                resp.success = False
                resp.message = 'Another motion command is currently executing.'
                return resp
            self._running = True
        try:
            self.ctrl.clear_stop()
            self._sync_params_from_ros()
            ok = fn()
            resp.success = bool(ok)
            resp.message = f'{label} succeeded ({self.pipeline.state.value})' if ok else f'{label} failed ({self.pipeline.state.value})'
        except Exception as exc:
            self.pipeline._set_state(ManipState.ERROR, f'{label} exception: {exc}')
            resp.success = False
            resp.message = f'{label} exception: {exc}'
        finally:
            with self._busy_lock:
                self._running = False
        return resp

    def _srv_run(self, _req, _resp):
        return self._run_guarded(
            lambda: self.pipeline.execute_pick_and_place(swap_after=True),
            'Pick-and-place',
        )

    def _srv_grasp(self, _req, _resp):
        return self._run_guarded(lambda: self.pipeline.execute_pick()[0], 'Grasp')

    def _srv_circular(self, _req, _resp):
        return self._run_guarded(
            lambda: self.pipeline.execute_pick_and_place(swap_after=True, run_circular=True),
            '360 circular transport',
        )

    def _srv_home(self, _req, _resp):
        return self._run_guarded(self.pipeline.move_home, 'Move home')

    def _srv_open(self, _req, _resp):
        return self._run_guarded(self.pipeline.open_gripper, 'Open gripper')

    def _srv_close(self, _req, _resp):
        return self._run_guarded(self.pipeline.close_gripper, 'Close gripper')

    def _srv_add_obs(self, _req, _resp):
        from rclpy.parameter import Parameter
        self.set_parameters([Parameter('use_obstacle', Parameter.Type.BOOL, True)])
        self._sync_params_from_ros()
        ok = self.scene.setup_ground_plane() and self.scene.add_collision_object(
            self.pipeline.obstacle_id,
            self.pipeline.obstacle_size,
            self.pipeline.obstacle_position,
        )
        return Trigger.Response(success=ok, message='Obstacle added' if ok else 'Failed adding obstacle')

    def _srv_rem_obs(self, _req, _resp):
        from rclpy.parameter import Parameter
        self.set_parameters([Parameter('use_obstacle', Parameter.Type.BOOL, False)])
        self._sync_params_from_ros()
        ok = self.scene.remove_collision_object(self.pipeline.obstacle_id)
        return Trigger.Response(success=ok, message='Obstacle removed' if ok else 'Failed removing obstacle')

    def _srv_stop(self, _req, _resp):
        self.ctrl.request_stop()
        self.pipeline._set_state(ManipState.IDLE, 'Stop requested by operator.')
        return Trigger.Response(success=True, message='Stop signal sent')


def main(args=None) -> None:
    parser = argparse.ArgumentParser(description='5-DOF Manipulator 18-State Manipulation Node')
    parser.add_argument('--run-once', action='store_true', help='Execute one full cycle and exit')
    parser.add_argument('--cycles', type=int, default=0, help='Execute N alternating cycles and exit')
    parser.add_argument('--no-circular', action='store_true', help='Skip circular transport phase')
    parsed, ros_args = parser.parse_known_args()

    rclpy.init(args=ros_args)
    node = PickAndPlaceNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    exit_code = 0
    try:
        if not node.ctrl.wait_for_servers(timeout_sec=15.0):
            raise RuntimeError('MoveIt servers did not become ready in time.')

        cycles = 1 if parsed.run_once else parsed.cycles
        if cycles > 0:
            for c in range(cycles):
                node.get_logger().info(f'=== Starting Manipulation Cycle {c + 1}/{cycles} ===')
                ok = node.pipeline.execute_pick_and_place(
                    swap_after=(cycles > 1),
                    run_circular=(False if parsed.no_circular else None),
                )
                if not ok:
                    node.get_logger().error(f'Cycle {c + 1} failed in state {node.pipeline.state.value}!')
                    exit_code = 1
                    break
                node.get_logger().info(f'=== Completed Manipulation Cycle {c + 1}/{cycles} ===')
        else:
            node.get_logger().info('PickAndPlaceNode (18-state) ready; awaiting service commands.')
            while rclpy.ok():
                time.sleep(0.2)
    except KeyboardInterrupt:
        node.ctrl.request_stop()
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        raise SystemExit(exit_code)


if __name__ == '__main__':
    main()
