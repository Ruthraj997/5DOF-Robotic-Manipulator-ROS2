"""MoveIt 2 PlanningScene management: ground plane, obstacles, object attachment, and ACM updates."""

from typing import List, Sequence

from geometry_msgs.msg import Pose
from moveit_msgs.msg import (
    AllowedCollisionEntry,
    AllowedCollisionMatrix,
    AttachedCollisionObject,
    CollisionObject,
    PlanningScene,
)
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
from shape_msgs.msg import SolidPrimitive

from fully_manipulation.robot_controller import RobotController

GRIPPER_TOUCH_LINKS = [
    'wrist_link',
    'finger_1',
    'finger_2',
    'gripper_gear_1',
    'gripper_gear_2',
    'connector_1',
    'connector_2',
]


class PlanningSceneManager:
    """Manages collision objects, ground plane, and selective ACM entries in MoveIt."""

    def __init__(self, controller: RobotController) -> None:
        self._ctrl = controller
        self._node = controller.node
        self._apply_cli = self._node.create_client(
            ApplyPlanningScene, '/apply_planning_scene', callback_group=controller.cb_group
        )
        self._get_cli = self._node.create_client(
            GetPlanningScene, '/get_planning_scene', callback_group=controller.cb_group
        )

    def _apply_scene(self, scene: PlanningScene) -> bool:
        if not self._apply_cli.wait_for_service(timeout_sec=3.0):
            self._node.get_logger().error('/apply_planning_scene service unavailable.')
            return False
        req = ApplyPlanningScene.Request()
        req.scene = scene
        fut = self._apply_cli.call_async(req)
        if not self._ctrl.wait_future(fut, timeout_sec=5.0):
            return False
        res = fut.result()
        return bool(res is not None and res.success)

    def setup_ground_plane(self) -> bool:
        """Add ground collision box (top surface at z=0.0) to prevent floor collisions."""
        return self.add_collision_object(
            obj_id='ground_plane',
            size=[1.5, 1.5, 0.05],
            position=[0.0, 0.0, -0.025],
            frame_id='world',
        )

    def add_collision_object(
        self,
        obj_id: str,
        size: Sequence[float],
        position: Sequence[float],
        orientation_xyzw: Sequence[float] = (0.0, 0.0, 0.0, 1.0),
        frame_id: str = 'world',
    ) -> bool:
        """Add or update a box collision object in MoveIt PlanningScene."""
        co = CollisionObject()
        co.header.frame_id = frame_id
        co.id = obj_id
        co.operation = CollisionObject.ADD

        prim = SolidPrimitive()
        prim.type = SolidPrimitive.BOX
        prim.dimensions = [float(size[0]), float(size[1]), float(size[2])]

        pose = Pose()
        pose.position.x = float(position[0])
        pose.position.y = float(position[1])
        pose.position.z = float(position[2])
        pose.orientation.x = float(orientation_xyzw[0])
        pose.orientation.y = float(orientation_xyzw[1])
        pose.orientation.z = float(orientation_xyzw[2])
        pose.orientation.w = float(orientation_xyzw[3])

        co.primitives.append(prim)
        co.primitive_poses.append(pose)

        if not hasattr(self, '_object_sizes'):
            self._object_sizes = {}
        self._object_sizes[obj_id] = [float(size[0]), float(size[1]), float(size[2])]

        scene = PlanningScene()
        scene.is_diff = True
        scene.world.collision_objects.append(co)
        ok = self._apply_scene(scene)
        if ok:
            self._node.get_logger().info(
                f'Added collision object "{obj_id}" at {[round(v, 3) for v in position]}'
            )
        return ok

    def remove_collision_object(self, obj_id: str) -> bool:
        """Remove a collision object from the world planning scene."""
        co = CollisionObject()
        co.header.frame_id = 'world'
        co.id = obj_id
        co.operation = CollisionObject.REMOVE

        scene = PlanningScene()
        scene.is_diff = True
        scene.world.collision_objects.append(co)
        return self._apply_scene(scene)

    def allow_collision(
        self, obj_id: str, link_names: Sequence[str], allow: bool = True
    ) -> bool:
        """Selectively allow or disallow collisions between obj_id and specific robot links."""
        if not self._get_cli.wait_for_service(timeout_sec=3.0):
            return False
        get_req = GetPlanningScene.Request()
        get_req.components.components = get_req.components.ALLOWED_COLLISION_MATRIX
        fut = self._get_cli.call_async(get_req)
        if not self._ctrl.wait_future(fut, timeout_sec=5.0):
            return False
        res = fut.result()
        if res is None:
            return False

        acm: AllowedCollisionMatrix = res.scene.allowed_collision_matrix
        names: List[str] = list(acm.entry_names)
        matrix: List[List[bool]] = [list(r.enabled) for r in acm.entry_values]

        def ensure_entry(name: str) -> int:
            if name in names:
                return names.index(name)
            idx = len(names)
            names.append(name)
            for row in matrix:
                row.append(False)
            matrix.append([False] * len(names))
            return idx

        obj_idx = ensure_entry(obj_id)
        for ln in link_names:
            l_idx = ensure_entry(ln)
            matrix[obj_idx][l_idx] = allow
            matrix[l_idx][obj_idx] = allow

        new_acm = AllowedCollisionMatrix()
        new_acm.entry_names = names
        new_acm.entry_values = [AllowedCollisionEntry(enabled=row) for row in matrix]

        scene = PlanningScene()
        scene.is_diff = True
        scene.allowed_collision_matrix = new_acm
        return self._apply_scene(scene)

    def attach_object(
        self,
        obj_id: str,
        link_name: str = 'wrist_link',
        touch_links: Sequence[str] = GRIPPER_TOUCH_LINKS,
        size: Sequence[float] = None,
        offset_in_link: Sequence[float] = (0.00971, -0.01175, 0.11225),
        orientation_xyzw: Sequence[float] = (0.0, 0.0, 0.0, 1.0),
    ) -> bool:
        """Attach a collision object to wrist_link preserving relative grasp transform."""
        box_size = (
            list(size)
            if size is not None
            else getattr(self, '_object_sizes', {}).get(obj_id, [0.04, 0.04, 0.04])
        )
        aco = AttachedCollisionObject()
        aco.link_name = link_name
        aco.touch_links = list(touch_links)
        aco.object.header.frame_id = link_name
        aco.object.id = obj_id
        aco.object.operation = CollisionObject.ADD

        prim = SolidPrimitive()
        prim.type = SolidPrimitive.BOX
        prim.dimensions = [float(box_size[0]), float(box_size[1]), float(box_size[2])]
        pose = Pose()
        pose.position.x = float(offset_in_link[0])
        pose.position.y = float(offset_in_link[1])
        pose.position.z = float(offset_in_link[2])
        pose.orientation.x = float(orientation_xyzw[0])
        pose.orientation.y = float(orientation_xyzw[1])
        pose.orientation.z = float(orientation_xyzw[2])
        pose.orientation.w = float(orientation_xyzw[3])
        aco.object.primitives.append(prim)
        aco.object.primitive_poses.append(pose)

        scene = PlanningScene()
        scene.is_diff = True
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects.append(aco)

        ok = self._apply_scene(scene)
        if ok:
            if not hasattr(self, '_attached_ids'):
                self._attached_ids = set()
            self._attached_ids.add(obj_id)
            self._node.get_logger().info(f'Attached "{obj_id}" to "{link_name}" in PlanningScene.')
        return ok

    def detach_object(self, obj_id: str, link_name: str = 'wrist_link') -> bool:
        """Detach object from link_name back into the world planning scene."""
        if hasattr(self, '_attached_ids') and obj_id not in self._attached_ids:
            return True
        aco = AttachedCollisionObject()
        aco.link_name = link_name
        aco.object.id = obj_id
        aco.object.operation = CollisionObject.REMOVE

        scene = PlanningScene()
        scene.is_diff = True
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects.append(aco)
        ok = self._apply_scene(scene)
        if ok:
            if hasattr(self, '_attached_ids'):
                self._attached_ids.discard(obj_id)
            self._node.get_logger().info(f'Detached "{obj_id}" from "{link_name}" in PlanningScene.')
        return ok
