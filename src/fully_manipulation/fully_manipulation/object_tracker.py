"""Live object pose tracker node & client bridging Gazebo world poses (and future camera detections) to ROS 2."""

import math
import threading
import time
from typing import Optional, Tuple

import gz.transport13
from gz.msgs10.pose_v_pb2 import Pose_V

import rclpy
from geometry_msgs.msg import PoseStamped, TwistStamped
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger


class CameraPoseAdapter:
    """Modular placeholder for future RGB-D + OpenCV + TF2 object pose estimation.

    Future integration path:
      1. Subscribe to /camera/image_raw, /camera/aligned_depth_to_color/image_raw, /camera/camera_info.
      2. Segment target object in OpenCV, compute 3D centroid in optical frame.
      3. Transform centroid to 'world' frame via tf2_ros.Buffer.
      4. Publish geometry_msgs/PoseStamped on /camera/detected_pose (which ObjectTrackerNode consumes when source=='camera').
    """

    def __init__(self, camera_frame: str = 'camera_color_optical_frame') -> None:
        self.camera_frame = camera_frame


class ObjectTrackerNode(Node):
    """Subscribes to Gazebo /world/<world>/pose/info via gz.transport13 and publishes /object_tracker/object_pose."""

    def __init__(self) -> None:
        super().__init__('object_tracker')
        self.cb_group = ReentrantCallbackGroup()

        self.declare_parameter('target_model', 'test_cube')
        self.declare_parameter('gz_pose_topic', '/world/empty/pose/info')
        self.declare_parameter('stale_timeout_sec', 1.5)
        self.declare_parameter('publish_rate_hz', 20.0)
        self.declare_parameter('tracking_enabled', True)
        self.declare_parameter('pose_source', 'gazebo')  # 'gazebo' or 'camera'

        self.target_model = str(self.get_parameter('target_model').value)
        self.gz_pose_topic = str(self.get_parameter('gz_pose_topic').value)
        self.stale_timeout_sec = float(self.get_parameter('stale_timeout_sec').value)
        self.tracking_enabled = bool(self.get_parameter('tracking_enabled').value)
        self.pose_source = str(self.get_parameter('pose_source').value)

        self._lock = threading.Lock()
        self._latest_pose: Optional[PoseStamped] = None
        self._prev_xyz: Optional[Tuple[float, float, float]] = None
        self._prev_wall_t: float = 0.0
        self._last_rx_wall: float = 0.0
        self._vel_xyz: Tuple[float, float, float] = (0.0, 0.0, 0.0)
        self._last_status: str = 'INIT'

        self._pose_pub = self.create_publisher(PoseStamped, '/object_tracker/object_pose', 10)
        self._vel_pub = self.create_publisher(TwistStamped, '/object_tracker/object_velocity', 10)
        self._status_pub = self.create_publisher(String, '/object_tracker/status', 10)

        # Optional future camera pose input topic
        self.create_subscription(
            PoseStamped,
            '/camera/detected_pose',
            self._on_camera_pose,
            10,
            callback_group=self.cb_group,
        )

        self.create_service(Trigger, '/object_tracker/start', self._srv_start, callback_group=self.cb_group)
        self.create_service(Trigger, '/object_tracker/stop', self._srv_stop, callback_group=self.cb_group)
        self.create_service(Trigger, '/object_tracker/refresh', self._srv_refresh, callback_group=self.cb_group)

        self._gz_node = gz.transport13.Node()
        ok = self._gz_node.subscribe(Pose_V, self.gz_pose_topic, self._on_gz_pose_v)
        if ok:
            self.get_logger().info(
                f'ObjectTracker subscribed to Gazebo "{self.gz_pose_topic}" for model "{self.target_model}".'
            )
        else:
            self.get_logger().error(f'Failed to subscribe to Gazebo topic "{self.gz_pose_topic}".')

        rate_hz = max(1.0, float(self.get_parameter('publish_rate_hz').value))
        self.create_timer(1.0 / rate_hz, self._on_timer, callback_group=self.cb_group)

    def _update_pose(self, xyz: Tuple[float, float, float], xyzw: Tuple[float, float, float, float]) -> None:
        now_wall = time.monotonic()
        ps = PoseStamped()
        ps.header.frame_id = 'world'
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.pose.position.x = float(xyz[0])
        ps.pose.position.y = float(xyz[1])
        ps.pose.position.z = float(xyz[2])
        ps.pose.orientation.x = float(xyzw[0])
        ps.pose.orientation.y = float(xyzw[1])
        ps.pose.orientation.z = float(xyzw[2])
        ps.pose.orientation.w = float(xyzw[3])

        with self._lock:
            if self._prev_xyz is not None and (now_wall - self._prev_wall_t) >= 0.04:
                dt = now_wall - self._prev_wall_t
                vx_raw = (xyz[0] - self._prev_xyz[0]) / dt
                vy_raw = (xyz[1] - self._prev_xyz[1]) / dt
                vz_raw = (xyz[2] - self._prev_xyz[2]) / dt
                alpha = 0.4
                self._vel_xyz = (
                    alpha * vx_raw + (1.0 - alpha) * self._vel_xyz[0],
                    alpha * vy_raw + (1.0 - alpha) * self._vel_xyz[1],
                    alpha * vz_raw + (1.0 - alpha) * self._vel_xyz[2],
                )
                self._prev_xyz = xyz
                self._prev_wall_t = now_wall
            elif self._prev_xyz is None:
                self._prev_xyz = xyz
                self._prev_wall_t = now_wall

            self._latest_pose = ps
            self._last_rx_wall = now_wall

    def _on_gz_pose_v(self, msg: Pose_V) -> None:
        if self.pose_source != 'gazebo':
            return
        for p in msg.pose:
            if p.name == self.target_model:
                self._update_pose(
                    (p.position.x, p.position.y, p.position.z),
                    (p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w),
                )
                break

    def _on_camera_pose(self, msg: PoseStamped) -> None:
        if self.pose_source != 'camera':
            return
        self._update_pose(
            (msg.pose.position.x, msg.pose.position.y, msg.pose.position.z),
            (
                msg.pose.orientation.x,
                msg.pose.orientation.y,
                msg.pose.orientation.z,
                msg.pose.orientation.w,
            ),
        )

    def _on_timer(self) -> None:
        now_wall = time.monotonic()
        status_msg = String()
        if not self.tracking_enabled:
            status_msg.data = 'STOPPED'
            self._status_pub.publish(status_msg)
            return

        with self._lock:
            ps = self._latest_pose
            last_rx = self._last_rx_wall
            vel = self._vel_xyz

        if ps is None:
            status_msg.data = f'MISSING:{self.target_model}'
            self._status_pub.publish(status_msg)
            return

        age = now_wall - last_rx
        if age > self.stale_timeout_sec:
            status_msg.data = f'STALE:{self.target_model}:age={age:.2f}s'
            self._status_pub.publish(status_msg)
            return

        # Re-stamp at publish time so downstream consumers have current ROS sim timestamp
        out = PoseStamped()
        out.header.frame_id = ps.header.frame_id
        out.header.stamp = self.get_clock().now().to_msg()
        out.pose = ps.pose
        self._pose_pub.publish(out)

        tw = TwistStamped()
        tw.header = out.header
        tw.twist.linear.x, tw.twist.linear.y, tw.twist.linear.z = vel
        self._vel_pub.publish(tw)

        status_msg.data = (
            f'TRACKING:{self.target_model}:'
            f'{out.pose.position.x:.4f},{out.pose.position.y:.4f},{out.pose.position.z:.4f}'
        )
        self._status_pub.publish(status_msg)

    def _srv_start(self, _req, _resp):
        self.tracking_enabled = True
        self.get_logger().info('Object tracking enabled.')
        return Trigger.Response(success=True, message='Object tracking started.')

    def _srv_stop(self, _req, _resp):
        self.tracking_enabled = False
        self.get_logger().info('Object tracking paused.')
        return Trigger.Response(success=True, message='Object tracking stopped.')

    def _srv_refresh(self, _req, _resp):
        with self._lock:
            ps = self._latest_pose
            age = time.monotonic() - self._last_rx_wall if ps is not None else 1e9
        if ps is None or age > self.stale_timeout_sec:
            return Trigger.Response(success=False, message=f'No fresh pose for "{self.target_model}".')
        p = ps.pose.position
        return Trigger.Response(
            success=True,
            message=f'{self.target_model} at ({p.x:.4f}, {p.y:.4f}, {p.z:.4f}) age={age:.2f}s',
        )


class ObjectPoseClient:
    """In-node subscriber helper consuming /object_tracker/object_pose and velocity."""

    def __init__(self, node: Node, stale_timeout_sec: float = 1.5) -> None:
        self._node = node
        self.stale_timeout_sec = float(stale_timeout_sec)
        self._lock = threading.Lock()
        self._pose: Optional[PoseStamped] = None
        self._vel: Tuple[float, float, float] = (0.0, 0.0, 0.0)
        self._status: str = 'UNKNOWN'
        self._rx_wall: float = 0.0

        cb_group = getattr(node, 'cb_group', None)
        node.create_subscription(
            PoseStamped, '/object_tracker/object_pose', self._on_pose, 10, callback_group=cb_group
        )
        node.create_subscription(
            TwistStamped, '/object_tracker/object_velocity', self._on_vel, 10, callback_group=cb_group
        )
        node.create_subscription(
            String, '/object_tracker/status', self._on_status, 10, callback_group=cb_group
        )

    def _on_pose(self, msg: PoseStamped) -> None:
        with self._lock:
            self._pose = msg
            self._rx_wall = time.monotonic()

    def _on_vel(self, msg: TwistStamped) -> None:
        with self._lock:
            self._vel = (msg.twist.linear.x, msg.twist.linear.y, msg.twist.linear.z)

    def _on_status(self, msg: String) -> None:
        with self._lock:
            self._status = msg.data

    def get_latest_pose(self, max_age_sec: Optional[float] = None) -> Optional[PoseStamped]:
        limit = self.stale_timeout_sec if max_age_sec is None else float(max_age_sec)
        with self._lock:
            if self._pose is None:
                return None
            if (time.monotonic() - self._rx_wall) > limit:
                return None
            return self._pose

    def get_latest_xyz(self, max_age_sec: Optional[float] = None) -> Optional[Tuple[float, float, float]]:
        ps = self.get_latest_pose(max_age_sec=max_age_sec)
        if ps is None:
            return None
        p = ps.pose.position
        return (float(p.x), float(p.y), float(p.z))

    def get_velocity(self) -> Tuple[float, float, float]:
        with self._lock:
            return self._vel

    def get_status(self) -> str:
        with self._lock:
            if self._pose is not None and (time.monotonic() - self._rx_wall) > self.stale_timeout_sec:
                return 'STALE'
            return self._status

    def is_moving(self, speed_threshold: float = 0.008) -> bool:
        vx, vy, vz = self.get_velocity()
        return math.sqrt(vx * vx + vy * vy + vz * vz) > speed_threshold

    def predict_xyz(self, lookahead_sec: float = 0.5) -> Optional[Tuple[float, float, float]]:
        xyz = self.get_latest_xyz()
        if xyz is None:
            return None
        vx, vy, vz = self.get_velocity()
        dt = max(0.0, min(1.5, float(lookahead_sec)))
        return (xyz[0] + vx * dt, xyz[1] + vy * dt, max(0.02, xyz[2] + vz * dt))

    def wait_for_fresh_pose(self, timeout_sec: float = 4.0) -> Optional[PoseStamped]:
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            ps = self.get_latest_pose(max_age_sec=self.stale_timeout_sec)
            if ps is not None:
                return ps
            time.sleep(0.05)
        return None


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ObjectTrackerNode()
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
