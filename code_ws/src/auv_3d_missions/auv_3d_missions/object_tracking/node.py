"""ROS 2 General 3D Object Tracking Mission node built on `auv_perception`.

Subscribes:
  - navigation/odometry            (nav_msgs/msg/Odometry)
  - /perception/tracked_objects    (std_msgs/msg/Float64MultiArray from `auv_perception`)
  - /perception/frontscan_features (std_msgs/msg/Float64MultiArray from `auv_perception`)

Publishes (to `auv_3d_pid_control`):
  - /guidance/pose_reference
  - /guidance/depth_reference
  - /guidance/xy_enable
  - /mission/status
"""

from __future__ import annotations

from typing import List, Optional

try:
    import rclpy
    from nav_msgs.msg import Odometry
    from rcl_interfaces.msg import ParameterDescriptor
    from rclpy.node import Node
    from std_msgs.msg import Bool, Float64MultiArray, String
except ImportError:
    rclpy = None  # type: ignore[assignment]
    Odometry = ParameterDescriptor = None  # type: ignore[assignment,misc]
    Node = object  # type: ignore[assignment,misc]
    Bool = Float64MultiArray = String = None  # type: ignore[assignment,misc]

from auv_perception.model_select import select_camera_model
from auv_perception.pose_sync import TimedPose, euler_from_quat
from auv_perception.wire import decode_frontscan_features, decode_tracked_objects
from auv_perception.world_tracker import TrackedObject

from .mission_core import ObjectTrackMissionCore, ObjectTrackMissionParams


class ObjectTrackMission3dNode(Node):
    def __init__(self) -> None:
        super().__init__("object_track_mission_3d")
        loose = ParameterDescriptor(dynamic_typing=True)

        self.declare_parameter("odom_topic", "navigation/odometry")
        self.declare_parameter("tracked_objects_topic", "/perception/tracked_objects")
        self.declare_parameter(
            "frontscan_features_topic", "/perception/frontscan_features"
        )
        self.declare_parameter("pose_reference_topic", "/guidance/pose_reference")
        self.declare_parameter("depth_reference_topic", "/guidance/depth_reference")
        self.declare_parameter("xy_enable_topic", "/guidance/xy_enable")
        self.declare_parameter("status_topic", "/mission/status")

        # Optional camera model (vehicle_data/models/registry.yaml). When set, perception must run it and the
        # target class is camera_class_name's id ('' = any class). Unset: target_class_id is used.
        self.declare_parameter("camera_model", "")
        self.declare_parameter("camera_class_name", "")
        self.declare_parameter("target_class_id", -1, loose)
        self.declare_parameter("search_depth_m", 1.00, loose)
        self.declare_parameter("search_heading_deg", 0.0, loose)
        self.declare_parameter("search_speed_mps", 0.10, loose)
        self.declare_parameter("max_search_distance_m", 8.0, loose)
        self.declare_parameter("search_sweep_deg", 25.0, loose)
        self.declare_parameter("search_timeout_s", 60.0, loose)
        self.declare_parameter("standoff_distance_m", 1.80, loose)
        self.declare_parameter("approach_speed_mps", 0.18, loose)
        self.declare_parameter("dive_speed_mps", 0.15, loose)
        self.declare_parameter("hold_duration_s", 0.0, loose)

        p = lambda name: self.get_parameter(name).value
        target_class_id = int(p("target_class_id"))
        model = str(p("camera_model")).strip()
        if model:
            target_class_id = select_camera_model(
                self, model, str(p("camera_class_name")).strip()
            ).class_id
        self._mission = ObjectTrackMissionCore(
            ObjectTrackMissionParams(
                target_class_id=target_class_id,
                search_depth_m=float(p("search_depth_m")),
                search_heading_deg=float(p("search_heading_deg")),
                search_speed_mps=float(p("search_speed_mps")),
                max_search_distance_m=float(p("max_search_distance_m")),
                search_sweep_deg=float(p("search_sweep_deg")),
                search_timeout_s=float(p("search_timeout_s")),
                standoff_distance_m=float(p("standoff_distance_m")),
                approach_speed_mps=float(p("approach_speed_mps")),
                dive_speed_mps=float(p("dive_speed_mps")),
                hold_duration_s=float(p("hold_duration_s")),
            )
        )

        self._latest_pose: Optional[TimedPose] = None
        self._latest_tracks: List[TrackedObject] = []
        self._emergency_blocked: bool = False
        self._last_timer_s: Optional[float] = None

        self._pose_pub = self.create_publisher(
            Float64MultiArray, str(p("pose_reference_topic")), 10
        )
        self._depth_pub = self.create_publisher(
            Float64MultiArray, str(p("depth_reference_topic")), 10
        )
        self._xy_pub = self.create_publisher(Bool, str(p("xy_enable_topic")), 10)
        self._status_pub = self.create_publisher(String, str(p("status_topic")), 10)

        self.create_subscription(Odometry, str(p("odom_topic")), self._on_odom, 20)
        self.create_subscription(
            Float64MultiArray, str(p("tracked_objects_topic")), self._on_tracks, 10
        )
        self.create_subscription(
            Float64MultiArray, str(p("frontscan_features_topic")), self._on_fs, 10
        )
        self.create_timer(0.05, self._on_timer)

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_odom(self, msg: Odometry) -> None:
        sec = float(msg.header.stamp.sec) + 1e-9 * float(msg.header.stamp.nanosec)
        t = sec if sec > 0.0 else self._now_sec()
        q = msg.pose.pose.orientation
        r, pt, y = euler_from_quat(float(q.x), float(q.y), float(q.z), float(q.w))
        self._latest_pose = TimedPose(
            t=t,
            x=float(msg.pose.pose.position.x),
            y=float(msg.pose.pose.position.y),
            z=float(msg.pose.pose.position.z),
            roll=r,
            pitch=pt,
            yaw=y,
        )

    def _on_tracks(self, msg: Float64MultiArray) -> None:
        _, tracks = decode_tracked_objects(msg.data)
        self._latest_tracks = tracks

    def _on_fs(self, msg: Float64MultiArray) -> None:
        feat = decode_frontscan_features(msg.data)
        if feat is not None:
            self._emergency_blocked = feat.emergency_blocked

    def _on_timer(self) -> None:
        if self._latest_pose is None:
            return
        now_s = self._now_sec()
        if (now_s - self._latest_pose.t) > 2.0:
            self.get_logger().warn(
                f"Odometry stale by {now_s - self._latest_pose.t:.2f}s; holding references.",
                throttle_duration_sec=5.0,
            )
            return
        dt = 0.05 if self._last_timer_s is None else (now_s - self._last_timer_s)
        self._last_timer_s = now_s
        if dt <= 0.0 or dt > 0.5:
            dt = 0.05

        p = self._latest_pose
        pose_now = TimedPose(max(p.t, now_s), p.x, p.y, p.z, p.roll, p.pitch, p.yaw)
        step = self._mission.step(
            pose_now, self._latest_tracks, dt, emergency_blocked=self._emergency_blocked
        )

        pose_msg = Float64MultiArray()
        pose_msg.data = list(step.pose_ref)
        self._pose_pub.publish(pose_msg)

        depth_msg = Float64MultiArray()
        depth_msg.data = list(step.depth_ref)
        self._depth_pub.publish(depth_msg)

        xy_msg = Bool()
        xy_msg.data = bool(step.xy_enable)
        self._xy_pub.publish(xy_msg)

        st_msg = String()
        st_msg.data = step.status
        self._status_pub.publish(st_msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ObjectTrackMission3dNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
