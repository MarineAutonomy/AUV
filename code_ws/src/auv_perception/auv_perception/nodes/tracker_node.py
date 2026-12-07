"""ROS 2 node: Multi-Sensor 3D World Object Tracker and world-frame ray publisher.

Task-agnostic, like `auv_navigation` publishing odometry. It owns the sensor extrinsics and
camera calibration once, so mission packages never need them.

Subscribes:
  - navigation/odometry              (nav_msgs/msg/Odometry)
  - /perception/sonar_clusters       (std_msgs/msg/Float64MultiArray)
  - /perception/frontscan_features   (std_msgs/msg/Float64MultiArray)
  - /perception/camera_detections_2d (std_msgs/msg/Float64MultiArray)

Publishes:
  - /perception/tracked_objects      all fused 3D NED tracks
  - /perception/camera_rays          2D detections as roll/pitch-compensated NED rays
  - /perception/range_rays           Frontscan forward range as a NED beam
"""

from __future__ import annotations

from typing import Dict

try:
    import rclpy
    from nav_msgs.msg import Odometry
    from rcl_interfaces.msg import ParameterDescriptor
    from rclpy.node import Node
    from std_msgs.msg import Float64MultiArray
except ImportError:
    rclpy = None  # type: ignore[assignment]
    Odometry = ParameterDescriptor = Float64MultiArray = None  # type: ignore[assignment,misc]
    Node = object  # type: ignore[assignment,misc]

from ..frontscan import make_range_ray
from ..pose_sync import PoseHistoryBuffer, SensorExtrinsics, TimedPose, euler_from_quat
from ..vision import CameraConfig, CameraIntrinsics, CameraProjector
from ..wire import (
    decode_detections_2d,
    decode_frontscan_features,
    decode_sonar_clusters,
    encode_camera_rays,
    encode_range_ray,
    encode_tracked_objects,
)
from ..world_tracker import WorldObjectTracker, WorldTrackerConfig


class WorldTrackerNode(Node):
    def __init__(self) -> None:
        super().__init__("world_tracker_node")
        loose = ParameterDescriptor(dynamic_typing=True)

        self.declare_parameter("odom_topic", "navigation/odometry")
        self.declare_parameter("sonar_clusters_topic", "/perception/sonar_clusters")
        self.declare_parameter("frontscan_features_topic", "/perception/frontscan_features")
        self.declare_parameter("camera_detections_topic", "/perception/camera_detections_2d")
        self.declare_parameter("tracked_objects_topic", "/perception/tracked_objects")
        self.declare_parameter("camera_rays_topic", "/perception/camera_rays")
        self.declare_parameter("range_rays_topic", "/perception/range_rays")

        self.declare_parameter("nominal_depth_m", 1.00, loose)

        # Optional known physical width/diameter per class_id (parallel lists):
        self.declare_parameter("known_class_ids", [2], loose)
        self.declare_parameter("known_class_widths_m", [0.25], loose)

        # Extrinsics (body frame: +X fwd, +Y stbd, +Z down) and camera calibration:
        self.declare_parameter("frontscan_dx", 0.35, loose)
        self.declare_parameter("frontscan_dy", 0.0, loose)
        self.declare_parameter("frontscan_dz", 0.0, loose)
        self.declare_parameter("frontscan_yaw_deg", 0.0, loose)

        self.declare_parameter("camera_dx", 0.35, loose)
        self.declare_parameter("camera_dy", 0.0, loose)
        self.declare_parameter("camera_dz", 0.05, loose)
        self.declare_parameter("camera_pitch_deg", 0.0, loose)
        self.declare_parameter("camera_yaw_deg", 0.0, loose)
        self.declare_parameter("camera_calib_width", 640, loose)
        self.declare_parameter("camera_calib_height", 480, loose)
        self.declare_parameter("camera_fx", 560.0, loose)
        self.declare_parameter("camera_fy", 560.0, loose)
        self.declare_parameter("camera_cx", 320.0, loose)
        self.declare_parameter("camera_cy", 240.0, loose)

        p = lambda name: self.get_parameter(name).value
        c_ids = list(p("known_class_ids"))
        c_ws = list(p("known_class_widths_m"))
        widths_map: Dict[int, float] = {
            int(c_ids[i]): float(c_ws[i]) for i in range(min(len(c_ids), len(c_ws)))
        }

        self._pose_buf = PoseHistoryBuffer(max_samples=2000, max_slop_s=0.35)
        self._fs_extr = SensorExtrinsics(
            dx=float(p("frontscan_dx")),
            dy=float(p("frontscan_dy")),
            dz=float(p("frontscan_dz")),
            yaw_deg=float(p("frontscan_yaw_deg")),
        )
        self._cam_proj = CameraProjector(
            CameraConfig(
                extrinsics=SensorExtrinsics(
                    dx=float(p("camera_dx")),
                    dy=float(p("camera_dy")),
                    dz=float(p("camera_dz")),
                    pitch_deg=float(p("camera_pitch_deg")),
                    yaw_deg=float(p("camera_yaw_deg")),
                ),
                intrinsics=CameraIntrinsics(
                    calib_width=int(p("camera_calib_width")),
                    calib_height=int(p("camera_calib_height")),
                    fx=float(p("camera_fx")),
                    fy=float(p("camera_fy")),
                    cx=float(p("camera_cx")),
                    cy=float(p("camera_cy")),
                ),
            )
        )
        self._tracker = WorldObjectTracker(
            WorldTrackerConfig(
                nominal_depth_m=float(p("nominal_depth_m")),
                known_class_widths_m=widths_map,
            )
        )

        self._tracks_pub = self.create_publisher(
            Float64MultiArray, str(p("tracked_objects_topic")), 10
        )
        self._rays_pub = self.create_publisher(
            Float64MultiArray, str(p("camera_rays_topic")), 10
        )
        self._range_pub = self.create_publisher(
            Float64MultiArray, str(p("range_rays_topic")), 10
        )

        self.create_subscription(Odometry, str(p("odom_topic")), self._on_odom, 20)
        self.create_subscription(
            Float64MultiArray, str(p("sonar_clusters_topic")), self._on_sonar, 10
        )
        self.create_subscription(
            Float64MultiArray, str(p("frontscan_features_topic")), self._on_frontscan, 10
        )
        self.create_subscription(
            Float64MultiArray, str(p("camera_detections_topic")), self._on_camera, 10
        )
        self.create_timer(0.10, self._on_timer)  # 10 Hz track broadcast

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_odom(self, msg: Odometry) -> None:
        sec = float(msg.header.stamp.sec) + 1e-9 * float(msg.header.stamp.nanosec)
        t = sec if sec > 0.0 else self._now_sec()
        q = msg.pose.pose.orientation
        r, pt, y = euler_from_quat(float(q.x), float(q.y), float(q.z), float(q.w))
        self._pose_buf.push(
            TimedPose(
                t=t,
                x=float(msg.pose.pose.position.x),
                y=float(msg.pose.pose.position.y),
                z=float(msg.pose.pose.position.z),
                roll=r,
                pitch=pt,
                yaw=y,
            )
        )

    def _on_sonar(self, msg: Float64MultiArray) -> None:
        stamp, clusters = decode_sonar_clusters(msg.data)
        if not clusters:
            return
        self._tracker.update_sonar_clusters(stamp if stamp > 0.0 else self._now_sec(), clusters)

    def _on_frontscan(self, msg: Float64MultiArray) -> None:
        feat = decode_frontscan_features(msg.data)
        if feat is None:
            return
        pose = self._pose_buf.at(feat.t) or self._pose_buf.latest
        if pose is None:
            return
        self._tracker.update_frontscan(feat, pose, self._fs_extr)
        out = Float64MultiArray()
        out.data = encode_range_ray(make_range_ray(feat, pose, self._fs_extr))
        self._range_pub.publish(out)

    def _on_camera(self, msg: Float64MultiArray) -> None:
        rays = []
        for det in decode_detections_2d(msg.data):
            ray = self._cam_proj.project(det, self._pose_buf)
            if ray is None:
                continue
            self._tracker.update_camera_ray(ray, self._cam_proj)
            rays.append(ray)
        if rays:
            out = Float64MultiArray()
            out.data = encode_camera_rays(rays[0].t, rays)
            self._rays_pub.publish(out)

    def _on_timer(self) -> None:
        latest = self._pose_buf.latest
        now_s = max(self._now_sec(), latest.t if latest is not None else 0.0)
        tracks = self._tracker.step_time(now_s)
        out = Float64MultiArray()
        out.data = encode_tracked_objects(now_s, tracks)
        self._tracks_pub.publish(out)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = WorldTrackerNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
