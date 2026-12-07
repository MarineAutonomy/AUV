"""ROS 2 node: Ping360 per-beam motion unwarping and NED cluster publisher.

Subscribes:
  - navigation/odometry  (nav_msgs/msg/Odometry)
  - /scan_echo           (ping360_sonar_msgs/msg/SonarEcho)
Publishes:
  - /perception/sonar_clusters  (std_msgs/msg/Float64MultiArray via `wire.encode_sonar_clusters`)
"""

from __future__ import annotations

try:
    import rclpy
    from nav_msgs.msg import Odometry
    from rcl_interfaces.msg import ParameterDescriptor
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import Float64MultiArray
except ImportError:
    rclpy = None  # type: ignore[assignment]
    Odometry = ParameterDescriptor = Float64MultiArray = None  # type: ignore[assignment,misc]
    qos_profile_sensor_data = None  # type: ignore[assignment]
    Node = object  # type: ignore[assignment,misc]

try:
    from ping360_sonar_msgs.msg import SonarEcho
except ImportError:
    SonarEcho = None  # type: ignore[assignment,misc]

from ..ping360 import Ping360Config, Ping360WorldCloud
from ..pose_sync import PoseHistoryBuffer, SensorExtrinsics, TimedPose, euler_from_quat
from ..wire import encode_sonar_clusters


def _stamp_sec(stamp_msg, fallback: float) -> float:
    s = float(getattr(stamp_msg, "sec", 0)) + 1e-9 * float(getattr(stamp_msg, "nanosec", 0))
    return s if s > 0.0 else fallback


class Ping360ProcessorNode(Node):
    def __init__(self) -> None:
        super().__init__("ping360_processor_node")
        loose = ParameterDescriptor(dynamic_typing=True)

        self.declare_parameter("odom_topic", "navigation/odometry")
        self.declare_parameter("echo_topic", "/scan_echo")
        self.declare_parameter("clusters_topic", "/perception/sonar_clusters")
        self.declare_parameter("publish_every_n_pings", 5, loose)

        self.declare_parameter("dx", 0.25, loose)
        self.declare_parameter("dy", 0.0, loose)
        self.declare_parameter("dz", -0.15, loose)
        self.declare_parameter("yaw_deg", 180.0, loose)  # cable (angle 0) side points aft
        self.declare_parameter("angle_sign", 1.0, loose)
        self.declare_parameter("min_range_m", 0.75, loose)
        self.declare_parameter("max_range_m", 12.0, loose)
        self.declare_parameter("intensity_threshold", 165, loose)
        self.declare_parameter("use_gain_adaptive_threshold", True, loose)
        self.declare_parameter("gain_thresholds", [95, 130, 165], loose)
        self.declare_parameter("window_duration_s", 16.0, loose)
        self.declare_parameter("max_cloud_points", 2400, loose)
        self.declare_parameter("cluster_radius_m", 0.28, loose)
        self.declare_parameter("min_cluster_hits", 3, loose)

        p = lambda name: self.get_parameter(name).value
        g_thr = [int(v) for v in list(p("gain_thresholds"))]
        if len(g_thr) < 3:
            g_thr = [95, 130, 165]
        self._pose_buf = PoseHistoryBuffer(max_samples=2000, max_slop_s=0.35)
        self._cloud = Ping360WorldCloud(
            Ping360Config(
                extrinsics=SensorExtrinsics(
                    dx=float(p("dx")),
                    dy=float(p("dy")),
                    dz=float(p("dz")),
                    yaw_deg=float(p("yaw_deg")),
                ),
                angle_sign=float(p("angle_sign")),
                min_range_m=float(p("min_range_m")),
                max_range_m=float(p("max_range_m")),
                intensity_threshold=int(p("intensity_threshold")),
                use_gain_adaptive_threshold=bool(p("use_gain_adaptive_threshold")),
                gain_intensity_thresholds=(g_thr[0], g_thr[1], g_thr[2]),
                window_duration_s=float(p("window_duration_s")),
                max_cloud_points=int(p("max_cloud_points")),
                cluster_radius_m=float(p("cluster_radius_m")),
                min_cluster_hits=int(p("min_cluster_hits")),
            )
        )
        self._every_n = max(1, int(p("publish_every_n_pings")))
        self._ping_cnt = 0

        self._pub = self.create_publisher(
            Float64MultiArray, str(p("clusters_topic")), 10
        )
        self.create_subscription(Odometry, str(p("odom_topic")), self._on_odom, 20)
        if SonarEcho is not None:
            self.create_subscription(
                SonarEcho,
                str(p("echo_topic")),
                self._on_echo,
                qos_profile_sensor_data if qos_profile_sensor_data is not None else 30,
            )
        else:
            self.get_logger().warn(
                "ping360_sonar_msgs not found; /scan_echo subscription inactive."
            )

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_odom(self, msg: Odometry) -> None:
        t = _stamp_sec(msg.header.stamp, self._now_sec())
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

    def _on_echo(self, msg) -> None:
        range_m = float(msg.range)
        if range_m <= 0.0 or not msg.intensities:
            return
        if range_m < 3.0:
            self.get_logger().warn(
                f"Ping360 range_max={range_m:.0f}m is short (GUI default is 2m); "
                "increase Ping360 range_max in GUI if targets are further.",
                throttle_duration_sec=10.0,
            )
        t = _stamp_sec(msg.header.stamp, self._now_sec())
        self._cloud.ingest_echo(
            stamp=t,
            angle_rad=float(msg.angle),
            range_max_m=range_m,
            intensities=msg.intensities,
            pose_buffer=self._pose_buf,
            gain=int(getattr(msg, "gain", 0)),
        )
        self._ping_cnt += 1
        if self._ping_cnt % self._every_n == 0:
            clusters = self._cloud.extract_clusters()
            out = Float64MultiArray()
            out.data = encode_sonar_clusters(t, clusters)
            self._pub.publish(out)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = Ping360ProcessorNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
