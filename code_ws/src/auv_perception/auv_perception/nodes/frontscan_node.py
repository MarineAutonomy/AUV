"""ROS 2 node: Cerulean Omniscan 450 FS forward-scan feature & safety extractor.

Subscribes:
  - /frontscan450/range          (frontscan_ros2/msg/FrontScanSonar)
Publishes:
  - /perception/frontscan_features (std_msgs/msg/Float64MultiArray)
"""

from __future__ import annotations

try:
    import rclpy
    from rcl_interfaces.msg import ParameterDescriptor
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import Float64MultiArray
except ImportError:
    rclpy = None  # type: ignore[assignment]
    ParameterDescriptor = Float64MultiArray = None  # type: ignore[assignment,misc]
    qos_profile_sensor_data = None  # type: ignore[assignment]
    Node = object  # type: ignore[assignment,misc]

try:
    from frontscan_ros2.msg import FrontScanSonar
except ImportError:
    FrontScanSonar = None  # type: ignore[assignment,misc]

from ..frontscan import FrontScanConfig, FrontScanProcessor
from ..wire import encode_frontscan_features


class FrontScanProcessorNode(Node):
    def __init__(self) -> None:
        super().__init__("frontscan_processor_node")
        loose = ParameterDescriptor(dynamic_typing=True)

        self.declare_parameter("frontscan_topic", "/frontscan450/range")
        self.declare_parameter("features_topic", "/perception/frontscan_features")
        self.declare_parameter("min_blank_m", 0.35, loose)
        self.declare_parameter("max_valid_m", 10.0, loose)
        self.declare_parameter("prominence_db", 9.0, loose)
        self.declare_parameter("emergency_stop_m", 0.40, loose)
        self.declare_parameter("emergency_confirm_pings", 2, loose)

        p = lambda name: self.get_parameter(name).value
        self._proc = FrontScanProcessor(
            FrontScanConfig(
                min_blank_m=float(p("min_blank_m")),
                max_valid_m=float(p("max_valid_m")),
                prominence_db=float(p("prominence_db")),
                emergency_stop_m=float(p("emergency_stop_m")),
                emergency_confirm_pings=int(p("emergency_confirm_pings")),
            )
        )
        self._pub = self.create_publisher(
            Float64MultiArray, str(p("features_topic")), 10
        )
        if FrontScanSonar is not None:
            self.create_subscription(
                FrontScanSonar,
                str(p("frontscan_topic")),
                self._on_scan,
                qos_profile_sensor_data if qos_profile_sensor_data is not None else 10,
            )
        else:
            self.get_logger().warn(
                "frontscan_ros2 not found; /frontscan450/range subscription inactive."
            )

    def _on_scan(self, msg) -> None:
        start_mm = int(msg.start_mm)
        length_mm = int(msg.length_mm)
        if length_mm <= 0 or not msg.scaled_data:
            return
        if start_mm / 1000.0 > self._proc.cfg.emergency_stop_m:
            self.get_logger().warn(
                f"Frontscan start_mm={start_mm}mm > emergency_stop_m={self._proc.cfg.emergency_stop_m:.2f}m; "
                "near-field emergency stop is blind.",
                throttle_duration_sec=10.0,
            )
        now_s = self.get_clock().now().nanoseconds * 1e-9
        sec = float(msg.header.stamp.sec) + 1e-9 * float(msg.header.stamp.nanosec)
        t = sec if sec > 0.0 else now_s
        feat = self._proc.process_profile(
            stamp=t,
            start_mm=start_mm,
            length_mm=length_mm,
            scaled_db=msg.scaled_data,
        )
        if feat is not None:
            out = Float64MultiArray()
            out.data = encode_frontscan_features(feat)
            self._pub.publish(out)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = FrontScanProcessorNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
