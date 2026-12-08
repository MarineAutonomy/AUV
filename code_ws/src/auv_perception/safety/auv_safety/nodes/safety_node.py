"""ROS 2 node: always-on FrontScan keep-out / hit inhibit.

Subscribes:
  - /frontscan450/range              (frontscan_ros2/msg/FrontScanSonar)
Publishes:
  - /guidance/safety_ok              (std_msgs/msg/Bool) — False = inhibit XY
  - /safety/status                   (std_msgs/msg/String) — human-readable reason
"""

from __future__ import annotations

try:
    import rclpy
    from rcl_interfaces.msg import ParameterDescriptor
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import Bool, String
except ImportError:
    rclpy = None  # type: ignore[assignment]
    ParameterDescriptor = None  # type: ignore[assignment,misc]
    qos_profile_sensor_data = None  # type: ignore[assignment]
    Bool = String = None  # type: ignore[assignment,misc]
    Node = object  # type: ignore[assignment,misc]

try:
    from frontscan_ros2.msg import FrontScanSonar
except ImportError:
    FrontScanSonar = None  # type: ignore[assignment,misc]

from auv_perception.pose_sync import stamp_to_sec

from ..supervisor import SafetyConfig, SafetySupervisor


def spin_node(cls, args=None) -> None:
    if rclpy is None:
        raise RuntimeError("rclpy is required to run safety_supervisor_node")
    rclpy.init(args=args)
    node = cls()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


class SafetySupervisorNode(Node):
    def __init__(self) -> None:
        super().__init__("safety_supervisor_node")
        loose = ParameterDescriptor(dynamic_typing=True)

        self.declare_parameter("frontscan_topic", "/frontscan450/range")
        self.declare_parameter("safety_ok_topic", "/guidance/safety_ok")
        self.declare_parameter("status_topic", "/safety/status")
        self.declare_parameter("min_blank_m", 0.35, loose)
        self.declare_parameter("max_valid_m", 10.0, loose)
        self.declare_parameter("prominence_db", 9.0, loose)
        self.declare_parameter("emergency_stop_m", 0.40, loose)
        self.declare_parameter("emergency_confirm_pings", 2, loose)
        self.declare_parameter("min_clearance_m", 0.80, loose)
        self.declare_parameter("publish_hz", 10.0, loose)
        # After this with no FrontScan, publish safety_ok=false (do not stay OK forever).
        self.declare_parameter("scan_timeout_s", 1.0, loose)

        p = lambda name: self.get_parameter(name).value
        self._sup = SafetySupervisor(
            SafetyConfig(
                min_blank_m=float(p("min_blank_m")),
                max_valid_m=float(p("max_valid_m")),
                prominence_db=float(p("prominence_db")),
                emergency_stop_m=float(p("emergency_stop_m")),
                emergency_confirm_pings=int(p("emergency_confirm_pings")),
                min_clearance_m=float(p("min_clearance_m")),
            )
        )
        self._scan_timeout_s = float(p("scan_timeout_s"))
        self._last_scan_t: float | None = None
        self._start_t = self.get_clock().now().nanoseconds * 1e-9
        self._ok_pub = self.create_publisher(Bool, str(p("safety_ok_topic")), 10)
        self._status_pub = self.create_publisher(String, str(p("status_topic")), 10)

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

        period = 1.0 / max(1e-3, float(p("publish_hz")))
        self.create_timer(period, self._on_timer)
        self.get_logger().info(
            "Safety supervisor up "
            f"(emergency_stop_m={float(p('emergency_stop_m')):.2f}, "
            f"min_clearance_m={float(p('min_clearance_m')):.2f}, "
            f"scan_timeout_s={self._scan_timeout_s:.2f})"
        )

    def _on_scan(self, msg) -> None:
        start_mm = int(msg.start_mm)
        length_mm = int(msg.length_mm)
        if length_mm <= 0 or not msg.scaled_data:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        t = stamp_to_sec(msg.header.stamp, now)
        self._last_scan_t = now
        self._sup.update_profile(t, start_mm, length_mm, msg.scaled_data)

    def _on_timer(self) -> None:
        now = self.get_clock().now().nanoseconds * 1e-9
        st = self._sup.last
        reason = st.reason
        safety_ok = bool(st.safety_ok)
        # Fail closed if FrontScan never arrived / went silent (wet-test footgun).
        if self._last_scan_t is None:
            if (now - self._start_t) > self._scan_timeout_s:
                safety_ok = False
                reason = "no_data"
        elif (now - self._last_scan_t) > self._scan_timeout_s:
            safety_ok = False
            reason = "stale"
        ok = Bool()
        ok.data = safety_ok
        self._ok_pub.publish(ok)
        status = String()
        obs = (
            f"{st.first_obstacle_m:.2f}m"
            if st.first_obstacle_m is not None
            else "none"
        )
        status.data = f"{reason} obstacle={obs} ok={safety_ok}"
        self._status_pub.publish(status)


def main(args=None) -> None:
    spin_node(SafetySupervisorNode, args)


if __name__ == "__main__":
    main()
