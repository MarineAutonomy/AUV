#!/usr/bin/env python3
"""On-vehicle relay: ping → pong for teleop transport latency bench."""
from __future__ import annotations

import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32


class Relay(Node):
    def __init__(self) -> None:
        super().__init__("mav_gui_latency_relay")
        self.pub = self.create_publisher(Int32, "/mav_gui/latency_pong", 10)
        self.create_subscription(Int32, "/mav_gui/latency_ping", self._on_ping, 10)
        self.get_logger().info("latency relay up (ping→pong)")

    def _on_ping(self, msg: Int32) -> None:
        out = Int32()
        out.data = msg.data
        self.pub.publish(out)


def main() -> None:
    rclpy.init()
    node = Relay()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
