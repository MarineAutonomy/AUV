#!/usr/bin/env python3
"""Navigation integrity ROS node.

Publishes:
  - /guidance/nav_ok   (std_msgs/Bool) — False until filter ready AND odom healthy;
    controllers must force thrusters neutral (stronger than FrontScan safety_ok XY hold).
  - /nav_integrity/status (std_msgs/String) — human-readable reason

Subscribes:
  - /navigation/odometry
  - /navigation/filter_ready (Bool) — KF init complete (DVL lock + DR handshake + …)
  - /navigation/status (String) — stage detail from navigation

Optional: publish neutral /auv/thruster_cmd while faulted (backup if control is down).
"""
from __future__ import annotations

import json
import os
from typing import Optional

from std_msgs.msg import Bool, Int32MultiArray, String

try:
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
except ImportError:  # pragma: no cover
    rclpy = None  # type: ignore
    Node = object  # type: ignore
    Odometry = object  # type: ignore
    DurabilityPolicy = HistoryPolicy = QoSProfile = ReliabilityPolicy = None  # type: ignore

from ..supervisor import NavIntegrityConfig, NavIntegritySupervisor, OdomSample, quat_to_rpy

# Shared with vehicle agent / GUI (workspace mount).
_DEFAULT_STATE_FILE = "/workspaces/mavlab/autonomy/state/nav_ok_live.json"


def _spin_node(cls, args=None) -> None:
    if rclpy is None:
        raise RuntimeError("rclpy is required to run nav_integrity_node")
    rclpy.init(args=args)
    node = cls()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def _stage_from_nav_status(raw: str) -> str:
    """Extract stage=... token from navigation status string."""
    for part in (raw or "").split():
        if part.startswith("stage="):
            return part.split("=", 1)[1].strip()
    return (raw or "").strip()


class NavIntegrityNode(Node):
    def __init__(self) -> None:
        super().__init__("nav_integrity_node")

        self.declare_parameter("odom_topic", "/navigation/odometry")
        self.declare_parameter("filter_ready_topic", "/navigation/filter_ready")
        self.declare_parameter("nav_status_topic", "/navigation/status")
        self.declare_parameter("nav_ok_topic", "/guidance/nav_ok")
        self.declare_parameter("status_topic", "/nav_integrity/status")
        self.declare_parameter("thruster_topic", "/auv/thruster_cmd")
        self.declare_parameter("publish_thruster_neutral_on_fault", True)
        self.declare_parameter("pwm_neutral", 1500)
        self.declare_parameter("publish_hz", 10.0)

        self.declare_parameter("settle_s", 3.0)
        self.declare_parameter("odom_timeout_s", 1.0)
        self.declare_parameter("max_pose_jump_m", 2.5)
        self.declare_parameter("max_linear_speed_mps", 2.5)
        self.declare_parameter("max_angular_speed_rps", 2.0)
        self.declare_parameter("max_roll_deg", 50.0)
        self.declare_parameter("max_pitch_deg", 50.0)
        self.declare_parameter("latch_fault", True)
        self.declare_parameter("require_filter_ready", True)
        self.declare_parameter("fault_on_ready_drop", True)
        self.declare_parameter(
            "state_file",
            os.environ.get("MAV_NAV_INTEGRITY_STATE", _DEFAULT_STATE_FILE),
        )

        p = self.get_parameter
        import math

        self._state_file = str(p("state_file").value)
        self._sup = NavIntegritySupervisor(
            NavIntegrityConfig(
                settle_s=float(p("settle_s").value),
                odom_timeout_s=float(p("odom_timeout_s").value),
                max_pose_jump_m=float(p("max_pose_jump_m").value),
                max_linear_speed_mps=float(p("max_linear_speed_mps").value),
                max_angular_speed_rps=float(p("max_angular_speed_rps").value),
                max_roll_rad=math.radians(float(p("max_roll_deg").value)),
                max_pitch_rad=math.radians(float(p("max_pitch_deg").value)),
                latch_fault=bool(p("latch_fault").value),
                require_filter_ready=bool(p("require_filter_ready").value),
                fault_on_ready_drop=bool(p("fault_on_ready_drop").value),
            )
        )

        self._latest: Optional[OdomSample] = None
        self._filter_ready = False
        self._filter_stage = "waiting_filter_ready"
        self._last_logged: Optional[tuple[bool, str, bool]] = None

        self._ok_pub = self.create_publisher(Bool, str(p("nav_ok_topic").value), 10)
        self._status_pub = self.create_publisher(String, str(p("status_topic").value), 10)
        self._thr_pub = None
        if bool(p("publish_thruster_neutral_on_fault").value):
            self._thr_pub = self.create_publisher(
                Int32MultiArray, str(p("thruster_topic").value), 10
            )
        self._neutral = int(p("pwm_neutral").value)

        latch_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
        )
        self.create_subscription(Odometry, str(p("odom_topic").value), self._on_odom, 10)
        self.create_subscription(
            Bool, str(p("filter_ready_topic").value), self._on_filter_ready, latch_qos
        )
        self.create_subscription(
            String, str(p("nav_status_topic").value), self._on_nav_status, latch_qos
        )
        hz = float(p("publish_hz").value)
        period = 1.0 / hz if hz > 0 else 0.1
        self.create_timer(period, self._on_timer)

        self.get_logger().info(
            "nav_integrity up "
            f"odom={p('odom_topic').value} ready={p('filter_ready_topic').value} "
            f"nav_ok={p('nav_ok_topic').value} latch={p('latch_fault').value} "
            f"require_ready={p('require_filter_ready').value}"
        )

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_odom(self, msg: Odometry) -> None:
        q = msg.pose.pose.orientation
        roll, pitch, yaw = quat_to_rpy(q.x, q.y, q.z, q.w)
        pos = msg.pose.pose.position
        t = msg.twist.twist
        self._latest = OdomSample(
            t=self._now(),
            x=float(pos.x),
            y=float(pos.y),
            z=float(pos.z),
            roll=roll,
            pitch=pitch,
            yaw=yaw,
            vx=float(t.linear.x),
            vy=float(t.linear.y),
            vz=float(t.linear.z),
            wx=float(t.angular.x),
            wy=float(t.angular.y),
            wz=float(t.angular.z),
        )

    def _on_filter_ready(self, msg: Bool) -> None:
        self._filter_ready = bool(msg.data)

    def _on_nav_status(self, msg: String) -> None:
        stage = _stage_from_nav_status(str(msg.data or ""))
        if stage:
            self._filter_stage = stage

    def _on_timer(self) -> None:
        st = self._sup.tick(
            self._now(),
            self._latest,
            filter_ready=self._filter_ready,
            filter_stage=self._filter_stage,
        )

        ok = Bool()
        ok.data = bool(st.nav_ok)
        self._ok_pub.publish(ok)

        status = String()
        status.data = (
            f"reason={st.reason} ok={st.nav_ok} latched={st.latched} "
            f"filter_ready={self._filter_ready}"
        )
        self._status_pub.publish(status)

        try:
            parent = os.path.dirname(self._state_file)
            if parent:
                os.makedirs(parent, exist_ok=True)
            with open(self._state_file, "w", encoding="utf-8") as f:
                json.dump(
                    {
                        "nav_ok": bool(st.nav_ok),
                        "reason": st.reason,
                        "latched": bool(st.latched),
                        "filter_ready": bool(self._filter_ready),
                    },
                    f,
                )
        except OSError as e:
            self.get_logger().warn(f"Could not write state file: {e}", throttle_duration_sec=5.0)

        if self._thr_pub is not None and not st.nav_ok:
            msg = Int32MultiArray()
            msg.data = [self._neutral] * 8
            self._thr_pub.publish(msg)


def main(args=None) -> None:
    _spin_node(NavIntegrityNode, args)


if __name__ == "__main__":
    main()
