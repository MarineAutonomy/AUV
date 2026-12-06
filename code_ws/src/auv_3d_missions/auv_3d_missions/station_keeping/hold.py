"""Station-keeping mission: hold a fixed absolute NED pose.

Thin guidance only:
  - publish a CONSTANT /guidance/pose_reference [x,y,z,φ,θ,ψ]
  - publish /guidance/xy_enable (false until depth gate, then true)
  - status / arrived

All regulation is in auv_3d_pid_control (depth-on-z + sliding XY).
"""

from __future__ import annotations

import math
from typing import Optional

import rclpy
from geometry_msgs.msg import Quaternion
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Bool, Float64MultiArray, String


def yaw_from_quat(q: Quaternion) -> float:
    x, y, z, w = float(q.x), float(q.y), float(q.z), float(q.w)
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def wrap_pi(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


class StationKeepingMission3d(Node):
    """
    Absolute pose in the KF magnetic NED frame (origin = your DVL/nav reset):
      x = North (m), y = East (m), z = Down / depth (m).

    Publishes:
      /guidance/pose_reference  [x*, y*, z*, phi*, theta*, psi*]  (constant)
      /guidance/depth_reference [z*, phi*, theta*, psi*]
      /guidance/xy_enable       Bool — false until |z−z*| ≤ depth_gate
      /mission/status
    """

    def __init__(self) -> None:
        super().__init__("station_keeping_mission_3d")

        self.declare_parameter("odom_topic", "navigation/odometry")
        self.declare_parameter("pose_reference_topic", "/guidance/pose_reference")
        self.declare_parameter("depth_reference_topic", "/guidance/depth_reference")
        self.declare_parameter("xy_enable_topic", "/guidance/xy_enable")
        self.declare_parameter("status_topic", "/mission/status")

        self.declare_parameter("target_x", 0.0)  # North
        self.declare_parameter("target_y", 0.0)  # East
        self.declare_parameter("target_z", 1.0)  # Down
        self.declare_parameter("target_roll_deg", 0.0)
        self.declare_parameter("target_pitch_deg", 0.0)
        self.declare_parameter("target_yaw_deg", 0.0)
        self.declare_parameter("hold_current_yaw", True)

        # Enable XY only after depth is close (surface translate fights dive).
        self.declare_parameter("depth_gate", 0.20)
        self.declare_parameter("pos_tolerance", 0.30)
        self.declare_parameter("yaw_tolerance_deg", 8.0)
        # If depth is lost while translating, drop XY until depth recovers.
        self.declare_parameter("depth_lost_gate", 0.45)

        odom_topic = str(self.get_parameter("odom_topic").value)
        pose_topic = str(self.get_parameter("pose_reference_topic").value)
        depth_topic = str(self.get_parameter("depth_reference_topic").value)
        xy_topic = str(self.get_parameter("xy_enable_topic").value)
        status_topic = str(self.get_parameter("status_topic").value)

        self._x: Optional[float] = None
        self._y: Optional[float] = None
        self._z: Optional[float] = None
        self._psi: Optional[float] = None
        self._yaw_hold: Optional[float] = None
        self._xy_enable = False
        self._phase = "DIVE"  # status only: DIVE | GOTO | HOLD

        self._pose_ref_pub = self.create_publisher(Float64MultiArray, pose_topic, 10)
        self._depth_ref_pub = self.create_publisher(Float64MultiArray, depth_topic, 10)
        self._xy_enable_pub = self.create_publisher(Bool, xy_topic, 10)
        self._status_pub = self.create_publisher(String, status_topic, 10)
        self.create_subscription(Odometry, odom_topic, self._on_odom, 10)
        self.create_timer(0.1, self._on_timer)

        tx = float(self.get_parameter("target_x").value)
        ty = float(self.get_parameter("target_y").value)
        tz = float(self.get_parameter("target_z").value)
        self.get_logger().info(
            f"station_keeping_mission_3d ready — absolute NED "
            f"North={tx:.3f} East={ty:.3f} depth={tz:.3f}; "
            f"constant pose_reference; xy_enable after depth_gate="
            f"{float(self.get_parameter('depth_gate').value):.2f}m"
        )

    def _on_odom(self, msg: Odometry) -> None:
        self._x = float(msg.pose.pose.position.x)
        self._y = float(msg.pose.pose.position.y)
        self._z = float(msg.pose.pose.position.z)
        self._psi = yaw_from_quat(msg.pose.pose.orientation)
        if self._yaw_hold is None and self._psi is not None:
            self._yaw_hold = float(self._psi)
            if bool(self.get_parameter("hold_current_yaw").value):
                self.get_logger().info(
                    f"Holding current yaw={math.degrees(self._yaw_hold):.1f}°"
                )

    def _desired_yaw(self) -> float:
        if bool(self.get_parameter("hold_current_yaw").value):
            if self._yaw_hold is not None:
                return float(self._yaw_hold)
            if self._psi is not None:
                return float(self._psi)
        return wrap_pi(math.radians(float(self.get_parameter("target_yaw_deg").value)))

    def _update_xy_enable(self, tz: float) -> None:
        assert self._z is not None
        ez = abs(float(self._z) - tz)
        depth_gate = float(self.get_parameter("depth_gate").value)
        lost = float(self.get_parameter("depth_lost_gate").value)
        if not self._xy_enable:
            if ez <= depth_gate:
                self._xy_enable = True
                self.get_logger().info(
                    f"xy_enable=true (depth ok ez={ez:.3f}m) — translating to absolute target"
                )
        elif ez > lost:
            self._xy_enable = False
            self.get_logger().warn(
                f"xy_enable=false (depth lost ez={ez:.3f}m) — dive priority"
            )

    def _on_timer(self) -> None:
        if self._x is None or self._y is None or self._z is None or self._psi is None:
            return

        tx = float(self.get_parameter("target_x").value)
        ty = float(self.get_parameter("target_y").value)
        tz = float(self.get_parameter("target_z").value)
        phi_d = math.radians(float(self.get_parameter("target_roll_deg").value))
        theta_d = math.radians(float(self.get_parameter("target_pitch_deg").value))
        psi_d = self._desired_yaw()
        tol = float(self.get_parameter("pos_tolerance").value)
        yaw_tol = math.radians(float(self.get_parameter("yaw_tolerance_deg").value))
        depth_gate = float(self.get_parameter("depth_gate").value)

        self._update_xy_enable(tz)

        # CONSTANT absolute setpoint — controller does sliding / priority.
        pose = Float64MultiArray()
        pose.data = [tx, ty, tz, phi_d, theta_d, psi_d]
        self._pose_ref_pub.publish(pose)

        depth = Float64MultiArray()
        depth.data = [tz, phi_d, theta_d, psi_d]
        self._depth_ref_pub.publish(depth)

        en = Bool()
        en.data = bool(self._xy_enable)
        self._xy_enable_pub.publish(en)

        ex_n = tx - self._x
        ey_e = ty - self._y
        ez = float(self._z) - tz
        err_xy = math.hypot(ex_n, ey_e)
        yaw_err = abs(wrap_pi(psi_d - float(self._psi)))

        if not self._xy_enable:
            self._phase = "DIVE"
        elif err_xy <= tol and abs(ez) <= depth_gate and yaw_err <= yaw_tol:
            self._phase = "HOLD"
        else:
            self._phase = "GOTO"

        st = String()
        st.data = (
            f"station_keeping_3d: {self._phase} xy_en={int(self._xy_enable)} "
            f"NED=({self._x:.2f}N,{self._y:.2f}E,{self._z:.2f}D) "
            f"tgt=({tx:.2f}N,{ty:.2f}E,{tz:.2f}D) "
            f"err_xy={err_xy:.2f}m ez={ez:+.2f}m yaw_err={math.degrees(yaw_err):.1f}°"
            + (" HOLDING" if self._phase == "HOLD" else "")
        )
        self._status_pub.publish(st)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = StationKeepingMission3d()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
