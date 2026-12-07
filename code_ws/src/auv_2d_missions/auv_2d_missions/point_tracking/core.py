"""Shared 2D LOS / ILOS point tracking (heading + surge speed guidance).

While tracking:   /guidance/reference      [u_d, 0, psi_d]  (controller speed mode)
After last WP:    /guidance/pose_reference [x_f, y_f, psi]  (controller pose mode =
                  station keeping on the final waypoint, holding the last heading)
"""

from __future__ import annotations

import math
from typing import List, Optional, Tuple

try:
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from std_msgs.msg import Float64MultiArray, String
except ImportError:  # unit tests without a sourced ROS workspace
    Odometry = None  # type: ignore[assignment,misc]
    Node = object  # type: ignore[assignment,misc]
    Float64MultiArray = String = None  # type: ignore[assignment,misc]


def normalize_waypoints(xs: List[float], ys: List[float]) -> List[Tuple[float, float]]:
    n = min(len(xs), len(ys))
    return [(float(xs[i]), float(ys[i])) for i in range(n)]


def wrap_to_pi(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_from_quat(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def surge_for_turn(
    u_cruise: float,
    u_min: float,
    yaw_err: Optional[float],
    remain: float,
    turn_slow: float,
    turn_stop: float,
    corner_dist: float,
) -> float:
    """Scale surge down for large heading error (rad) and near-corner approach.

    Mission owns desired cruise/turn speeds; controller owns the hard max_surge_speed cap.
    """
    corner_dist = max(0.1, corner_dist)
    scale = 1.0
    if yaw_err is not None:
        err = abs(yaw_err)
        if err >= turn_stop:
            scale = 0.0
        elif err > turn_slow:
            scale = 1.0 - (err - turn_slow) / max(1e-6, turn_stop - turn_slow)

    if remain < corner_dist:
        scale *= max(0.0, remain / corner_dist)

    u = max(0.0, u_cruise) * scale
    # Keep u_min only when mostly aligned; allow 0 while turning hard.
    if scale >= 0.5:
        u = max(min(u_min, u_cruise), u)
    return float(max(0.0, u))


class PointTracking2d(Node):
    """LOS (integral=False) or ILOS (integral=True) path following."""

    def __init__(self, node_name: str, label: str, integral: bool) -> None:
        super().__init__(node_name)
        self._label = label
        self._integral = integral

        self.declare_parameter("odom_topic", "navigation/odometry")
        self.declare_parameter("reference_topic", "/guidance/reference")
        self.declare_parameter("pose_reference_topic", "/guidance/pose_reference")
        self.declare_parameter("status_topic", "/mission/status")
        self.declare_parameter("waypoints_x", [0.0, 1.0, 1.0, 0.0])
        self.declare_parameter("waypoints_y", [0.0, 0.0, 1.0, 1.0])
        self.declare_parameter("acceptance_radius", 0.60)
        self.declare_parameter("switch_alongtrack_margin", 0.40)
        self.declare_parameter("u_cruise", 0.18)
        self.declare_parameter("u_min", 0.04)
        self.declare_parameter("lookahead", 1.40)
        # Corner softener: cut surge while |heading error| is large / near WP.
        self.declare_parameter("turn_slow_deg", 25.0)
        self.declare_parameter("turn_stop_deg", 55.0)
        self.declare_parameter("corner_slow_dist", 1.5)
        if integral:
            self.declare_parameter("ilos_ki", 0.05)
            self.declare_parameter("ilos_int_limit", 2.0)

        xs = list(self.get_parameter("waypoints_x").value)
        ys = list(self.get_parameter("waypoints_y").value)
        self._waypoints = normalize_waypoints(xs, ys)
        self._idx = 0
        self._done = len(self._waypoints) < 2
        self._x: Optional[float] = None
        self._y: Optional[float] = None
        self._yaw: Optional[float] = None
        self._psi_hold: Optional[float] = None
        self._z_ilos = 0.0
        self._last_t = self.get_clock().now()

        p = self.get_parameter
        self._ref_pub = self.create_publisher(Float64MultiArray, str(p("reference_topic").value), 10)
        self._pose_pub = self.create_publisher(Float64MultiArray, str(p("pose_reference_topic").value), 10)
        self._status_pub = self.create_publisher(String, str(p("status_topic").value), 10)
        self._odom_sub = self.create_subscription(Odometry, str(p("odom_topic").value), self._on_odom, 10)
        self._timer = self.create_timer(0.1, self._on_timer)

    def _on_odom(self, msg: Odometry) -> None:
        self._x = float(msg.pose.pose.position.x)
        self._y = float(msg.pose.pose.position.y)
        q = msg.pose.pose.orientation
        self._yaw = yaw_from_quat(q.x, q.y, q.z, q.w)

    def _publish_reference(self, u_d: float, v_d: float, psi_d: float) -> None:
        m = Float64MultiArray()
        m.data = [float(u_d), float(v_d), float(psi_d)]
        self._ref_pub.publish(m)

    def _publish_status(self, text: str) -> None:
        m = String()
        m.data = text
        self._status_pub.publish(m)

    def _hold_final(self) -> None:
        assert self._x is not None and self._y is not None
        xf, yf = self._waypoints[-1]
        if self._psi_hold is None:
            self._psi_hold = self._yaw if self._yaw is not None else 0.0
        m = Float64MultiArray()
        m.data = [float(xf), float(yf), float(self._psi_hold)]
        self._pose_pub.publish(m)
        dist = math.hypot(xf - self._x, yf - self._y)
        acceptance = float(self.get_parameter("acceptance_radius").value)
        state = "completed (holding final waypoint)" if dist <= acceptance else "finishing: going to final waypoint"
        self._publish_status(f"{self._label}: {state} dist={dist:.2f}m")

    def _on_timer(self) -> None:
        if self._x is None or self._y is None:
            return
        if self._done:
            if self._waypoints:
                self._hold_final()
            return

        now = self.get_clock().now()
        dt = (now - self._last_t).nanoseconds * 1e-9
        self._last_t = now
        if dt <= 0.0 or dt > 0.5:
            dt = 0.1

        p = self.get_parameter
        u_cruise = float(p("u_cruise").value)
        u_min = float(p("u_min").value)
        lookahead = float(p("lookahead").value)
        switch_margin = float(p("switch_alongtrack_margin").value)

        i0 = self._idx
        i1 = i0 + 1
        if i1 >= len(self._waypoints):
            self._done = True
            return

        x0, y0 = self._waypoints[i0]
        x1, y1 = self._waypoints[i1]
        seg_dx, seg_dy = x1 - x0, y1 - y0
        seg_len = math.hypot(seg_dx, seg_dy)
        if seg_len < 1e-6:
            self._idx += 1
            return

        tx, ty = seg_dx / seg_len, seg_dy / seg_len
        rx, ry = self._x - x0, self._y - y0
        e_x = tx * rx + ty * ry
        e_y = -ty * rx + tx * ry
        remain = seg_len - e_x

        if e_x >= seg_len - switch_margin:
            self._idx += 1
            self._z_ilos *= 0.5
            if self._idx >= len(self._waypoints) - 1:
                self._done = True
                self._hold_final()
            return

        e_int = 0.0
        if self._integral:
            lim = float(p("ilos_int_limit").value)
            self._z_ilos = max(-lim, min(lim, self._z_ilos + e_y * dt))
            e_int = float(p("ilos_ki").value) * self._z_ilos

        chi_path = math.atan2(seg_dy, seg_dx)
        psi_d = chi_path - math.atan2(e_y + e_int, max(1e-3, lookahead))
        self._psi_hold = psi_d
        yaw_err = None if self._yaw is None else wrap_to_pi(psi_d - self._yaw)
        u_d = surge_for_turn(
            u_cruise,
            u_min,
            yaw_err,
            remain,
            math.radians(float(p("turn_slow_deg").value)),
            math.radians(float(p("turn_stop_deg").value)),
            float(p("corner_slow_dist").value),
        )
        self._publish_reference(u_d, 0.0, psi_d)
        yaw_err_deg = 0.0 if yaw_err is None else math.degrees(abs(yaw_err))
        self._publish_status(
            f"{self._label}: leg={i0 + 1}->{i1 + 1}/{len(self._waypoints)} "
            f"cross={e_y:.2f}m u={u_d:.2f} yaw_err={yaw_err_deg:.0f}deg"
        )
