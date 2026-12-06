import math
from typing import List, Optional, Tuple

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray, String


def normalize_waypoints(xs: List[float], ys: List[float]) -> List[Tuple[float, float]]:
    n = min(len(xs), len(ys))
    return [(float(xs[i]), float(ys[i])) for i in range(n)]


def wrap_to_pi(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_from_quat(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


class PointTrackingMission2dLos(Node):
    """2D point tracking with simple LOS guidance."""

    def __init__(self) -> None:
        super().__init__("point_tracking_mission_2d_los")

        self.declare_parameter("odom_topic", "navigation/odometry")
        self.declare_parameter("reference_topic", "/guidance/reference")
        self.declare_parameter("status_topic", "/mission/status")
        self.declare_parameter("waypoints_x", [0.0, 1.0, 1.0, 0.0])
        self.declare_parameter("waypoints_y", [0.0, 0.0, 1.0, 1.0])
        self.declare_parameter("acceptance_radius", 0.35)
        self.declare_parameter("u_cruise", 0.25)
        self.declare_parameter("u_min", 0.05)
        self.declare_parameter("u_max", 0.35)
        self.declare_parameter("lookahead", 0.8)
        self.declare_parameter("switch_alongtrack_margin", 0.1)
        # Corner softener: cut surge while |heading error| is large / near WP.
        self.declare_parameter("turn_slow_deg", 25.0)
        self.declare_parameter("turn_stop_deg", 55.0)
        self.declare_parameter("corner_slow_dist", 1.5)

        xs = list(self.get_parameter("waypoints_x").value)
        ys = list(self.get_parameter("waypoints_y").value)
        self._waypoints = normalize_waypoints(xs, ys)
        self._idx = 0
        self._done = len(self._waypoints) < 2
        self._x: Optional[float] = None
        self._y: Optional[float] = None
        self._yaw: Optional[float] = None

        self._ref_pub = self.create_publisher(Float64MultiArray, str(self.get_parameter("reference_topic").value), 10)
        self._status_pub = self.create_publisher(String, str(self.get_parameter("status_topic").value), 10)
        self._odom_sub = self.create_subscription(Odometry, str(self.get_parameter("odom_topic").value), self._on_odom, 10)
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

    def _surge_for_turn(self, u_cruise: float, u_min: float, u_max: float, psi_d: float, remain: float) -> float:
        """Scale surge down for large heading error and near-corner approach."""
        turn_slow = math.radians(float(self.get_parameter("turn_slow_deg").value))
        turn_stop = math.radians(float(self.get_parameter("turn_stop_deg").value))
        corner_dist = max(0.1, float(self.get_parameter("corner_slow_dist").value))

        scale = 1.0
        if self._yaw is not None:
            err = abs(wrap_to_pi(psi_d - self._yaw))
            if err >= turn_stop:
                scale = 0.0
            elif err > turn_slow:
                scale = 1.0 - (err - turn_slow) / max(1e-6, turn_stop - turn_slow)

        if remain < corner_dist:
            scale *= max(0.0, remain / corner_dist)

        u = u_cruise * scale
        # Keep u_min only when mostly aligned; allow 0 while turning hard.
        if scale >= 0.5:
            u = max(u_min, u)
        return float(max(0.0, min(u_max, u)))

    def _on_timer(self) -> None:
        if self._x is None or self._y is None:
            return
        if self._done:
            # Hold last commanded heading (do not snap psi_d to 0).
            psi_hold = getattr(self, "_psi_hold", 0.0)
            self._publish_reference(0.0, 0.0, float(psi_hold))
            self._publish_status("point_tracking_2d_los: completed (holding)")
            return

        acceptance = float(self.get_parameter("acceptance_radius").value)
        u_cruise = float(self.get_parameter("u_cruise").value)
        u_min = float(self.get_parameter("u_min").value)
        u_max = float(self.get_parameter("u_max").value)
        lookahead = float(self.get_parameter("lookahead").value)
        switch_margin = float(self.get_parameter("switch_alongtrack_margin").value)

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
            if self._idx >= len(self._waypoints) - 1:
                xf, yf = self._waypoints[-1]
                if math.hypot(xf - self._x, yf - self._y) <= acceptance:
                    self._done = True
                    psi_hold = getattr(self, "_psi_hold", 0.0)
                    self._publish_reference(0.0, 0.0, float(psi_hold))
                    self._publish_status("point_tracking_2d_los: completed (holding)")
                return
            return

        chi_path = math.atan2(seg_dy, seg_dx)
        psi_d = chi_path - math.atan2(e_y, max(1e-3, lookahead))
        self._psi_hold = psi_d
        u_d = self._surge_for_turn(u_cruise, u_min, u_max, psi_d, remain)
        yaw_err_deg = 0.0
        if self._yaw is not None:
            yaw_err_deg = math.degrees(abs(wrap_to_pi(psi_d - self._yaw)))
        self._publish_reference(u_d, 0.0, psi_d)
        self._publish_status(
            f"point_tracking_2d_los: leg={i0 + 1}->{i1 + 1}/{len(self._waypoints)} "
            f"cross={e_y:.2f}m u={u_d:.2f} yaw_err={yaw_err_deg:.0f}deg"
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PointTrackingMission2dLos()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
