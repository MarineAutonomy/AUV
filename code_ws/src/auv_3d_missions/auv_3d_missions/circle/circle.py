"""3D circle maneuver for auv_3d_pid_control.

Drive a circle of given centre / radius at a constant depth. Same controller contract
as 3D point tracking (LOS), the horizontal path is a circle instead of a polyline:

  while circling:  /guidance/reference       [u_d, 0, psi_d]     (controller speed mode)
                   /guidance/depth_reference [z, 0, 0, psi_d]
  after N laps:    /guidance/pose_reference  [x, y, z, 0, 0, psi] (station keeping on the
                   point where the circle was joined, heading along the circle)
  always:          /guidance/xy_enable - false until |z - depth| <= depth_gate

Guidance (LOS on a circle, ILOS integral optional):
  psi_d = chi_tangent - atan((e_y + ki*int) / lookahead)
  chi_tangent = theta + dir*pi/2, e_y = -dir*(rho - R)
with theta the bearing of the vehicle from the centre (x north, y east) and dir = +1 for
clockwise seen from above (yaw increases), -1 for counter-clockwise.
Far from the circle (even from its centre) it first dives to depth in place, then captures
the circle; laps are counted from the point where the circle was joined.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional

from auv_3d_missions.point_tracking.core import (
    GuidanceStep3d,
    surge_for_turn,
    update_ilos_integrator,
    wrap_to_pi,
    yaw_from_quat,
)

try:
    from nav_msgs.msg import Odometry
    from rcl_interfaces.msg import ParameterDescriptor
    from rclpy.node import Node
    from std_msgs.msg import Bool, Float64MultiArray, String
except ImportError:  # unit tests without a sourced ROS workspace
    Odometry = None  # type: ignore[assignment,misc]
    Node = object  # type: ignore[assignment,misc]
    Bool = Float64MultiArray = String = None  # type: ignore[assignment,misc]

MIN_RADIUS = 0.30  # m, below this the vehicle cannot follow (yaw-rate limit)
CENTRE_DEADBAND = 0.25  # m, bearing is undefined this close to the centre


@dataclass
class CircleParams:
    center_x: float = 0.0
    center_y: float = 0.0
    radius: float = 2.0
    depth: float = 1.0
    direction: float = 1.0  # +1 clockwise (seen from above), -1 counter-clockwise
    laps: float = 1.0  # 0 = keep circling until stopped
    u_cruise: float = 0.15
    u_min: float = 0.04
    lookahead: float = 1.40
    ilos_ki: float = 0.10
    ilos_int_limit: float = 2.0
    max_yaw_rate_dps: float = 12.0  # caps surge so the circle stays yawable: u <= R*rate
    turn_slow_deg: float = 25.0
    turn_stop_deg: float = 55.0
    capture_tolerance: float = 0.40  # |rho - R| within this starts lap counting
    acceptance_radius: float = 0.40
    depth_gate: float = 0.20
    depth_lost_gate: float = 0.45


class CircleTracker3d:
    """Pure-Python circle state machine (wrapped by the CircleManeuver3d ROS node)."""

    def __init__(self, label: str = "circle_3d") -> None:
        self._label = label
        self._xy_enable = False
        self._z_ilos = 0.0
        self._captured = False
        self._theta_start = 0.0
        self._theta_prev = 0.0
        self._progress = 0.0  # rad travelled along the circle since capture
        self._done = False
        self._hold: Optional[tuple] = None  # (x, y, z, psi) once finished
        self._psi_hold: Optional[float] = None

    @property
    def done(self) -> bool:
        return self._done

    @property
    def captured(self) -> bool:
        return self._captured

    @property
    def laps_done(self) -> float:
        return self._progress / (2.0 * math.pi)

    def _update_xy_enable(self, z: float, cfg: CircleParams) -> None:
        ez = abs(z - cfg.depth)
        if not self._xy_enable:
            if ez <= cfg.depth_gate:
                self._xy_enable = True
        elif ez > cfg.depth_lost_gate:
            self._xy_enable = False

    def _hold_step(self, x: float, y: float, z: float, cfg: CircleParams) -> GuidanceStep3d:
        assert self._hold is not None
        hx, hy, hz, psi = self._hold
        dist = math.sqrt((hx - x) ** 2 + (hy - y) ** 2 + (hz - z) ** 2)
        state = (
            "completed (holding)" if dist <= cfg.acceptance_radius else "finishing: going to end point"
        )
        self._update_xy_enable(z, cfg)
        return GuidanceStep3d(
            speed_ref=None,
            pose_ref=(hx, hy, hz, 0.0, 0.0, psi),
            depth_ref=(hz, 0.0, 0.0, psi),
            xy_enable=bool(self._xy_enable),
            status=f"{self._label}: {state} dist={dist:.2f}m laps={self.laps_done:.2f} xy_en={int(self._xy_enable)}",
        )

    def step(
        self,
        x: float,
        y: float,
        z: float,
        yaw: Optional[float],
        dt: float,
        cfg: CircleParams,
    ) -> GuidanceStep3d:
        R = max(MIN_RADIUS, float(cfg.radius))
        d = 1.0 if cfg.direction >= 0.0 else -1.0

        if self._done:
            return self._hold_step(x, y, z, cfg)

        dx, dy = x - cfg.center_x, y - cfg.center_y
        rho = math.hypot(dx, dy)
        r_out = rho - R  # >0 outside the circle
        e_y = -d * r_out

        self._update_xy_enable(z, cfg)
        u_cap = math.radians(cfg.max_yaw_rate_dps) * R

        if rho <= min(CENTRE_DEADBAND, 0.4 * R):
            # The bearing from the centre is undefined here: keep the heading and drive
            # straight out; the circle guidance takes over as soon as the bearing is defined.
            psi = yaw if yaw is not None else 0.0
            u_d = min(cfg.u_cruise, u_cap) if self._xy_enable else 0.0
            return GuidanceStep3d(
                speed_ref=(float(u_d), 0.0, float(psi)),
                pose_ref=None,
                depth_ref=(float(cfg.depth), 0.0, 0.0, float(psi)),
                xy_enable=bool(self._xy_enable),
                status=(
                    f"{self._label}: leaving centre r_err={r_out:+.2f}m xy_en={int(self._xy_enable)} "
                    f"u={u_d:.2f} z={z:.2f}m z_d={cfg.depth:.2f}m"
                ),
            )
        theta = math.atan2(dy, dx)

        # Lap bookkeeping: start counting once the circle has been joined at depth.
        if not self._captured:
            if self._xy_enable and abs(r_out) <= cfg.capture_tolerance:
                self._captured = True
                self._theta_start = theta
                self._theta_prev = theta
                self._progress = 0.0
        else:
            self._progress += d * wrap_to_pi(theta - self._theta_prev)
            self._theta_prev = theta
            if cfg.laps > 0.0 and self._progress >= 2.0 * math.pi * cfg.laps:
                self._done = True
                th = self._theta_start
                self._hold = (
                    cfg.center_x + R * math.cos(th),
                    cfg.center_y + R * math.sin(th),
                    cfg.depth,
                    wrap_to_pi(th + d * math.pi / 2.0),
                )
                return self._hold_step(x, y, z, cfg)

        e_int = 0.0
        if cfg.ilos_ki > 0.0:
            if self._xy_enable and self._captured:
                self._z_ilos = update_ilos_integrator(
                    self._z_ilos, e_y, dt, cfg.lookahead, cfg.ilos_ki, cfg.ilos_int_limit
                )
            e_int = cfg.ilos_ki * self._z_ilos

        chi_tangent = theta + d * math.pi / 2.0
        psi_d = wrap_to_pi(chi_tangent - math.atan2(e_y + e_int, max(1e-3, cfg.lookahead)))
        self._psi_hold = psi_d

        yaw_err = None if yaw is None else wrap_to_pi(psi_d - yaw)
        u_d = 0.0
        if self._xy_enable:
            u_d = surge_for_turn(
                min(cfg.u_cruise, u_cap),
                min(cfg.u_min, u_cap),
                yaw_err,
                1.0e9,  # no corner: the circle never ends
                math.radians(cfg.turn_slow_deg),
                math.radians(cfg.turn_stop_deg),
                1.0,
                corner_weight=0.0,
            )

        yaw_err_deg = 0.0 if yaw_err is None else math.degrees(abs(yaw_err))
        laps_txt = f"{self.laps_done:.2f}/{cfg.laps:g}" if cfg.laps > 0.0 else f"{self.laps_done:.2f}/inf"
        phase = "circling" if self._captured else ("capturing" if self._xy_enable else "diving")
        status = (
            f"{self._label}: {phase} lap={laps_txt} r_err={r_out:+.2f}m "
            f"xy_en={int(self._xy_enable)} u={u_d:.2f} yaw_err={yaw_err_deg:.0f}deg "
            f"z={z:.2f}m z_d={cfg.depth:.2f}m"
        )
        return GuidanceStep3d(
            speed_ref=(float(u_d), 0.0, float(psi_d)),
            pose_ref=None,
            depth_ref=(float(cfg.depth), 0.0, 0.0, float(psi_d)),
            xy_enable=bool(self._xy_enable),
            status=status,
        )


class CircleManeuver3d(Node):
    """ROS node: odometry in, speed/pose + depth references out (10 Hz)."""

    def __init__(self) -> None:
        super().__init__("circle_mission_3d")
        d = CircleParams()
        self.declare_parameter("odom_topic", "navigation/odometry")
        self.declare_parameter("reference_topic", "/guidance/reference")
        self.declare_parameter("pose_reference_topic", "/guidance/pose_reference")
        self.declare_parameter("depth_reference_topic", "/guidance/depth_reference")
        self.declare_parameter("xy_enable_topic", "/guidance/xy_enable")
        self.declare_parameter("status_topic", "/mission/status")
        # dynamic_typing: "-p laps:=2" (integer) must be accepted like "laps:=2.0".
        loose = ParameterDescriptor(dynamic_typing=True)
        for name in CircleParams.__dataclass_fields__:
            self.declare_parameter(name, float(getattr(d, name)), loose)

        p = self.get_parameter
        self._cfg = self._read_params()
        self._tracker = CircleTracker3d()
        self._valid = self._validate(self._cfg)
        self._x: Optional[float] = None
        self._y: Optional[float] = None
        self._z: Optional[float] = None
        self._yaw: Optional[float] = None
        self._last_t = self.get_clock().now()

        self._ref_pub = self.create_publisher(Float64MultiArray, str(p("reference_topic").value), 10)
        self._pose_pub = self.create_publisher(Float64MultiArray, str(p("pose_reference_topic").value), 10)
        self._depth_pub = self.create_publisher(Float64MultiArray, str(p("depth_reference_topic").value), 10)
        self._xy_enable_pub = self.create_publisher(Bool, str(p("xy_enable_topic").value), 10)
        self._status_pub = self.create_publisher(String, str(p("status_topic").value), 10)
        self.create_subscription(Odometry, str(p("odom_topic").value), self._on_odom, 10)
        self.create_timer(0.1, self._on_timer)

        c = self._cfg
        self.get_logger().info(
            f"circle_mission_3d ready - centre=({c.center_x:.2f}, {c.center_y:.2f}) "
            f"R={c.radius:.2f}m depth={c.depth:.2f}m "
            f"{'clockwise' if c.direction >= 0 else 'counter-clockwise'} laps={c.laps:g}"
        )

    def _read_params(self) -> CircleParams:
        p = self.get_parameter
        return CircleParams(**{n: float(p(n).value) for n in CircleParams.__dataclass_fields__})

    def _validate(self, c: CircleParams) -> bool:
        errs = []
        if c.radius < MIN_RADIUS:
            errs.append(f"radius {c.radius:.2f} m is below the {MIN_RADIUS:.2f} m minimum")
        if c.depth < 0.0:
            errs.append("depth must be >= 0 (m, positive down)")
        if c.laps < 0.0:
            errs.append("laps must be >= 0 (0 = until stopped)")
        for e in errs:
            self.get_logger().error(f"circle_mission_3d: {e} - mission will not move")
        return not errs

    def _on_odom(self, msg: Odometry) -> None:
        self._x = float(msg.pose.pose.position.x)
        self._y = float(msg.pose.pose.position.y)
        self._z = float(msg.pose.pose.position.z)
        q = msg.pose.pose.orientation
        self._yaw = yaw_from_quat(q.x, q.y, q.z, q.w)

    def _publish_status(self, text: str) -> None:
        m = String()
        m.data = text
        self._status_pub.publish(m)

    def _on_timer(self) -> None:
        if self._x is None or self._y is None or self._z is None:
            return
        if not self._valid:
            self._publish_status("circle_3d: invalid parameters (see log) - not moving")
            return
        now = self.get_clock().now()
        dt = (now - self._last_t).nanoseconds * 1e-9
        self._last_t = now
        if dt <= 0.0 or dt > 0.5:
            dt = 0.1

        out = self._tracker.step(self._x, self._y, self._z, self._yaw, dt, self._cfg)

        depth = Float64MultiArray()
        depth.data = list(out.depth_ref)
        self._depth_pub.publish(depth)
        en = Bool()
        en.data = bool(out.xy_enable)
        self._xy_enable_pub.publish(en)
        if out.pose_ref is not None:
            pose = Float64MultiArray()
            pose.data = list(out.pose_ref)
            self._pose_pub.publish(pose)
        if out.speed_ref is not None:
            ref = Float64MultiArray()
            ref.data = list(out.speed_ref)
            self._ref_pub.publish(ref)
        self._publish_status(out.status)


def main(args=None) -> None:
    import rclpy

    rclpy.init(args=args)
    node = CircleManeuver3d()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
