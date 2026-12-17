"""Shared 3D LOS / ILOS point tracking for auv_3d_pid_control.

Same guidance as 2D point tracking in the horizontal plane, depth as a target:
  while tracking:  /guidance/reference       [u_d, 0, psi_d]   (controller speed mode)
                   /guidance/depth_reference [z_d, phi_d, theta_d, psi_d] (z_d along the leg)
  after last WP:   /guidance/pose_reference  [x_f, y_f, z_f, phi_f, theta_f, psi_f] (pose mode =
                   station keeping on the final waypoint). Once hold mode starts, the
                   mission keeps that pose for a fixed final_hold_s (default 30 s), then finishes.
  always:          /guidance/xy_enable — false until |z - z_d| <= depth_gate (as SK)
Roll/pitch are level (0) unless the waypoints carry them: the leg toward waypoint k holds
that waypoint's roll/pitch. Along the path yaw follows LOS/ILOS. A waypoint that has a yaw
is an exact pose: the vehicle brakes to it, holds (x, y, z, roll, pitch, yaw) until settled
(or pose_timeout_s), then continues. Depth is closed by the controller's heave loop.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import List, Optional, Sequence, Tuple

MAX_GLIDE_HEAVE_SPEED = 0.12  # comfortable vertical speed (m/s) for continuous 3D glides
SHARP_CORNER_RAD = math.radians(60.0)


def normalize_waypoints(
    xs: List[float], ys: List[float], zs: List[float]
) -> List[Tuple[float, float, float]]:
    n = min(len(xs), len(ys), len(zs))
    return [(float(xs[i]), float(ys[i]), float(zs[i])) for i in range(n)]


# (roll_rad, pitch_rad, yaw_rad); yaw None = keep the LOS path heading.
Attitude = Tuple[float, float, Optional[float]]


def normalize_attitudes(
    rolls_deg: Sequence[float],
    pitches_deg: Sequence[float],
    yaws_deg: Sequence[float],
    n: int,
) -> List[Attitude]:
    """Per-waypoint attitude in radians. Missing roll/pitch -> 0; missing yaw -> None."""
    out: List[Attitude] = []
    for i in range(n):
        roll = math.radians(float(rolls_deg[i])) if i < len(rolls_deg) else 0.0
        pitch = math.radians(float(pitches_deg[i])) if i < len(pitches_deg) else 0.0
        yaw = wrap_to_pi(math.radians(float(yaws_deg[i]))) if i < len(yaws_deg) else None
        out.append((roll, pitch, yaw))
    return out


def wrap_to_pi(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_from_quat(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def roll_pitch_from_quat(x: float, y: float, z: float, w: float) -> Tuple[float, float]:
    """Same roll/pitch convention as auv_3d_pid_control (ZYX Euler from the quaternion)."""
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    sinp = 2.0 * (w * y - z * x)
    pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)
    return roll, pitch


def corner_turn_weight(waypoints: List[Tuple[float, float, float]], idx: int) -> float:
    """0.0 for collinear fly-through, 1.0 for >=60 deg turns, vertical legs, or final WP."""
    i1 = idx + 1
    if i1 >= len(waypoints) - 1:
        return 1.0
    x0, y0, _ = waypoints[idx]
    x1, y1, z1 = waypoints[i1]
    if math.hypot(x1 - x0, y1 - y0) < 1e-3:
        return 1.0
    chi0 = math.atan2(y1 - y0, x1 - x0)
    for k in range(i1 + 1, len(waypoints)):
        x2, y2, z2 = waypoints[k]
        len1 = math.hypot(x2 - x1, y2 - y1)
        if len1 >= 1e-3:
            chi1 = math.atan2(y2 - y1, x2 - x1)
            return float(min(1.0, abs(wrap_to_pi(chi1 - chi0)) / SHARP_CORNER_RAD))
        if abs(z2 - z1) >= 1e-3:
            return 1.0  # pure vertical leg next: come to a horizontal stop
    return 1.0


def surge_for_turn(
    u_cruise: float,
    u_min: float,
    yaw_err: Optional[float],
    remain: float,
    turn_slow: float,
    turn_stop: float,
    corner_dist: float,
    corner_weight: float = 1.0,
) -> float:
    """Scale surge down for large heading error (rad) and upcoming corner angle.

    Mission owns desired cruise/turn speeds; controller owns the hard max_surge_speed cap.
    """
    corner_dist = max(0.1, corner_dist)
    w = max(0.0, min(1.0, corner_weight))
    scale = 1.0
    if yaw_err is not None:
        err = abs(yaw_err)
        if err >= turn_stop:
            scale = 0.0
        elif err > turn_slow:
            scale = 1.0 - (err - turn_slow) / max(1e-6, turn_stop - turn_slow)

    if remain < corner_dist and w > 0.0:
        approach = max(0.0, remain / corner_dist)
        scale *= 1.0 - w * (1.0 - approach)

    u = max(0.0, u_cruise) * scale
    if scale >= 0.5:
        u = max(min(u_min, u_cruise), u)
    return float(max(0.0, u))


def segment_depth_target(
    z0: float,
    z1: float,
    e_x: float,
    seg_len: float,
    switch_margin: float,
    depth_gate: float,
) -> float:
    """Project onto the 3D segment with a bounded vertical lead (<= 0.4 * depth_gate)."""
    dz = z1 - z0
    if seg_len < 1e-6 or abs(dz) < 1e-6:
        return float(z1)
    s_proj = max(0.0, min(1.0, e_x / seg_len))
    ds_lead = min(max(0.0, switch_margin) / seg_len, 0.4 * max(0.0, depth_gate) / abs(dz))
    s = min(1.0, s_proj + ds_lead)
    return float(z0 + s * dz)


def update_ilos_integrator(
    z_ilos: float,
    e_y: float,
    dt: float,
    lookahead: float,
    ilos_ki: float,
    ilos_int_limit: float,
) -> float:
    """Lekkas-Fossen anti-windup ILOS update: damps windup when |e_y| >> lookahead."""
    delta = max(1e-3, float(lookahead))
    d2 = delta * delta
    coupled = e_y + float(ilos_ki) * z_ilos
    z_dot = (d2 / (d2 + coupled * coupled)) * e_y
    lim = max(0.0, float(ilos_int_limit))
    return float(max(-lim, min(lim, z_ilos + z_dot * dt)))


@dataclass
class GuidanceParams3d:
    acceptance_radius: float = 0.60
    switch_alongtrack_margin: float = 0.40
    u_cruise: float = 0.18
    u_min: float = 0.04
    glide_heave_speed: float = MAX_GLIDE_HEAVE_SPEED
    lookahead: float = 1.40
    turn_slow_deg: float = 25.0
    turn_stop_deg: float = 55.0
    corner_slow_dist: float = 1.5
    ilos_ki: float = 0.05
    ilos_int_limit: float = 2.0
    depth_gate: float = 0.20
    depth_lost_gate: float = 0.45
    # Exact-pose waypoints (those with a yaw): hold the full pose until it has stayed within
    # tolerance for pose_settle_s, or give up after pose_timeout_s and continue.
    pose_xy_tol: float = 0.20
    pose_att_tol_deg: float = 5.0
    pose_settle_s: float = 1.0
    pose_timeout_s: float = 30.0
    # After the final waypoint is being held, stay there this long, then finish.
    final_hold_s: float = 30.0


@dataclass
class GuidanceStep3d:
    speed_ref: Optional[Tuple[float, float, float]]  # (u_d, 0.0, psi_d) in speed mode
    pose_ref: Optional[Tuple[float, float, float, float, float, float]]  # [x,y,z,0,0,psi]
    depth_ref: Tuple[float, float, float, float]  # [z_d, 0, 0, psi_d]
    xy_enable: bool
    status: str


class PointTracker3d:
    """Pure-Python 3D LOS / ILOS state machine wrapped by PointTracking3d ROS node."""

    def __init__(
        self,
        waypoints: List[Tuple[float, float, float]],
        *,
        label: str = "point_tracking_3d",
        integral: bool = False,
        attitudes: Optional[List[Attitude]] = None,
    ) -> None:
        self._label = label
        self._integral = integral
        self._waypoints = list(waypoints)
        self._user_wp_count = len(self._waypoints)
        n_wp = len(self._waypoints)
        # Kept index-aligned with self._waypoints (including the lead-in waypoint).
        self._attitudes: List[Attitude] = (
            list(attitudes or []) + [(0.0, 0.0, None)] * n_wp
        )[:n_wp]
        self._has_lead_in = False
        self._started = False
        self._idx = 0
        self._done = len(self._waypoints) < 2
        self._psi_hold: Optional[float] = None
        self._z_ilos = 0.0
        self._xy_enable = False
        self._awaiting_leg_depth = False
        self._settled_idx = -1  # highest exact-pose waypoint already settled
        self._settle_t = 0.0
        self._arrive_elapsed = 0.0
        self._final_hold_t = 0.0
        self._final_hold_started = False
        self._finished = False
        self._depth_speed_scale = 0.0

    @property
    def waypoints(self) -> List[Tuple[float, float, float]]:
        return self._waypoints

    @property
    def leg_index(self) -> int:
        return self._idx

    @property
    def done(self) -> bool:
        return self._done

    @property
    def finished(self) -> bool:
        return self._finished

    def _leg_roll_pitch(self, i1: int) -> Tuple[float, float]:
        """Roll/pitch held while heading to waypoint i1."""
        roll, pitch, _ = self._attitudes[min(i1, len(self._attitudes) - 1)]
        return roll, pitch

    def _exact_at(self, k: int) -> bool:
        """Waypoints with a yaw are reached as an exact pose (stop, settle, then continue)."""
        return self._attitudes[min(k, len(self._attitudes) - 1)][2] is not None

    def _arrive(
        self,
        k: int,
        x: float,
        y: float,
        z: float,
        yaw: Optional[float],
        roll_m: Optional[float],
        pitch_m: Optional[float],
        dt: float,
        cfg: GuidanceParams3d,
    ) -> Optional[GuidanceStep3d]:
        """Hold the exact pose of waypoint k. Returns None once settled (or timed out)."""
        xk, yk, zk = self._waypoints[k]
        roll_k, pitch_k, yaw_k = self._attitudes[k]
        tol = math.radians(cfg.pose_att_tol_deg)
        dist_xy = math.hypot(xk - x, yk - y)
        ez = abs(z - zk)
        yaw_err = None if (yaw is None or yaw_k is None) else abs(wrap_to_pi(yaw_k - yaw))
        roll_err = None if roll_m is None else abs(wrap_to_pi(roll_k - roll_m))
        pitch_err = None if pitch_m is None else abs(wrap_to_pi(pitch_k - pitch_m))
        within = (
            dist_xy <= cfg.pose_xy_tol
            and ez <= cfg.depth_gate
            and all(e is None or e <= tol for e in (yaw_err, roll_err, pitch_err))
        )
        step_dt = max(0.0, dt)
        self._arrive_elapsed += step_dt
        self._settle_t = self._settle_t + step_dt if within else 0.0
        timed_out = self._arrive_elapsed >= cfg.pose_timeout_s
        if self._settle_t >= cfg.pose_settle_s or timed_out:
            self._settle_t = 0.0
            self._arrive_elapsed = 0.0
            return None
        user_n = k if self._has_lead_in else k + 1
        yaw_deg = 0.0 if yaw_err is None else math.degrees(yaw_err)
        status = (
            f"{self._label}: reaching P{user_n}/{self._user_wp_count} pose "
            f"dist={dist_xy:.2f}m ez={ez:.2f}m yaw_err={yaw_deg:.0f}deg "
            f"settle={self._settle_t:.1f}/{cfg.pose_settle_s:.1f}s"
        )
        return self._pose_step(
            x, y, z, yaw, xk, yk, zk, cfg, status, roll_k, pitch_k, psi=yaw_k
        )

    def _update_xy_enable(self, z: float, z_d: float, cfg: GuidanceParams3d) -> None:
        ez = abs(z - z_d)
        if not self._xy_enable:
            if ez <= cfg.depth_gate:
                self._xy_enable = True
        elif ez > cfg.depth_lost_gate:
            self._xy_enable = False

    def _depth_surge_scale(self, z: float, z_d: float, dt: float, cfg: GuidanceParams3d) -> float:
        """Slow surge as depth error leaves the gate. Stop only when depth is lost.

        Surge itself disturbs heave, so the leg must not keep full cruise while
        depth is off. The slowdown is continuous, and speed comes back over
        about 2 s after depth re-enters the gate.
        """
        if not self._xy_enable:
            self._depth_speed_scale = 0.0
            return 0.0
        ez = abs(z - z_d)
        gate = max(float(cfg.depth_gate), 1e-3)
        lost = max(float(cfg.depth_lost_gate), gate + 1e-3)
        if ez <= gate:
            target = 1.0
        elif ez >= lost:
            target = 0.0
        else:
            target = (lost - ez) / (lost - gate)
        # First arming, already inside the depth gate, starts at the commanded speed.
        if self._depth_speed_scale <= 0.0 and target >= 1.0:
            self._depth_speed_scale = 1.0
        elif target <= self._depth_speed_scale:
            self._depth_speed_scale = target
        else:
            rise = max(0.0, dt) / 2.0
            self._depth_speed_scale = min(target, self._depth_speed_scale + rise)
        return float(self._depth_speed_scale)

    def _pose_step(
        self,
        x: float,
        y: float,
        z: float,
        yaw: Optional[float],
        tx: float,
        ty: float,
        tz: float,
        cfg: GuidanceParams3d,
        status: str,
        roll: float = 0.0,
        pitch: float = 0.0,
        psi: Optional[float] = None,
    ) -> GuidanceStep3d:
        if self._psi_hold is None:
            self._psi_hold = yaw if yaw is not None else 0.0
        self._update_xy_enable(z, tz, cfg)
        psi = float(self._psi_hold) if psi is None else float(psi)
        return GuidanceStep3d(
            speed_ref=None,
            pose_ref=(float(tx), float(ty), float(tz), float(roll), float(pitch), psi),
            depth_ref=(float(tz), float(roll), float(pitch), psi),
            xy_enable=bool(self._xy_enable),
            status=status,
        )

    def _hold_final(
        self,
        x: float,
        y: float,
        z: float,
        yaw: Optional[float],
        dt: float,
        cfg: GuidanceParams3d,
        roll: Optional[float] = None,
        pitch: Optional[float] = None,
    ) -> GuidanceStep3d:
        xf, yf, zf = self._waypoints[-1]
        roll_f, pitch_f, yaw_f = self._attitudes[-1]
        dist = math.sqrt((xf - x) ** 2 + (yf - y) ** 2 + (zf - z) ** 2)
        # Hold mode starts after the final waypoint is reached. Keep that pose
        # for the full final_hold_s even if the vehicle briefly leaves the gate.
        if not self._final_hold_started:
            self._final_hold_started = True
        self._final_hold_t += max(0.0, dt)
        if self._final_hold_t >= max(0.0, cfg.final_hold_s):
            self._finished = True
        if self._finished:
            state = "finished"
        else:
            state = (
                f"completed (holding final waypoint) "
                f"hold={self._final_hold_t:.1f}/{cfg.final_hold_s:.1f}s"
            )
        # Update _xy_enable before formatting status so xy_en matches published value.
        if self._psi_hold is None:
            self._psi_hold = yaw if yaw is not None else 0.0
        self._update_xy_enable(z, zf, cfg)
        status = f"{self._label}: {state} dist={dist:.2f}m xy_en={int(self._xy_enable)}"
        # Final waypoint's yaw (if given) is held at the end; otherwise keep the path heading.
        psi = float(self._psi_hold) if yaw_f is None else float(yaw_f)
        return GuidanceStep3d(
            speed_ref=None,
            pose_ref=(float(xf), float(yf), float(zf), float(roll_f), float(pitch_f), psi),
            depth_ref=(float(zf), float(roll_f), float(pitch_f), psi),
            xy_enable=bool(self._xy_enable),
            status=status,
        )

    def _leg_label(self, i0: int) -> str:
        if self._has_lead_in:
            if i0 == 0:
                return f"lead->1/{self._user_wp_count}"
            return f"leg={i0}->{i0 + 1}/{self._user_wp_count}"
        return f"leg={i0 + 1}->{i0 + 2}/{self._user_wp_count}"

    def _advance(self) -> None:
        self._idx += 1
        self._z_ilos *= 0.5
        self._awaiting_leg_depth = False
        if self._idx >= len(self._waypoints) - 1:
            self._done = True

    def step(
        self,
        x: float,
        y: float,
        z: float,
        yaw: Optional[float],
        dt: float,
        cfg: GuidanceParams3d,
        roll: Optional[float] = None,
        pitch: Optional[float] = None,
    ) -> Optional[GuidanceStep3d]:
        if not self._waypoints:
            return None

        if not self._started:
            self._started = True
            if not self._done:
                x0, y0, z0 = self._waypoints[0]
                if math.hypot(x0 - x, y0 - y) > cfg.acceptance_radius:
                    self._waypoints.insert(0, (float(x), float(y), float(z0)))
                    self._attitudes.insert(0, self._attitudes[0])
                    self._has_lead_in = True
                    self._settled_idx = 0  # the lead-in start is the vehicle, not a target pose

        # Loop (bounded by waypoint count) so advancing a leg emits a fresh command this tick.
        for _ in range(len(self._waypoints) + 1):
            if self._done or self._idx + 1 >= len(self._waypoints):
                self._done = True
                return self._hold_final(x, y, z, yaw, dt, cfg, roll, pitch)

            i0 = self._idx
            i1 = i0 + 1
            # Starting at an exact-pose waypoint: settle its pose before leaving it.
            if self._exact_at(i0) and self._settled_idx < i0:
                held = self._arrive(i0, x, y, z, yaw, roll, pitch, dt, cfg)
                if held is not None:
                    return held
                self._settled_idx = i0
            x0, y0, z0 = self._waypoints[i0]
            x1, y1, z1 = self._waypoints[i1]
            seg_dx, seg_dy = x1 - x0, y1 - y0
            seg_len = math.hypot(seg_dx, seg_dy)
            dist_end = math.sqrt((x1 - x) ** 2 + (y1 - y) ** 2 + (z1 - z) ** 2)

            if seg_len < 1e-3:
                if self._exact_at(i1):
                    # Same XY, new pose (depth/attitude change on the spot).
                    held = self._arrive(i1, x, y, z, yaw, roll, pitch, dt, cfg)
                    if held is None:
                        self._settled_idx = i1
                        self._advance()
                        continue
                    return held
                # Pure depth change: hold the waypoint XY and dive/rise on the spot.
                if abs(z1 - z0) < 1e-3 or dist_end <= cfg.acceptance_radius:
                    self._advance()
                    continue
                self._update_xy_enable(z, z1, cfg)
                status = (
                    f"{self._label}: {self._leg_label(i0)} "
                    f"vertical z={z:.2f}m z_d={z1:.2f}m xy_en={int(self._xy_enable)}"
                )
                return self._pose_step(x, y, z, yaw, x1, y1, z1, cfg, status, *self._leg_roll_pitch(i1))

            tx, ty = seg_dx / seg_len, seg_dy / seg_len
            rx, ry = x - x0, y - y0
            e_x = tx * rx + ty * ry
            e_y = -ty * rx + tx * ry
            remain = seg_len - e_x
            chi_path = math.atan2(seg_dy, seg_dx)

            if self._awaiting_leg_depth or e_x >= seg_len - cfg.switch_alongtrack_margin:
                if self._exact_at(i1):
                    # Latch so drifting back along the leg cannot resume speed mode mid-settle.
                    self._awaiting_leg_depth = True
                    self._psi_hold = chi_path
                    held = self._arrive(i1, x, y, z, yaw, roll, pitch, dt, cfg)
                    if held is None:
                        self._settled_idx = i1
                        self._advance()
                        continue
                    return held
                if abs(z - z1) <= cfg.depth_gate:
                    self._advance()
                    continue
                self._awaiting_leg_depth = True
                self._psi_hold = chi_path
                self._update_xy_enable(z, z1, cfg)
                status = (
                    f"{self._label}: {self._leg_label(i0)} "
                    f"depth_catchup z={z:.2f}m z_d={z1:.2f}m xy_en={int(self._xy_enable)}"
                )
                return self._pose_step(x, y, z, yaw, x1, y1, z1, cfg, status, *self._leg_roll_pitch(i1))

            e_int = 0.0
            if self._integral and self._xy_enable:
                self._z_ilos = update_ilos_integrator(
                    self._z_ilos,
                    e_y,
                    dt,
                    cfg.lookahead,
                    cfg.ilos_ki,
                    cfg.ilos_int_limit,
                )
            if self._integral:
                e_int = cfg.ilos_ki * self._z_ilos

            psi_d = chi_path - math.atan2(e_y + e_int, max(1e-3, cfg.lookahead))
            self._psi_hold = psi_d

            z_d = segment_depth_target(
                z0, z1, e_x, seg_len, cfg.switch_alongtrack_margin, cfg.depth_gate
            )
            self._update_xy_enable(z, z_d, cfg)

            yaw_err = None if yaw is None else wrap_to_pi(psi_d - yaw)
            leg_roll, leg_pitch = self._leg_roll_pitch(i1)
            u_d = 0.0
            if self._xy_enable:
                u_d = surge_for_turn(
                    cfg.u_cruise,
                    cfg.u_min,
                    yaw_err,
                    remain,
                    math.radians(cfg.turn_slow_deg),
                    math.radians(cfg.turn_stop_deg),
                    cfg.corner_slow_dist,
                    # Exact-pose waypoints are stopped at, so always brake toward them.
                    corner_weight=1.0
                    if self._exact_at(i1)
                    else corner_turn_weight(self._waypoints, i0),
                )
                dz_leg = abs(z1 - z0)
                if dz_leg > 1e-6:
                    glide_vz = max(0.01, float(cfg.glide_heave_speed))
                    u_d = min(u_d, glide_vz * seg_len / dz_leg)
                u_d *= self._depth_surge_scale(z, z_d, dt, cfg)

            yaw_err_deg = 0.0 if yaw_err is None else math.degrees(abs(yaw_err))
            status = (
                f"{self._label}: {self._leg_label(i0)} "
                f"xy_en={int(self._xy_enable)} cross={e_y:.2f}m u={u_d:.2f} "
                f"yaw_err={yaw_err_deg:.0f}deg z={z:.2f}m z_d={z_d:.2f}m"
            )
            return GuidanceStep3d(
                speed_ref=(float(u_d), 0.0, float(psi_d)),
                pose_ref=None,
                depth_ref=(float(z_d), float(leg_roll), float(leg_pitch), float(psi_d)),
                xy_enable=bool(self._xy_enable),
                status=status,
            )

        return self._hold_final(x, y, z, yaw, dt, cfg, roll, pitch)


try:
    import rclpy
    from nav_msgs.msg import Odometry
    from rcl_interfaces.msg import ParameterDescriptor
    from rclpy.node import Node
    from std_msgs.msg import Bool, Float64MultiArray, String
except ImportError:  # Allows unit-testing PointTracker3d without a sourced ROS workspace.
    rclpy = None  # type: ignore[assignment]
    Odometry = None  # type: ignore[assignment,misc]
    ParameterDescriptor = None  # type: ignore[assignment,misc]
    Node = object  # type: ignore[assignment,misc]
    Bool = Float64MultiArray = String = None  # type: ignore[assignment,misc]


class PointTracking3d(Node):
    """LOS (integral=False) or ILOS (integral=True) 3D path following."""

    def __init__(self, node_name: str, label: str, integral: bool) -> None:
        super().__init__(node_name)
        self._integral = integral

        self.declare_parameter("odom_topic", "navigation/odometry")
        self.declare_parameter("reference_topic", "/guidance/reference")
        self.declare_parameter("pose_reference_topic", "/guidance/pose_reference")
        self.declare_parameter("depth_reference_topic", "/guidance/depth_reference")
        self.declare_parameter("xy_enable_topic", "/guidance/xy_enable")
        self.declare_parameter("status_topic", "/mission/status")

        self.declare_parameter("waypoints_x", [0.0, 1.0, 1.0, 0.0])
        self.declare_parameter("waypoints_y", [0.0, 0.0, 1.0, 1.0])
        self.declare_parameter("waypoints_z", [0.0, 0.2, 0.2, 0.0])
        # Optional per-waypoint attitude in degrees (empty = level, yaw follows the path).
        loose = ParameterDescriptor(dynamic_typing=True)
        self.declare_parameter("waypoints_roll", [], loose)
        self.declare_parameter("waypoints_pitch", [], loose)
        self.declare_parameter("waypoints_yaw", [], loose)

        self.declare_parameter("acceptance_radius", 0.60)
        self.declare_parameter("switch_alongtrack_margin", 0.40)
        self.declare_parameter("u_cruise", 0.18)
        self.declare_parameter("u_min", 0.04)
        self.declare_parameter("glide_heave_speed", MAX_GLIDE_HEAVE_SPEED)
        self.declare_parameter("lookahead", 1.40)
        self.declare_parameter("turn_slow_deg", 25.0)
        self.declare_parameter("turn_stop_deg", 55.0)
        self.declare_parameter("corner_slow_dist", 1.5)
        if integral:
            self.declare_parameter("ilos_ki", 0.05)
            self.declare_parameter("ilos_int_limit", 2.0)
        self.declare_parameter("depth_gate", 0.20)
        self.declare_parameter("depth_lost_gate", 0.45)
        # Exact-pose waypoints (those with a yaw): tolerances to call the pose reached.
        self.declare_parameter("pose_xy_tol", 0.20)
        self.declare_parameter("pose_att_tol_deg", 5.0)
        self.declare_parameter("pose_settle_s", 1.0)
        self.declare_parameter("pose_timeout_s", 30.0)
        self.declare_parameter("final_hold_s", 30.0)

        p = self.get_parameter
        waypoints = normalize_waypoints(
            list(p("waypoints_x").value),
            list(p("waypoints_y").value),
            list(p("waypoints_z").value),
        )
        attitudes = normalize_attitudes(
            list(p("waypoints_roll").value),
            list(p("waypoints_pitch").value),
            list(p("waypoints_yaw").value),
            len(waypoints),
        )
        self._tracker = PointTracker3d(
            waypoints, label=label, integral=integral, attitudes=attitudes
        )
        self._x: Optional[float] = None
        self._y: Optional[float] = None
        self._z: Optional[float] = None
        self._yaw: Optional[float] = None
        self._roll: Optional[float] = None
        self._pitch: Optional[float] = None
        self._last_t = self.get_clock().now()

        self._ref_pub = self.create_publisher(Float64MultiArray, str(p("reference_topic").value), 10)
        self._pose_pub = self.create_publisher(Float64MultiArray, str(p("pose_reference_topic").value), 10)
        self._depth_pub = self.create_publisher(Float64MultiArray, str(p("depth_reference_topic").value), 10)
        self._xy_enable_pub = self.create_publisher(Bool, str(p("xy_enable_topic").value), 10)
        self._status_pub = self.create_publisher(String, str(p("status_topic").value), 10)
        self.create_subscription(Odometry, str(p("odom_topic").value), self._on_odom, 10)
        self.create_timer(0.1, self._on_timer)

        self.get_logger().info(
            f"{node_name} ready — {len(waypoints)} waypoints; speed/heading + depth "
            "target for auv_3d_pid_control"
        )

    def _on_odom(self, msg: Odometry) -> None:
        self._x = float(msg.pose.pose.position.x)
        self._y = float(msg.pose.pose.position.y)
        self._z = float(msg.pose.pose.position.z)
        q = msg.pose.pose.orientation
        self._yaw = yaw_from_quat(q.x, q.y, q.z, q.w)
        self._roll, self._pitch = roll_pitch_from_quat(q.x, q.y, q.z, q.w)

    def _params(self) -> GuidanceParams3d:
        p = self.get_parameter
        return GuidanceParams3d(
            acceptance_radius=float(p("acceptance_radius").value),
            switch_alongtrack_margin=float(p("switch_alongtrack_margin").value),
            u_cruise=float(p("u_cruise").value),
            u_min=float(p("u_min").value),
            glide_heave_speed=float(p("glide_heave_speed").value),
            lookahead=float(p("lookahead").value),
            turn_slow_deg=float(p("turn_slow_deg").value),
            turn_stop_deg=float(p("turn_stop_deg").value),
            corner_slow_dist=float(p("corner_slow_dist").value),
            ilos_ki=float(p("ilos_ki").value) if self._integral else 0.0,
            ilos_int_limit=float(p("ilos_int_limit").value) if self._integral else 0.0,
            depth_gate=float(p("depth_gate").value),
            depth_lost_gate=float(p("depth_lost_gate").value),
            pose_xy_tol=float(p("pose_xy_tol").value),
            pose_att_tol_deg=float(p("pose_att_tol_deg").value),
            pose_settle_s=float(p("pose_settle_s").value),
            pose_timeout_s=float(p("pose_timeout_s").value),
            final_hold_s=float(p("final_hold_s").value),
        )

    def _on_timer(self) -> None:
        if self._x is None or self._y is None or self._z is None:
            return
        now = self.get_clock().now()
        dt = (now - self._last_t).nanoseconds * 1e-9
        self._last_t = now
        if dt <= 0.0 or dt > 0.5:
            dt = 0.1

        out = self._tracker.step(
            self._x,
            self._y,
            self._z,
            self._yaw,
            dt,
            self._params(),
            roll=self._roll,
            pitch=self._pitch,
        )
        if out is None:
            return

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

        status = String()
        status.data = out.status
        self._status_pub.publish(status)
        if self._tracker.finished:
            self.get_logger().info(f"{out.status}; mission finished")
            if rclpy is not None and rclpy.ok():
                rclpy.shutdown()
