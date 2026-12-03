"""Coordinated vertical cascade: depth outer loop + attitude/heave inner wrench."""

from __future__ import annotations

from dataclasses import dataclass, field


@dataclass
class PidGains:
    kp: float = 0.0
    ki: float = 0.0
    kd: float = 0.0
    i_limit: float = 1.0


@dataclass
class PidState:
    i: float = 0.0
    prev_e: float = 0.0


def wrap_pi(a: float) -> float:
    import math

    return math.atan2(math.sin(a), math.cos(a))


def pid_step(g: PidGains, st: PidState, e: float, de_fb: float, dt: float) -> float:
    st.i += e * dt
    st.i = max(-g.i_limit, min(g.i_limit, st.i))
    de = (e - st.prev_e) / dt if dt > 1e-6 else 0.0
    st.prev_e = e
    # Derivative on error + light rate feedback damping
    return g.kp * e + g.ki * st.i + g.kd * de - 0.2 * g.kd * de_fb


@dataclass
class VerticalCascade:
    """
    Outer: z_d → w_d (heave rate command)
    Inner: track w, φ, θ → generalized wrench [Fz, Mx, My]

    Depth and attitude stay coordinated: optional heave derate with tilt.
    """

    depth: PidGains = field(default_factory=lambda: PidGains(0.6, 0.02, 0.05, 0.5))
    heave: PidGains = field(default_factory=lambda: PidGains(0.8, 0.05, 0.08, 0.8))
    roll: PidGains = field(default_factory=lambda: PidGains(1.2, 0.02, 0.45, 0.5))
    pitch: PidGains = field(default_factory=lambda: PidGains(1.2, 0.02, 0.5, 0.5))

    max_w: float = 0.12
    max_Fz: float = 400.0
    max_Mx: float = 300.0
    max_My: float = 300.0
    tilt_derate_start_deg: float = 8.0
    tilt_derate_full_deg: float = 18.0

    _st_depth: PidState = field(default_factory=PidState)
    _st_heave: PidState = field(default_factory=PidState)
    _st_roll: PidState = field(default_factory=PidState)
    _st_pitch: PidState = field(default_factory=PidState)

    def reset(self) -> None:
        self._st_depth = PidState()
        self._st_heave = PidState()
        self._st_roll = PidState()
        self._st_pitch = PidState()

    def _tilt_scale(self, roll: float, pitch: float) -> float:
        import math

        tilt_deg = math.degrees(math.hypot(roll, pitch))
        a = float(self.tilt_derate_start_deg)
        b = float(self.tilt_derate_full_deg)
        if tilt_deg <= a:
            return 1.0
        if tilt_deg >= b:
            return 0.0
        return 1.0 - (tilt_deg - a) / max(1e-6, b - a)

    def step(
        self,
        *,
        z: float,
        z_d: float,
        w: float,
        roll: float,
        pitch: float,
        p: float,
        q: float,
        roll_d: float = 0.0,
        pitch_d: float = 0.0,
        dt: float,
        use_external_w_d: float | None = None,
    ) -> tuple[float, float, float, float]:
        """
        Returns (Fz, Mx, My, w_d).
        If use_external_w_d is set, skip outer depth loop (mission already commands w).
        """
        if use_external_w_d is not None:
            w_d = float(use_external_w_d)
        else:
            ez = float(z_d) - float(z)
            w_d = pid_step(self.depth, self._st_depth, ez, 0.0, dt)
            w_d = max(-self.max_w, min(self.max_w, w_d))

        ew = w_d - float(w)
        Fz = pid_step(self.heave, self._st_heave, ew, 0.0, dt)
        # NED depth positive down: positive w_d (dive) needs net DOWN force.
        # Mixer Fz>0 is UP ⇒ flip heave force sign here.
        Fz = -Fz
        Fz *= self._tilt_scale(roll, pitch)
        Fz = max(-self.max_Fz, min(self.max_Fz, Fz))

        er = wrap_pi(float(roll_d) - float(roll))
        ep = wrap_pi(float(pitch_d) - float(pitch))
        Mx = pid_step(self.roll, self._st_roll, er, float(p), dt)
        My = pid_step(self.pitch, self._st_pitch, ep, float(q), dt)
        Mx = max(-self.max_Mx, min(self.max_Mx, Mx))
        My = max(-self.max_My, min(self.max_My, My))
        return float(Fz), float(Mx), float(My), float(w_d)
