export type AxisState = {
  surge: number;
  sway: number;
  heave: number;
  yaw: number;
  pitch: number;
  roll: number;
};

export const NEUTRAL_PWM = 1500;

/** Order matches Arduino processMessage() / thruster PWM CSV. */
export const THRUSTER_LABELS = [
  "PS-FR",
  "SB-FR",
  "PS-AF",
  "SB-AF",
  "PS-MS1",
  "SB-MS1",
  "PS-MS2",
  "SB-MS2",
] as const;

export const THRUSTER_CMD_TOPIC = "/auv/thruster_cmd";

/** Lumen lights: [lightfl, lightbl] PWM µs → Arduino `L,<fl>,<bl>`. */
export const LIGHT_CMD_TOPIC = "/auv/light_cmd";
export const LIGHT_PWM_OFF = 1100;
export const LIGHT_PWM_FULL = 1900;
/** Each L1/O / R1/K (FL) or Y/P / A/L (BL) press steps by this many percent. */
export const LIGHT_STEP_PERCENT = 10;

export function lightPwmToPercent(us: number): number {
  const clamped = Math.max(LIGHT_PWM_OFF, Math.min(LIGHT_PWM_FULL, us));
  return Math.round(((clamped - LIGHT_PWM_OFF) / (LIGHT_PWM_FULL - LIGHT_PWM_OFF)) * 100);
}

export function lightPercentToPwm(pct: number): number {
  const p = Math.max(0, Math.min(100, Math.round(pct / LIGHT_STEP_PERCENT) * LIGHT_STEP_PERCENT));
  return Math.round(LIGHT_PWM_OFF + (p / 100) * (LIGHT_PWM_FULL - LIGHT_PWM_OFF));
}

/** Nudge brightness by ±10% (clamped 0–100). */
export function adjustLightPwm(current: number, deltaPercent: number): number {
  const next = lightPwmToPercent(current) + deltaPercent;
  return lightPercentToPwm(next);
}

/** Standard Gamepad button indices (Chrome / Xbox). Match former joy_teleop.yaml. */
export const GP_BTN_A = 0; // BL light −10%
export const GP_BTN_B = 1; // disarm
export const GP_BTN_X = 2; // arm (no toggle)
export const GP_BTN_Y = 3; // BL light +10%
export const GP_BTN_LB = 4; // L1 — FL light +10%
export const GP_BTN_RB = 5; // R1 — FL light −10%
export const GP_BTN_MENU = 9; // ☰ Start/Menu — thruster neutral while joy-armed

/** Axis units per second — 1.0 ≈ 1 s from neutral to full (RF-style ramp). */
export const AXIS_RAMP_RATE = 1.0;

/**
 * Yaw contribution relative to surge/sway in the horizontal mix.
 * 1.0 = full stick yaw can drive horizontals as hard as full surge;
 * lower values soften Xbox left-stick / A-D yaw without changing other axes.
 */
export const YAW_GAIN = 0.45;

export function emptyAxes(): AxisState {
  return { surge: 0, sway: 0, heave: 0, yaw: 0, pitch: 0, roll: 0 };
}

function clamp01(x: number): number {
  return Math.max(-1, Math.min(1, x));
}

export function slewAxis(current: number, target: number, maxDelta: number): number {
  if (current < target) return Math.min(target, current + maxDelta);
  if (current > target) return Math.max(target, current - maxDelta);
  return current;
}

/** Ramp current axes toward target (used for RF-style keyboard teleop). */
export function slewAxes(
  current: AxisState,
  target: AxisState,
  dtSec: number,
  rate = AXIS_RAMP_RATE
): AxisState {
  const maxDelta = rate * dtSec;
  return {
    surge: slewAxis(current.surge, target.surge, maxDelta),
    sway: slewAxis(current.sway, target.sway, maxDelta),
    heave: slewAxis(current.heave, target.heave, maxDelta),
    yaw: slewAxis(current.yaw, target.yaw, maxDelta),
    pitch: slewAxis(current.pitch, target.pitch, maxDelta),
    roll: slewAxis(current.roll, target.roll, maxDelta),
  };
}

/**
 * Keyboard → axis (GUI teleop).
 *   W/S surge, A/D yaw, Q/E sway,
 *   ↑/↓ heave, ←/→ roll, R pitch nose-down / F pitch nose-up.
 */
export const KEY_TO_AXIS: Record<string, Partial<AxisState>> = {
  w: { surge: 1 },
  s: { surge: -1 },
  a: { yaw: 1 },
  d: { yaw: -1 },
  q: { sway: 1 },
  e: { sway: -1 },
  ArrowLeft: { roll: 1 },
  ArrowRight: { roll: -1 },
  ArrowUp: { heave: 1 },
  ArrowDown: { heave: -1 },
  r: { pitch: -1 },
  f: { pitch: 1 },
};

/** Target axes from held keys (instant ±1 per axis, combined then clamped). */
export function targetAxesFromPressed(keys: Iterable<string>): AxisState {
  const axes = emptyAxes();
  for (const key of keys) {
    const delta = KEY_TO_AXIS[key];
    if (!delta) continue;
    if (delta.surge) axes.surge += delta.surge;
    if (delta.sway) axes.sway += delta.sway;
    if (delta.heave) axes.heave += delta.heave;
    if (delta.yaw) axes.yaw += delta.yaw;
    if (delta.pitch) axes.pitch += delta.pitch;
    if (delta.roll) axes.roll += delta.roll;
  }
  axes.surge = clamp01(axes.surge);
  axes.sway = clamp01(axes.sway);
  axes.heave = clamp01(axes.heave);
  axes.yaw = clamp01(axes.yaw);
  axes.pitch = clamp01(axes.pitch);
  axes.roll = clamp01(axes.roll);
  return axes;
}

/**
 * 8-thruster mix → PWM microseconds.
 * Horizontals (X-config): surge / sway / yaw on PS-FR, SB-FR, PS-AF, SB-AF.
 * Verticals: heave common-mode; roll = port vs starboard; pitch = MS1 (fwd) vs MS2 (aft).
 *   PS-MS1 = heave + roll − pitch
 *   SB-MS1 = heave − roll − pitch
 *   PS-MS2 = heave + roll + pitch
 *   SB-MS2 = heave − roll + pitch
 */
export function mixToPwm(
  axes: AxisState,
  opts?: { scaleUs?: number; pwmMin?: number; pwmMax?: number; yawGain?: number }
): number[] {
  const scaleUs = opts?.scaleUs ?? 300;
  const pwmMin = opts?.pwmMin ?? 1100;
  const pwmMax = opts?.pwmMax ?? 1900;
  const yawGain = opts?.yawGain ?? YAW_GAIN;

  // Positive yaw = nose left (A / stick left). Mixer signs match vehicle X-config.
  const yaw = -axes.yaw * yawGain;
  const t0 = clamp01(axes.surge + axes.sway + yaw);
  const t1 = clamp01(axes.surge - axes.sway - yaw);
  const t2 = clamp01(axes.surge - axes.sway + yaw);
  const t3 = clamp01(axes.surge + axes.sway - yaw);

  const vPs1 = clamp01(axes.heave + axes.roll - axes.pitch);
  const vSb1 = clamp01(axes.heave - axes.roll - axes.pitch);
  const vPs2 = clamp01(axes.heave + axes.roll + axes.pitch);
  const vSb2 = clamp01(axes.heave - axes.roll + axes.pitch);

  const toPwm = (u: number) => Math.round(NEUTRAL_PWM + scaleUs * u);
  const pwm = [
    toPwm(t0),
    toPwm(t1),
    toPwm(t2),
    toPwm(t3),
    toPwm(vPs1),
    toPwm(vSb1),
    toPwm(vPs2),
    toPwm(vSb2),
  ];
  return pwm.map((p) => Math.max(pwmMin, Math.min(pwmMax, p)));
}

export function neutralPwm(): number[] {
  return Array(8).fill(NEUTRAL_PWM);
}

function applyDeadzone(v: number, dz: number): number {
  if (Math.abs(v) < dz) return 0;
  const sign = v > 0 ? 1 : -1;
  return (sign * (Math.abs(v) - dz)) / (1 - dz);
}

/**
 * GUI + teleop from Browser Gamepad API (Chrome / Firefox).
 * Xbox standard mapping; same invert signs as former joy_teleop.yaml.
 */
export function readBrowserGamepad(opts?: {
  deadzone?: number;
  scaleUs?: number;
}): {
  pwm: number[];
  buttons: {
    a: boolean;
    b: boolean;
    x: boolean;
    y: boolean;
    lb: boolean;
    rb: boolean;
    menu: boolean;
  };
} | null {
  const dz = opts?.deadzone ?? 0.04;
  const scaleUs = opts?.scaleUs ?? 300;
  try {
    const pads = typeof navigator !== "undefined" ? navigator.getGamepads?.() ?? [] : [];
    const pad = Array.from(pads).find((p) => p?.connected);
    if (!pad) return null;

    const ax = (i: number) => applyDeadzone(Number(pad.axes[i] ?? 0), dz);
    // Standard: 0 LX, 1 LY, 2 RX, 3 RY — invert like joy_teleop.yaml
    const surge = -ax(1);
    const yaw = -ax(0);
    const heave = -ax(3);
    const roll = -ax(2);
    const btn = (i: number) => Boolean(pad.buttons[i]?.pressed);
    // D-pad U/D → pitch. Flipped vs prior mapping (vehicle pitch was reversed on Xbox).
    const pitch = clamp01(Number(btn(12)) - Number(btn(13)));
    // D-pad L/R → sway. Flipped vs prior mapping (vehicle sway was reversed on Xbox).
    const sway = clamp01(Number(btn(15)) - Number(btn(14)));
    return {
      pwm: mixToPwm({ surge, sway, heave, yaw, pitch, roll }, { scaleUs }),
      buttons: {
        a: btn(GP_BTN_A),
        b: btn(GP_BTN_B),
        x: btn(GP_BTN_X),
        y: btn(GP_BTN_Y),
        lb: btn(GP_BTN_LB),
        rb: btn(GP_BTN_RB),
        menu: btn(GP_BTN_MENU),
      },
    };
  } catch {
    return null;
  }
}

/** @deprecated use readBrowserGamepad — kept for call sites that only need PWM preview. */
export function pwmFromBrowserGamepad(opts?: { deadzone?: number; scaleUs?: number }): number[] | null {
  return readBrowserGamepad(opts)?.pwm ?? null;
}
