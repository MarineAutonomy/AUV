import { useCallback, useEffect, useRef, useState, type PointerEvent, type ReactNode } from "react";
import {
  Alert,
  Box,
  Button,
  Chip,
  Dialog,
  DialogContent,
  DialogTitle,
  Divider,
  IconButton,
  Tab,
  Tabs,
  Tooltip,
  Typography,
} from "@mui/material";
import SportsEsportsIcon from "@mui/icons-material/SportsEsports";
import ExpandMoreIcon from "@mui/icons-material/ExpandMore";
import ExpandLessIcon from "@mui/icons-material/ExpandLess";
import HelpOutlineIcon from "@mui/icons-material/HelpOutline";
import CloseIcon from "@mui/icons-material/Close";
import ChevronLeftIcon from "@mui/icons-material/ChevronLeft";
import ChevronRightIcon from "@mui/icons-material/ChevronRight";
import ROSLIB from "roslib";
import {
  adjustLightPwm,
  emptyAxes,
  KEY_TO_AXIS,
  LIGHT_CMD_TOPIC,
  LIGHT_PWM_OFF,
  LIGHT_STEP_PERCENT,
  lightPwmToPercent,
  mixToPwm,
  NEUTRAL_PWM,
  neutralPwm,
  readBrowserGamepad,
  slewAxes,
  targetAxesFromPressed,
  THRUSTER_CMD_TOPIC,
  THRUSTER_LABELS,
  type AxisState,
} from "../teleop/thrusterMixer";

const ROS_PUBLISH_MS = 40; // 25 Hz to rosbridge — UI updates every animation frame
/** Keyboard only: axis units/s (keys are digital; ~0.25s 0→full). Pad stays stick-direct. */
const KEYBOARD_AXIS_RAMP_RATE = 4.0;
/** Browser-gamepad bar smoothing: next = prev + α·(target − prev). Higher = snappier. */
const BAR_PWM_SMOOTH_ALPHA = 0.5;

function smoothPwmBars(prev: number[], target: number[], alpha = BAR_PWM_SMOOTH_ALPHA): number[] {
  const out = new Array(8);
  for (let i = 0; i < 8; i++) {
    const p = prev[i] ?? NEUTRAL_PWM;
    const t = target[i] ?? NEUTRAL_PWM;
    out[i] = Math.round(p + alpha * (t - p));
  }
  return out;
}

const PWM_MIN = 1100;
const PWM_MAX = 1900;
const PWM_SPAN = PWM_MAX - NEUTRAL_PWM; // ±400 µs from neutral

/** Interpolate RGB stops; t in [0,1]. */
function lerpRgb(a: [number, number, number], b: [number, number, number], t: number): string {
  const u = Math.max(0, Math.min(1, t));
  const r = Math.round(a[0] + (b[0] - a[0]) * u);
  const g = Math.round(a[1] + (b[1] - a[1]) * u);
  const bl = Math.round(a[2] + (b[2] - a[2]) * u);
  return `rgb(${r},${g},${bl})`;
}

/**
 * Heat by |speed| only (1400 ≡ 1600). Direction is bar side, not hue.
 * mag 0→1: yellow → orange → red (standard intensity ramp).
 */
function pwmSpeedColor(mag: number): string {
  const m = Math.max(0, Math.min(1, mag));
  if (m <= 0) return "transparent";
  if (m < 0.5) return lerpRgb([255, 235, 59], [255, 152, 0], m * 2);
  return lerpRgb([255, 152, 0], [211, 47, 47], (m - 0.5) * 2);
}

/** Bidirectional bar: 1500 center; fill L/R by sign, color by |Δpwm|. */
function PwmSpeedBar({ pwm }: { pwm: number }) {
  const clamped = Math.max(PWM_MIN, Math.min(PWM_MAX, pwm));
  const delta = clamped - NEUTRAL_PWM;
  const mag = Math.min(1, Math.abs(delta) / PWM_SPAN);
  const fill = pwmSpeedColor(mag);

  return (
    <Box
      sx={{
        position: "relative",
        height: 8,
        borderRadius: 1,
        bgcolor: "rgba(255,255,255,0.08)",
        overflow: "hidden",
      }}
    >
      <Box
        sx={{
          position: "absolute",
          left: "50%",
          top: 0,
          bottom: 0,
          width: "2px",
          ml: "-1px",
          bgcolor: "rgba(255,255,255,0.35)",
          zIndex: 1,
        }}
      />
      {delta !== 0 ? (
        <Box
          sx={{
            position: "absolute",
            top: 0,
            bottom: 0,
            ...(delta < 0
              ? { right: "50%", width: `${mag * 50}%` }
              : { left: "50%", width: `${mag * 50}%` }),
            bgcolor: fill,
            // No CSS transition — width must track the number 1:1 (smoothing is in JS only).
          }}
        />
      ) : null}
    </Box>
  );
}

/** Unidirectional brightness bar: 1100=empty … 1900=full (warm fill). */
function LightBrightnessBar({ pwm }: { pwm: number }) {
  const pct = lightPwmToPercent(pwm) / 100;
  const fill =
    pct <= 0
      ? "transparent"
      : pct < 0.5
        ? lerpRgb([255, 235, 59], [255, 193, 7], pct * 2)
        : lerpRgb([255, 193, 7], [255, 152, 0], (pct - 0.5) * 2);

  return (
    <Box
      sx={{
        position: "relative",
        height: 8,
        borderRadius: 1,
        bgcolor: "rgba(255,255,255,0.08)",
        overflow: "hidden",
      }}
    >
      {pct > 0 ? (
        <Box
          sx={{
            position: "absolute",
            left: 0,
            top: 0,
            bottom: 0,
            width: `${pct * 100}%`,
            bgcolor: fill,
          }}
        />
      ) : null}
    </Box>
  );
}

const KEY_SIZE = 42;
const KEY_THIN_HEIGHT = 30;

/** Custom pad diagram: D-pad left, dual sticks center, ☰ + ABXY right. */
function XboxControllerMap() {
  const ink = "#F5D600";
  const mute = "rgba(255,255,255,0.55)";
  const line = "rgba(100, 181, 246, 0.65)";
  const soft = "rgba(0,0,0,0.35)";

  const Stick = ({ cx, cy }: { cx: number; cy: number }) => (
    <>
      <circle cx={cx} cy={cy} r={34} fill={soft} stroke={ink} strokeWidth="2.2" />
      <circle cx={cx} cy={cy} r={11} fill="rgba(245,214,0,0.22)" stroke={ink} strokeWidth="1.6" />
      <line x1={cx} y1={cy - 26} x2={cx} y2={cy - 16} stroke={ink} strokeWidth="2" />
      <line x1={cx} y1={cy + 16} x2={cx} y2={cy + 26} stroke={ink} strokeWidth="2" />
      <line x1={cx - 26} y1={cy} x2={cx - 16} y2={cy} stroke={ink} strokeWidth="2" />
      <line x1={cx + 16} y1={cy} x2={cx + 26} y2={cy} stroke={ink} strokeWidth="2" />
    </>
  );

  const FaceBtn = ({
    cx,
    cy,
    label,
    fill,
  }: {
    cx: number;
    cy: number;
    label: string;
    fill?: string;
  }) => (
    <>
      <circle cx={cx} cy={cy} r={13} fill={fill ?? soft} stroke={line} strokeWidth="1.6" />
      <text
        x={cx}
        y={cy + 4}
        textAnchor="middle"
        fill={fill ? "#fff" : mute}
        fontSize="12"
        fontWeight="700"
        fontFamily="system-ui,sans-serif"
      >
        {label}
      </text>
    </>
  );

  const Shoulder = ({
    cx,
    cy,
    label,
    wide,
  }: {
    cx: number;
    cy: number;
    label: string;
    wide?: boolean;
  }) => {
    const w = wide ? 52 : 42;
    const h = wide ? 20 : 17;
    return (
      <>
        <rect
          x={cx - w / 2}
          y={cy - h / 2}
          width={w}
          height={h}
          rx={5}
          fill={soft}
          stroke={ink}
          strokeWidth="1.7"
        />
        <text
          x={cx}
          y={cy + 4}
          textAnchor="middle"
          fill={ink}
          fontSize="11"
          fontWeight="700"
          fontFamily="ui-monospace,monospace"
        >
          {label}
        </text>
      </>
    );
  };

  return (
    <Box sx={{ width: "100%", flexShrink: 0, overflow: "hidden" }}>
      <Box
        component="svg"
        viewBox="0 -20 560 240"
        sx={{ width: "100%", maxWidth: 520, height: "auto", display: "block", mx: "auto" }}
        aria-label="Controller mapping"
      >
        {/* D-pad — left, raised; circular base + cross */}
        <g>
          <circle cx="80" cy="88" r="38" fill={soft} stroke={ink} strokeWidth="2.2" />
          <rect x="71" y="62" width="18" height="52" rx="4" fill="rgba(245,214,0,0.12)" stroke={ink} strokeWidth="1.8" />
          <rect x="54" y="79" width="52" height="18" rx="4" fill="rgba(245,214,0,0.12)" stroke={ink} strokeWidth="1.8" />
          <text x="80" y="36" textAnchor="middle" fill={ink} fontSize="11" fontWeight="700" fontFamily="ui-monospace,monospace">
            pitch +
          </text>
          <text x="80" y="146" textAnchor="middle" fill={ink} fontSize="11" fontWeight="700" fontFamily="ui-monospace,monospace">
            pitch −
          </text>
          <text x="24" y="92" textAnchor="middle" fill={ink} fontSize="11" fontWeight="700" fontFamily="ui-monospace,monospace">
            sway−
          </text>
          <text x="136" y="92" textAnchor="middle" fill={ink} fontSize="11" fontWeight="700" fontFamily="ui-monospace,monospace">
            sway+
          </text>
          <text x="80" y="198" textAnchor="middle" fill={mute} fontSize="11" fontFamily="system-ui,sans-serif">
            D-pad
          </text>
        </g>

        {/* Left stick — middle, lower */}
        <g>
          <Shoulder cx={200} cy={8} label="L2" wide />
          <Shoulder cx={200} cy={32} label="L1" />
          <text x="200" y="52" textAnchor="middle" fill={ink} fontSize="11" fontWeight="700" fontFamily="ui-monospace,monospace">
            FL +
          </text>
          <Stick cx={200} cy={122} />
          <text x="200" y="82" textAnchor="middle" fill={ink} fontSize="11" fontWeight="700" fontFamily="ui-monospace,monospace">
            surge +
          </text>
          <text x="200" y="176" textAnchor="middle" fill={ink} fontSize="11" fontWeight="700" fontFamily="ui-monospace,monospace">
            surge −
          </text>
          <text x="148" y="126" textAnchor="middle" fill={ink} fontSize="11" fontWeight="700" fontFamily="ui-monospace,monospace">
            yaw+
          </text>
          <text x="252" y="126" textAnchor="middle" fill={ink} fontSize="11" fontWeight="700" fontFamily="ui-monospace,monospace">
            yaw−
          </text>
          <text x="200" y="198" textAnchor="middle" fill={mute} fontSize="11" fontFamily="system-ui,sans-serif">
            Left stick
          </text>
        </g>

        {/* Right stick — middle-right, same height */}
        <g>
          <Shoulder cx={355} cy={8} label="R2" wide />
          <Shoulder cx={355} cy={32} label="R1" />
          <text x="355" y="52" textAnchor="middle" fill={ink} fontSize="11" fontWeight="700" fontFamily="ui-monospace,monospace">
            FL −
          </text>
          {/* Menu ☰ — between R2 and BL + */}
          <rect x="408" y="-4" width="28" height="18" rx="4" fill={soft} stroke={ink} strokeWidth="1.6" />
          <text x="422" y="9" textAnchor="middle" fill={ink} fontSize="12" fontWeight="700" fontFamily="system-ui,sans-serif">
            ☰
          </text>
          <text x="422" y="-12" textAnchor="middle" fill={ink} fontSize="9" fontWeight="700" fontFamily="ui-monospace,monospace">
            neut
          </text>
          <Stick cx={355} cy={122} />
          <text x="355" y="82" textAnchor="middle" fill={ink} fontSize="11" fontWeight="700" fontFamily="ui-monospace,monospace">
            heave +
          </text>
          <text x="355" y="176" textAnchor="middle" fill={ink} fontSize="11" fontWeight="700" fontFamily="ui-monospace,monospace">
            heave −
          </text>
          <text x="303" y="126" textAnchor="middle" fill={ink} fontSize="11" fontWeight="700" fontFamily="ui-monospace,monospace">
            roll+
          </text>
          <text x="407" y="126" textAnchor="middle" fill={ink} fontSize="11" fontWeight="700" fontFamily="ui-monospace,monospace">
            roll−
          </text>
          <text x="355" y="198" textAnchor="middle" fill={mute} fontSize="11" fontFamily="system-ui,sans-serif">
            Right stick
          </text>
        </g>

        {/* ABXY diamond — aligned ~parallel with D-pad */}
        <g>
          <FaceBtn cx={471} cy={48} label="Y" />
          <FaceBtn cx={446} cy={73} label="X" fill="rgba(21,101,192,0.95)" />
          <FaceBtn cx={496} cy={73} label="B" fill="rgba(198,40,40,0.92)" />
          <FaceBtn cx={471} cy={98} label="A" fill="rgba(46,125,50,0.95)" />
          <text x="471" y="28" textAnchor="middle" fill={ink} fontSize="10" fontWeight="700" fontFamily="ui-monospace,monospace">
            BL +
          </text>
          <text x="416" y="77" textAnchor="end" fill={ink} fontSize="10" fontWeight="700" fontFamily="ui-monospace,monospace">
            arm
          </text>
          <text x="516" y="77" textAnchor="start" fill={ink} fontSize="10" fontWeight="700" fontFamily="ui-monospace,monospace">
            disarm
          </text>
          <text x="471" y="128" textAnchor="middle" fill={ink} fontSize="10" fontWeight="700" fontFamily="ui-monospace,monospace">
            BL −
          </text>
          <text x="471" y="198" textAnchor="middle" fill={mute} fontSize="11" fontFamily="system-ui,sans-serif">
            Buttons
          </text>
        </g>
      </Box>
    </Box>
  );
}

function KeyCap(props: {
  label: string;
  active?: boolean;
  hint?: string;
  stretch?: boolean;
  thin?: boolean;
  axisKey?: string;
  armed?: boolean;
  onAxisDown?: (key: string) => void;
  onAxisUp?: (key: string) => void;
  onClick?: () => void;
}) {
  const { label, active, hint, stretch, thin, axisKey, armed, onAxisDown, onAxisUp, onClick } = props;
  const isHoldKey = Boolean(axisKey);
  const enabled = isHoldKey ? Boolean(armed) : true;
  const height = thin ? KEY_THIN_HEIGHT : KEY_SIZE;

  const keyButtonSx = {
    minWidth: stretch ? 0 : KEY_SIZE,
    width: stretch ? "100%" : thin ? 32 : KEY_SIZE,
    height,
    minHeight: height,
    p: 0,
    fontWeight: 700,
    fontFamily: "monospace",
    fontSize: stretch || thin ? 13 : 17,
    lineHeight: 1,
    borderRadius: 1,
    border: "2px solid rgba(245, 214, 0, 0.95) !important",
    borderColor: "rgba(245, 214, 0, 0.95) !important",
    color: "rgba(245, 214, 0, 0.95) !important",
    boxShadow: active ? "0 0 0 2px rgba(46,125,50,0.35)" : "inset 0 -2px 0 rgba(0,0,0,0.35)",
    touchAction: "none",
    userSelect: "none",
    "&.Mui-disabled": {
      border: "2px solid rgba(245, 214, 0, 0.45) !important",
      color: "rgba(245, 214, 0, 0.45) !important",
    },
    "&.MuiButton-outlined": {
      border: "2px solid rgba(245, 214, 0, 0.95) !important",
      color: "rgba(245, 214, 0, 0.95) !important",
    },
    "&.MuiButton-contained": {
      border: "2px solid rgba(245, 214, 0, 0.95) !important",
      color: "rgba(20, 20, 20, 0.92) !important",
    },
  } as const;

  const handlePointerDown = (e: PointerEvent<HTMLButtonElement>) => {
    if (!enabled || e.button !== 0) return;
    e.preventDefault();
    if (onClick) return;
    if (!axisKey || !onAxisDown) return;
    e.currentTarget.setPointerCapture(e.pointerId);
    onAxisDown(axisKey);
  };

  const handlePointerUp = (e: PointerEvent<HTMLButtonElement>) => {
    if (e.button !== 0) return;
    if (onClick) {
      onClick();
      return;
    }
    if (!axisKey || !onAxisUp) return;
    onAxisUp(axisKey);
    try {
      e.currentTarget.releasePointerCapture(e.pointerId);
    } catch {
      // pointer already released
    }
  };

  const handlePointerCancel = () => {
    if (axisKey && onAxisUp) onAxisUp(axisKey);
  };

  return (
    <Box
      sx={{
        display: "flex",
        flexDirection: "column",
        alignItems: "center",
        gap: 0.15,
        flex: stretch ? 1 : "0 0 auto",
        minWidth: stretch ? 0 : thin ? 32 : KEY_SIZE,
        alignSelf: "flex-end",
      }}
    >
      <Button
        variant={active ? "contained" : "outlined"}
        color={active ? "success" : "inherit"}
        disabled={!enabled}
        disableRipple
        disableElevation
        onPointerDown={handlePointerDown}
        onPointerUp={handlePointerUp}
        onPointerCancel={handlePointerCancel}
        onContextMenu={(e) => e.preventDefault()}
        sx={keyButtonSx}
      >
        {label}
      </Button>
      {hint && (
        <Typography variant="caption" sx={{ fontSize: 8, opacity: 0.65, lineHeight: 1.1 }}>
          {hint}
        </Typography>
      )}
    </Box>
  );
}

function KeyCluster(props: {
  title: string;
  top: ReactNode;
  bottom: ReactNode;
}) {
  return (
    <Box sx={{ display: "flex", flexDirection: "column", alignItems: "center", gap: 0.4, flexShrink: 0 }}>
      <Typography variant="caption" sx={{ opacity: 0.7, fontWeight: 600, fontSize: 10 }}>
        {props.title}
      </Typography>
      <Box sx={{ display: "grid", gridTemplateColumns: `repeat(3, ${KEY_SIZE}px)`, gap: 0.5, justifyItems: "center" }}>
        {props.top}
      </Box>
      <Box sx={{ display: "grid", gridTemplateColumns: `repeat(3, ${KEY_SIZE}px)`, gap: 0.5, justifyItems: "center" }}>
        {props.bottom}
      </Box>
    </Box>
  );
}

function KeyboardLayout(props: {
  pressed: Set<string>;
  armed: boolean;
  lightFlPct: number;
  lightBlPct: number;
  onAxisDown: (key: string) => void;
  onAxisUp: (key: string) => void;
  onArmClick: () => void;
  onNeutralClick: () => void;
  onLightFlUp: () => void;
  onLightFlDown: () => void;
  onLightBlUp: () => void;
  onLightBlDown: () => void;
}) {
  const {
    pressed,
    armed,
    lightFlPct,
    lightBlPct,
    onAxisDown,
    onAxisUp,
    onArmClick,
    onNeutralClick,
    onLightFlUp,
    onLightFlDown,
    onLightBlUp,
    onLightBlDown,
  } = props;
  const on = (key: string) => armed && pressed.has(key);
  const holdProps = { armed, onAxisDown, onAxisUp };

  return (
    <Box sx={{ display: "flex", flexDirection: "column", alignItems: "center", gap: 0.75, width: "100%" }}>
      <Box
        sx={{
          display: "flex",
          flexDirection: "column",
          alignItems: "stretch",
          gap: 0.75,
          width: "fit-content",
          maxWidth: "100%",
        }}
      >
        <Box
          sx={{
            display: "flex",
            alignItems: "flex-end",
            justifyContent: "center",
            gap: 3,
            flexWrap: "nowrap",
          }}
        >
          <KeyCluster
            title="Surge / Yaw"
            top={
              <>
                <Box />
                <KeyCap label="W" axisKey="w" active={on("w")} hint="fwd" {...holdProps} />
                <Box />
              </>
            }
            bottom={
              <>
                <KeyCap label="A" axisKey="a" active={on("a")} hint="yaw L" {...holdProps} />
                <KeyCap label="S" axisKey="s" active={on("s")} hint="back" {...holdProps} />
                <KeyCap label="D" axisKey="d" active={on("d")} hint="yaw R" {...holdProps} />
              </>
            }
          />

          <Box sx={{ display: "flex", flexDirection: "column", alignItems: "center", gap: 0.4, flexShrink: 0 }}>
            <Typography variant="caption" sx={{ opacity: 0.7, fontWeight: 600, fontSize: 10 }}>
              Sway / Pitch
            </Typography>
            <Box sx={{ display: "grid", gridTemplateColumns: `repeat(2, ${KEY_SIZE}px)`, gap: 0.5 }}>
              <KeyCap label="Q" axisKey="q" active={on("q")} hint="sway" {...holdProps} />
              <KeyCap label="E" axisKey="e" active={on("e")} hint="sway" {...holdProps} />
              <KeyCap label="R" axisKey="r" active={on("r")} hint="nose ↓" {...holdProps} />
              <KeyCap label="F" axisKey="f" active={on("f")} hint="nose ↑" {...holdProps} />
            </Box>
          </Box>

          <KeyCluster
            title="Roll / Heave"
            top={
              <>
                <Box />
                <KeyCap label="↑" axisKey="ArrowUp" active={on("ArrowUp")} hint="heave" {...holdProps} />
                <Box />
              </>
            }
            bottom={
              <>
                <KeyCap label="←" axisKey="ArrowLeft" active={on("ArrowLeft")} hint="roll" {...holdProps} />
                <KeyCap label="↓" axisKey="ArrowDown" active={on("ArrowDown")} hint="heave" {...holdProps} />
                <KeyCap label="→" axisKey="ArrowRight" active={on("ArrowRight")} hint="roll" {...holdProps} />
              </>
            }
          />

          <Box sx={{ display: "flex", gap: 1.25, alignItems: "flex-end", flexShrink: 0 }}>
            <Box sx={{ display: "flex", flexDirection: "column", alignItems: "center", gap: 0.4 }}>
              <Typography variant="caption" sx={{ opacity: 0.7, fontWeight: 600, fontSize: 10 }}>
                FL {lightFlPct}%
              </Typography>
              <Box sx={{ display: "flex", flexDirection: "column", gap: 0.5 }}>
                <KeyCap label="O" active={false} hint={`+${LIGHT_STEP_PERCENT}%`} armed onClick={onLightFlUp} />
                <KeyCap label="K" active={false} hint={`−${LIGHT_STEP_PERCENT}%`} armed onClick={onLightFlDown} />
              </Box>
            </Box>
            <Box sx={{ display: "flex", flexDirection: "column", alignItems: "center", gap: 0.4 }}>
              <Typography variant="caption" sx={{ opacity: 0.7, fontWeight: 600, fontSize: 10 }}>
                BL {lightBlPct}%
              </Typography>
              <Box sx={{ display: "flex", flexDirection: "column", gap: 0.5 }}>
                <KeyCap label="P" active={false} hint={`+${LIGHT_STEP_PERCENT}%`} armed onClick={onLightBlUp} />
                <KeyCap label="L" active={false} hint={`−${LIGHT_STEP_PERCENT}%`} armed onClick={onLightBlDown} />
              </Box>
            </Box>
          </Box>
        </Box>

        <Box sx={{ display: "flex", alignItems: "flex-end", gap: 0.75, width: "100%" }}>
          <KeyCap
            label="SPACE"
            active={armed}
            hint="arm / disarm"
            stretch
            thin
            armed
            onClick={onArmClick}
          />
          <KeyCap label="0" active={false} hint="neutral" thin armed onClick={onNeutralClick} />
        </Box>
      </Box>
    </Box>
  );
}

export function ThrusterTeleopPanel(props: {
  getRos: () => any | null;
  rosbridgeReachable?: boolean;
  /** When true (control/mission active), force disarm and block publish/arm. */
  controlLocked?: boolean;
  /** Reports keyboard / Xbox arm state so other tabs can show it. */
  onArmedChange?: (state: { keyboard: boolean; joy: boolean }) => void;
  /** Collapse the remote-control pane in the dashboard (Hide). */
  onHide?: () => void;
  /** Expand again when the header bar is collapsed. */
  onShow?: () => void;
  /** When true, only the REMOTE CONTROL header bar stays visible. */
  collapsed?: boolean;
}) {
  const {
    getRos,
    rosbridgeReachable,
    controlLocked = false,
    onArmedChange,
    onHide,
    onShow,
    collapsed = false,
  } = props;
  const onArmedChangeRef = useRef(onArmedChange);
  onArmedChangeRef.current = onArmedChange;
  const topicRef = useRef<any | null>(null);
  const lightTopicRef = useRef<any | null>(null);
  const pressedRef = useRef<Set<string>>(new Set());
  const mousePressedRef = useRef<Set<string>>(new Set());
  const armedRef = useRef(false);
  const controlLockedRef = useRef(controlLocked);
  const currentAxesRef = useRef<AxisState>(emptyAxes());
  const lightPwmRef = useRef<[number, number]>([LIGHT_PWM_OFF, LIGHT_PWM_OFF]);

  const [tab, setTab] = useState<"keyboard" | "xbox">("keyboard");
  const [helpOpen, setHelpOpen] = useState(false);
  const [helpTab, setHelpTab] = useState<"keyboard" | "xbox">("keyboard");
  const [armed, setArmed] = useState(false);
  const [pwm, setPwm] = useState<number[]>(neutralPwm());
  const [lightPwm, setLightPwm] = useState<[number, number]>([LIGHT_PWM_OFF, LIGHT_PWM_OFF]);
  const [pressedKeys, setPressedKeys] = useState<Set<string>>(new Set());
  const [joyArmed, setJoyArmed] = useState(false);
  const joyArmedRef = useRef(false);
  const prevPadXRef = useRef(false);
  const prevPadYRef = useRef(false);
  const prevPadARef = useRef(false);
  const prevPadLbRef = useRef(false);
  const prevPadRbRef = useRef(false);
  const prevPadMenuRef = useRef(false);
  const pwmSmoothRef = useRef<number[]>(neutralPwm());

  const [browserPadConnected, setBrowserPadConnected] = useState(false);
  const [browserPadLabel, setBrowserPadLabel] = useState<string | null>(null);
  const browserPadConnectedRef = useRef(false);
  browserPadConnectedRef.current = browserPadConnected;

  armedRef.current = armed;
  controlLockedRef.current = controlLocked;
  joyArmedRef.current = joyArmed;

  useEffect(() => {
    onArmedChangeRef.current?.({ keyboard: armed, joy: joyArmed });
  }, [armed, joyArmed]);

  const setKeyPressed = useCallback((key: string, down: boolean) => {
    if (down) pressedRef.current.add(key);
    else pressedRef.current.delete(key);
    setPressedKeys(new Set(pressedRef.current));
  }, []);

  const onMouseAxisDown = useCallback(
    (key: string) => {
      if (!armedRef.current) return;
      mousePressedRef.current.add(key);
      setKeyPressed(key, true);
    },
    [setKeyPressed]
  );

  const onMouseAxisUp = useCallback(
    (key: string) => {
      mousePressedRef.current.delete(key);
      setKeyPressed(key, false);
    },
    [setKeyPressed]
  );

  const releaseMouseKeys = useCallback(() => {
    if (mousePressedRef.current.size === 0) return;
    for (const key of mousePressedRef.current) {
      pressedRef.current.delete(key);
    }
    mousePressedRef.current.clear();
    setPressedKeys(new Set(pressedRef.current));
  }, []);

  const lastPublishMsRef = useRef(0);
  const rafTsRef = useRef(performance.now());

  const publishToRos = useCallback(
    (values: number[]) => {
      if (controlLockedRef.current) return;
      const ros = getRos();
      if (!ros) return;
      // rosbridge connects async — skip until the WebSocket is up
      if (typeof ros.isConnected === "boolean" && !ros.isConnected) return;
      const rounded = values.map((v) => Math.round(v));
      try {
        if (!topicRef.current) {
          topicRef.current = new ROSLIB.Topic({
            ros,
            name: THRUSTER_CMD_TOPIC,
            messageType: "std_msgs/Int32MultiArray",
          });
        }
        topicRef.current.publish({
          layout: { dim: [], data_offset: 0 },
          data: rounded,
        });
        // Rosbridge often does not echo our own pubs back to this client —
        // bars show what we just put on /auv/thruster_cmd.
        setPwm(rounded);
      } catch {
        topicRef.current = null;
      }
    },
    [getRos]
  );

  const publishLights = useCallback(
    (fl: number, bl: number) => {
      const ros = getRos();
      if (!ros) return;
      if (typeof ros.isConnected === "boolean" && !ros.isConnected) return;
      const data = [
        Math.max(1100, Math.min(1900, Math.round(fl))),
        Math.max(1100, Math.min(1900, Math.round(bl))),
      ] as [number, number];
      try {
        if (!lightTopicRef.current) {
          lightTopicRef.current = new ROSLIB.Topic({
            ros,
            name: LIGHT_CMD_TOPIC,
            messageType: "std_msgs/Int32MultiArray",
          });
        }
        lightTopicRef.current.publish({
          layout: { dim: [], data_offset: 0 },
          data,
        });
        lightPwmRef.current = data;
        setLightPwm(data);
      } catch {
        lightTopicRef.current = null;
      }
    },
    [getRos]
  );

  const adjustLight = useCallback(
    (which: "fl" | "bl", deltaPercent: number) => {
      const [fl, bl] = lightPwmRef.current;
      if (which === "fl") publishLights(adjustLightPwm(fl, deltaPercent), bl);
      else publishLights(fl, adjustLightPwm(bl, deltaPercent));
    },
    [publishLights]
  );

  const stepTeleop = useCallback((dtSec: number) => {
      // Pad buttons always; pad drive only when joy-armed. Otherwise keyboard can run.
      const gp = readBrowserGamepad();
      if (gp) {
        const xEdge = gp.buttons.x && !prevPadXRef.current;
        const yEdge = gp.buttons.y && !prevPadYRef.current;
        const aEdge = gp.buttons.a && !prevPadARef.current;
        const lbEdge = gp.buttons.lb && !prevPadLbRef.current;
        const rbEdge = gp.buttons.rb && !prevPadRbRef.current;
        const menuEdge = gp.buttons.menu && !prevPadMenuRef.current;
        prevPadXRef.current = gp.buttons.x;
        prevPadYRef.current = gp.buttons.y;
        prevPadARef.current = gp.buttons.a;
        prevPadLbRef.current = gp.buttons.lb;
        prevPadRbRef.current = gp.buttons.rb;
        prevPadMenuRef.current = gp.buttons.menu;

        // FL: L1 +, R1 − | BL: Y +, A −  (10% steps)
        if (lbEdge) adjustLight("fl", LIGHT_STEP_PERCENT);
        if (rbEdge) adjustLight("fl", -LIGHT_STEP_PERCENT);
        if (yEdge) adjustLight("bl", LIGHT_STEP_PERCENT);
        if (aEdge) adjustLight("bl", -LIGHT_STEP_PERCENT);

        if (gp.buttons.b) {
          if (joyArmedRef.current) {
            joyArmedRef.current = false;
            setJoyArmed(false);
            const n = neutralPwm();
            pwmSmoothRef.current = n;
            publishToRos(n);
          }
        } else if (xEdge && !controlLockedRef.current && !armedRef.current && !joyArmedRef.current) {
          // X arms only; B disarms (do not toggle off on X).
          joyArmedRef.current = true;
          setJoyArmed(true);
        }

        // ☰ Menu/Start — thruster neutral while joy-armed
        if (menuEdge && joyArmedRef.current) {
          const n = neutralPwm();
          pwmSmoothRef.current = n;
          publishToRos(n);
        }

        if (joyArmedRef.current && !controlLockedRef.current) {
          const smoothed = smoothPwmBars(pwmSmoothRef.current, gp.pwm);
          pwmSmoothRef.current = smoothed;

          const now = performance.now();
          if (now - lastPublishMsRef.current >= ROS_PUBLISH_MS) {
            lastPublishMsRef.current = now;
            publishToRos(smoothed);
          }
          return;
        }
      } else {
        prevPadXRef.current = false;
        prevPadYRef.current = false;
        prevPadARef.current = false;
        prevPadLbRef.current = false;
        prevPadRbRef.current = false;
        prevPadMenuRef.current = false;
        if (joyArmedRef.current) {
          joyArmedRef.current = false;
          setJoyArmed(false);
          const n = neutralPwm();
          pwmSmoothRef.current = n;
          publishToRos(n);
        }
      }

      if (controlLockedRef.current || !armedRef.current || joyArmedRef.current) return;
      const target = targetAxesFromPressed(pressedRef.current);
      const next = slewAxes(currentAxesRef.current, target, dtSec, KEYBOARD_AXIS_RAMP_RATE);
      currentAxesRef.current = next;
      const values = mixToPwm(next);
      pwmSmoothRef.current = values;

      const now = performance.now();
      if (now - lastPublishMsRef.current >= ROS_PUBLISH_MS) {
        lastPublishMsRef.current = now;
        publishToRos(values);
      }
  }, [adjustLight, publishToRos]);

  const publishPwm = useCallback(
    (values: number[]) => {
      currentAxesRef.current = emptyAxes();
      lastPublishMsRef.current = performance.now();
      publishToRos(values);
    },
    [publishToRos]
  );

  const disarmAndNeutral = useCallback(() => {
    armedRef.current = false;
    setArmed(false);
    pressedRef.current.clear();
    mousePressedRef.current.clear();
    currentAxesRef.current = emptyAxes();
    setPressedKeys(new Set());
    pwmSmoothRef.current = neutralPwm();
    publishPwm(neutralPwm());
  }, [publishPwm]);

  /** Safety: GUI lost focus / tab hidden — stop commanding. Vehicle also has a cmd timeout. */
  const loseControlSurfaceFailsafe = useCallback(() => {
    pressedRef.current.clear();
    mousePressedRef.current.clear();
    currentAxesRef.current = emptyAxes();
    setPressedKeys(new Set());

    const wasCommanding = joyArmedRef.current || armedRef.current;
    if (!wasCommanding) return;

    joyArmedRef.current = false;
    setJoyArmed(false);
    armedRef.current = false;
    setArmed(false);
    prevPadXRef.current = false;
    prevPadYRef.current = false;
    prevPadARef.current = false;
    prevPadLbRef.current = false;
    prevPadRbRef.current = false;
    prevPadMenuRef.current = false;
    const n = neutralPwm();
    pwmSmoothRef.current = n;
    // Always try to zero if we were the ones commanding (skip when mission/control owns thrusters).
    if (!controlLockedRef.current) {
      publishToRos(n);
    }
  }, [publishToRos]);

  const toggleArm = useCallback(() => {
    if (controlLockedRef.current) return;
    if (joyArmedRef.current) return;
    setArmed((prev) => {
      const next = !prev;
      armedRef.current = next;
      if (!next) {
        pressedRef.current.clear();
        mousePressedRef.current.clear();
        currentAxesRef.current = emptyAxes();
        setPressedKeys(new Set());
        publishPwm(neutralPwm());
      }
      return next;
    });
  }, [publishPwm]);

  // When control/mission owns thrusters: stop teleop locally without publishing over them.
  useEffect(() => {
    if (!controlLocked) return;
    armedRef.current = false;
    setArmed(false);
    pressedRef.current.clear();
    mousePressedRef.current.clear();
    currentAxesRef.current = emptyAxes();
    setPressedKeys(new Set());
    topicRef.current = null;
    if (joyArmedRef.current) {
      joyArmedRef.current = false;
      setJoyArmed(false);
      prevPadXRef.current = false;
    }
  }, [controlLocked]);

  useEffect(() => {
    const isTypingTarget = (target: EventTarget | null) => {
      const el = target as HTMLElement | null;
      if (!el) return false;
      const tag = el.tagName?.toLowerCase();
      if (tag === "input" || tag === "textarea" || tag === "select") return true;
      if ((el as any).isContentEditable) return true;
      return false;
    };

    const onKeyDown = (e: KeyboardEvent) => {
      if (isTypingTarget(e.target)) return;

      if (e.key === " ") {
        e.preventDefault();
        if (e.repeat) return;
        toggleArm();
        return;
      }

      if (e.key === "0") {
        e.preventDefault();
        disarmAndNeutral();
        return;
      }

      // Lights: ±10% per press (works even when thrusters are disarmed).
      const lightKey = e.key.length === 1 ? e.key.toLowerCase() : e.key;
      if (lightKey === "o" || lightKey === "k" || lightKey === "p" || lightKey === "l") {
        e.preventDefault();
        if (e.repeat) return;
        if (lightKey === "o") adjustLight("fl", LIGHT_STEP_PERCENT);
        else if (lightKey === "k") adjustLight("fl", -LIGHT_STEP_PERCENT);
        else if (lightKey === "p") adjustLight("bl", LIGHT_STEP_PERCENT);
        else adjustLight("bl", -LIGHT_STEP_PERCENT);
        return;
      }

      if (!armedRef.current) return;

      const axisKey = e.key.length === 1 ? e.key.toLowerCase() : e.key;
      if (!KEY_TO_AXIS[axisKey] && !KEY_TO_AXIS[e.key]) return;
      e.preventDefault();
      setKeyPressed(KEY_TO_AXIS[e.key] ? e.key : axisKey, true);
    };

    const onKeyUp = (e: KeyboardEvent) => {
      if (isTypingTarget(e.target)) return;
      const axisKey = e.key.length === 1 ? e.key.toLowerCase() : e.key;
      if (KEY_TO_AXIS[axisKey] || KEY_TO_AXIS[e.key]) {
        setKeyPressed(KEY_TO_AXIS[e.key] ? e.key : axisKey, false);
      }
    };

    const onWindowBlur = () => {
      // Minimizing / alt-tab pauses rAF and used to leave thrusters stuck on last Xbox PWM.
      loseControlSurfaceFailsafe();
    };

    const onVisibility = () => {
      if (typeof document !== "undefined" && document.visibilityState === "hidden") {
        loseControlSurfaceFailsafe();
      }
    };

    const onPageHide = () => {
      loseControlSurfaceFailsafe();
    };

    window.addEventListener("keydown", onKeyDown, true);
    window.addEventListener("keyup", onKeyUp, true);
    window.addEventListener("blur", onWindowBlur);
    window.addEventListener("pagehide", onPageHide);
    document.addEventListener("visibilitychange", onVisibility);
    return () => {
      window.removeEventListener("keydown", onKeyDown, true);
      window.removeEventListener("keyup", onKeyUp, true);
      window.removeEventListener("blur", onWindowBlur);
      window.removeEventListener("pagehide", onPageHide);
      document.removeEventListener("visibilitychange", onVisibility);
    };
  }, [adjustLight, disarmAndNeutral, loseControlSurfaceFailsafe, setKeyPressed, toggleArm]);

  useEffect(() => {
    const onWindowMouseUp = () => releaseMouseKeys();
    window.addEventListener("mouseup", onWindowMouseUp);
    return () => window.removeEventListener("mouseup", onWindowMouseUp);
  }, [releaseMouseKeys]);

  useEffect(() => {
    let raf = 0;

    const frame = (ts: number) => {
      const dt = Math.min(0.05, Math.max(0, (ts - rafTsRef.current) / 1000));
      rafTsRef.current = ts;
      stepTeleop(dt);
      raf = requestAnimationFrame(frame);
    };

    rafTsRef.current = performance.now();
    raf = requestAnimationFrame(frame);
    return () => cancelAnimationFrame(raf);
  }, [stepTeleop]);

  useEffect(() => {
    return () => {
      try {
        topicRef.current?.publish?.({ data: neutralPwm() });
      } catch {}
      topicRef.current = null;
    };
  }, []);

  // Also mirror /auv/thruster_cmd from other publishers (mission/control).
  useEffect(() => {
    let sub: any | null = null;
    let cancelled = false;
    let retryTimer: ReturnType<typeof setTimeout> | null = null;

    const teardown = () => {
      try {
        sub?.unsubscribe();
      } catch {
        // ignore
      }
      sub = null;
    };

    const trySubscribe = () => {
      if (cancelled) return;
      teardown();
      const ros = getRos();
      if (!ros || (typeof ros.isConnected === "boolean" && !ros.isConnected)) {
        retryTimer = setTimeout(trySubscribe, 1000);
        return;
      }
      try {
        sub = new ROSLIB.Topic({
          ros,
          name: THRUSTER_CMD_TOPIC,
          messageType: "std_msgs/Int32MultiArray",
        });
        sub.subscribe((msg: { data?: number[] }) => {
          if (cancelled) return;
          // While we are commanding, publishToRos already drives the bars.
          if (joyArmedRef.current || armedRef.current) return;
          const data = msg?.data;
          if (!Array.isArray(data) || data.length < 8) return;
          setPwm(data.slice(0, 8).map((v) => Math.round(Number(v))));
        });
      } catch {
        retryTimer = setTimeout(trySubscribe, 1000);
      }
    };

    trySubscribe();
    return () => {
      cancelled = true;
      if (retryTimer) clearTimeout(retryTimer);
      teardown();
    };
  }, [getRos, rosbridgeReachable]);

  // Browser Gamepad API — pad icon.
  // Chromium hides pads until a button/axis event while the window is focused.
  useEffect(() => {
    const sync = () => {
      try {
        const pads = Array.from(navigator.getGamepads?.() ?? []).filter((p) => p != null);
        const pad = pads.find((p) => p.connected !== false) ?? pads[0] ?? null;
        setBrowserPadConnected(Boolean(pad));
        setBrowserPadLabel(pad ? `${pad.id || "Gamepad"}` : null);
      } catch {
        setBrowserPadConnected(false);
        setBrowserPadLabel(null);
      }
    };
    const onConnect = (e: Event) => {
      const ge = e as GamepadEvent;
      if (ge.gamepad) {
        setBrowserPadConnected(true);
        setBrowserPadLabel(ge.gamepad.id || "Gamepad");
      }
      sync();
    };
    const onDisconnect = () => sync();
    // User gesture unlocks getGamepads() on Chromium / Electron.
    const onGesture = () => sync();
    sync();
    window.addEventListener("gamepadconnected", onConnect);
    window.addEventListener("gamepaddisconnected", onDisconnect);
    window.addEventListener("pointerdown", onGesture);
    window.addEventListener("keydown", onGesture);
    window.addEventListener("focus", onGesture);
    document.addEventListener("visibilitychange", onGesture);
    const id = setInterval(sync, 250);
    return () => {
      window.removeEventListener("gamepadconnected", onConnect);
      window.removeEventListener("gamepaddisconnected", onDisconnect);
      window.removeEventListener("pointerdown", onGesture);
      window.removeEventListener("keydown", onGesture);
      window.removeEventListener("focus", onGesture);
      document.removeEventListener("visibilitychange", onGesture);
      clearInterval(id);
    };
  }, []);

  const padPresent = browserPadConnected;

  return (
    <Box
      sx={{
        display: "flex",
        flexDirection: "column",
        height: collapsed ? "auto" : "100%",
        minHeight: 0,
        outline: "none",
        bgcolor: "transparent",
      }}
    >
      <Box
        sx={{
          flexShrink: 0,
          width: "100%",
          display: "flex",
          alignItems: "center",
          gap: 1,
          px: 1.5,
          py: 0.85,
          bgcolor: "rgba(21, 101, 192, 0.32)",
          borderTop: "1px solid",
          borderBottom: "1px solid",
          borderColor: "rgba(100, 181, 246, 0.22)",
        }}
      >
        <Typography variant="subtitle2" sx={{ fontWeight: 700, letterSpacing: 0.6 }}>
          REMOTE CONTROL
        </Typography>
        <Tooltip title="Keyboard & Xbox control maps">
          <IconButton
            size="small"
            aria-label="Show control help"
            onClick={() => {
              setHelpTab(tab);
              setHelpOpen(true);
            }}
            sx={{ color: "rgba(255,255,255,0.8)", p: 0.35 }}
          >
            <HelpOutlineIcon sx={{ fontSize: 18 }} />
          </IconButton>
        </Tooltip>

        <Box
          sx={{
            ml: "auto",
            display: "flex",
            alignItems: "center",
            flexWrap: "nowrap",
            justifyContent: "flex-end",
            gap: 0.75,
            minWidth: 0,
          }}
        >
          <Tooltip
            title={
              armed
                ? "Keyboard teleop armed — publishing /auv/thruster_cmd"
                : "Keyboard teleop disarmed"
            }
          >
            <Chip
              size="small"
              label={armed ? "Teleop: ARMED" : "Teleop: OFF"}
              color={armed ? "success" : "default"}
              sx={{ height: 22, fontWeight: 700, fontSize: 11 }}
            />
          </Tooltip>
          <Tooltip
            title={
              joyArmed
                ? "Pad armed — publishing via rosbridge (B disarm / ☰ neutral)"
                : padPresent
                  ? "Pad ready — press X to arm"
                  : "No pad — plug in / pair to use Xbox teleop"
            }
          >
            <Chip
              size="small"
              label={joyArmed ? "Joy: ARMED" : "Joy: OFF"}
              color={joyArmed ? "success" : "default"}
              sx={{ height: 22, fontWeight: 700, fontSize: 11 }}
            />
          </Tooltip>
          <Tooltip
            title={
              padPresent
                ? "Joystick connected (browser Gamepad API)"
                : "No joystick detected — plug in / pair the pad (icon turns green when seen)"
            }
          >
            <Box
              component="span"
              sx={{
                display: "inline-flex",
                alignItems: "center",
                justifyContent: "center",
                width: 26,
                height: 26,
                borderRadius: 1,
                border: "1px solid",
                borderColor: padPresent ? "success.main" : "rgba(255,255,255,0.25)",
                bgcolor: padPresent ? "rgba(46, 125, 50, 0.25)" : "rgba(255,255,255,0.06)",
              }}
            >
              <SportsEsportsIcon
                sx={{
                  fontSize: 16,
                  color: padPresent ? "success.light" : "rgba(255,255,255,0.35)",
                }}
              />
            </Box>
          </Tooltip>
          {collapsed && onShow ? (
            <Button
              size="small"
              variant="text"
              aria-label="Show remote control"
              onClick={onShow}
              sx={{
                minWidth: 32,
                width: 32,
                height: 28,
                p: 0,
                ml: 0.25,
                color: "rgba(255,255,255,0.95)",
                "&:hover": { bgcolor: "rgba(255,255,255,0.08)" },
              }}
            >
              <ExpandLessIcon sx={{ fontSize: 22, stroke: "currentColor", strokeWidth: 0.6 }} />
            </Button>
          ) : onHide ? (
            <Button
              size="small"
              variant="text"
              aria-label="Hide remote control"
              onClick={onHide}
              sx={{
                minWidth: 32,
                width: 32,
                height: 28,
                p: 0,
                ml: 0.25,
                color: "rgba(255,255,255,0.95)",
                "&:hover": { bgcolor: "rgba(255,255,255,0.08)" },
              }}
            >
              <ExpandMoreIcon sx={{ fontSize: 22, stroke: "currentColor", strokeWidth: 0.6 }} />
            </Button>
          ) : null}
        </Box>
      </Box>

      {!collapsed && (
      <>
      <Tabs
        value={tab}
        onChange={(_, v) => setTab(v)}
        variant="fullWidth"
        sx={{
          flexShrink: 0,
          minHeight: 36,
          borderBottom: "1px solid",
          borderColor: "divider",
          "& .MuiTab-root": { minHeight: 36, py: 0.5, fontWeight: 700, fontSize: 12 },
        }}
      >
        <Tab value="keyboard" label="Teleop" />
        <Tab value="xbox" label="Xbox" />
      </Tabs>

      <Box sx={{ px: 1.5, pb: 1, pt: 1, flexShrink: 0 }}>
        {controlLocked && (
          <Alert severity="info" sx={{ py: 0.25, mb: 1 }}>
            Control/mission active — teleop publishing is locked to avoid fighting thruster commands.
          </Alert>
        )}
        {!rosbridgeReachable && (
          <Alert severity="warning" sx={{ py: 0.25, mb: 1 }}>
            Rosbridge unreachable — keyboard / Xbox thruster commands will not reach the vehicle.
          </Alert>
        )}
      </Box>

      <Box
        sx={{
          px: 1.5,
          pb: 1,
          flexShrink: 0,
          display: "flex",
          flexDirection: "column",
          gap: 0.75,
        }}
      >
        <Box
          sx={{
            display: "grid",
            gridTemplateColumns: "repeat(2, minmax(0, 1fr))",
            gap: 0.75,
          }}
        >
          {THRUSTER_LABELS.map((label, i) => {
            const v = pwm[i];
            const delta = v - NEUTRAL_PWM;
            const mag = Math.min(1, Math.abs(delta) / PWM_SPAN);
            const valueColor =
              Math.abs(delta) <= 8 ? "rgba(255,255,255,0.8)" : pwmSpeedColor(Math.max(mag, 0.35));
            return (
              <Box key={label}>
                <Box sx={{ display: "flex", justifyContent: "space-between", mb: 0.25 }}>
                  <Typography variant="caption" sx={{ fontFamily: "monospace", fontWeight: 600 }}>
                    {label}
                  </Typography>
                  <Typography
                    variant="caption"
                    sx={{ fontFamily: "monospace", fontWeight: 700, color: valueColor }}
                  >
                    {v}
                  </Typography>
                </Box>
                <PwmSpeedBar pwm={v} />
              </Box>
            );
          })}
        </Box>

        <Box
          sx={{
            display: "grid",
            gridTemplateColumns: "repeat(2, minmax(0, 1fr))",
            gap: 0.75,
          }}
        >
          {(
            [
              { label: "FL", pwm: lightPwm[0] },
              { label: "BL", pwm: lightPwm[1] },
            ] as const
          ).map(({ label, pwm: us }) => {
            const pct = lightPwmToPercent(us);
            const valueColor = pct <= 0 ? "rgba(255,255,255,0.55)" : "rgba(255, 213, 79, 0.95)";
            return (
              <Box key={label}>
                <Box sx={{ display: "flex", justifyContent: "space-between", mb: 0.25 }}>
                  <Typography variant="caption" sx={{ fontFamily: "monospace", fontWeight: 600 }}>
                    {label}
                  </Typography>
                  <Typography
                    variant="caption"
                    sx={{ fontFamily: "monospace", fontWeight: 700, color: valueColor }}
                  >
                    {pct}%
                  </Typography>
                </Box>
                <LightBrightnessBar pwm={us} />
              </Box>
            );
          })}
        </Box>
      </Box>

      <Divider />

      {tab === "keyboard" ? (
        <Box
          sx={{
            px: 1.5,
            pt: 0.5,
            pb: 1.25,
            flex: 1,
            minHeight: 0,
            display: "flex",
            flexDirection: "column",
            gap: 1,
            overflow: "auto",
          }}
        >
          <Box sx={{ display: "flex", alignItems: "center", justifyContent: "flex-end", gap: 1 }}>
            <Button
              size="small"
              variant="contained"
              color={armed ? "error" : "success"}
              onClick={toggleArm}
              disabled={(controlLocked && !armed) || joyArmed}
              sx={{ minWidth: 88, fontWeight: 700, flexShrink: 0 }}
            >
              {armed ? "DISARM" : "ARM"}
            </Button>
          </Box>
        </Box>
      ) : (
        <Box
          sx={{
            px: 1.5,
            pt: 0.5,
            pb: 1.25,
            flex: 1,
            minHeight: 0,
            display: "flex",
            flexDirection: "column",
            gap: 1,
            overflow: "auto",
          }}
        >
          {armed && (
            <Alert severity="warning" sx={{ py: 0.25 }}>
              Keyboard teleop is armed — disarm it before pressing X on the pad.
            </Alert>
          )}
          {!padPresent && (
            <Alert severity="warning" sx={{ py: 0.25 }}>
              Controller not detected.
            </Alert>
          )}
          {padPresent && browserPadLabel && (
            <Alert severity="success" sx={{ py: 0.25 }}>
              Detected: {browserPadLabel}
            </Alert>
          )}
        </Box>
      )}

      </>
      )}

      <Dialog
        open={helpOpen}
        onClose={() => setHelpOpen(false)}
        maxWidth="md"
        fullWidth
        PaperProps={{
          sx: {
            bgcolor: "#0e141c",
            backgroundImage: "none",
            border: "1px solid rgba(100, 181, 246, 0.22)",
            borderRadius: 2.5,
            boxShadow: "0 24px 64px rgba(0,0,0,0.55)",
            overflow: "hidden",
          },
        }}
      >
        <DialogTitle
          sx={{
            display: "flex",
            alignItems: "flex-start",
            gap: 1,
            pr: 1,
            py: 1.5,
            px: 2.5,
            borderBottom: "1px solid rgba(255,255,255,0.08)",
          }}
        >
          <Box sx={{ flex: 1, minWidth: 0 }}>
            <Typography variant="subtitle1" sx={{ fontWeight: 800, letterSpacing: 0.3, lineHeight: 1.3 }}>
              {helpTab === "keyboard" ? "Keyboard controls" : "Xbox controller"}
            </Typography>
            <Typography variant="caption" sx={{ display: "block", mt: 0.35, opacity: 0.55, lineHeight: 1.4 }}>
              {helpTab === "keyboard"
                ? "WASD surge/yaw · Q/E sway · R/F pitch · arrows heave/roll · Space arm · 0 neutral"
                : "Left stick surge/yaw · right stick heave/roll · D-pad pitch/sway · X arm · B disarm"}
            </Typography>
          </Box>
          <IconButton
            size="small"
            aria-label="Close help"
            onClick={() => setHelpOpen(false)}
            sx={{ color: "rgba(255,255,255,0.65)", mt: -0.25 }}
          >
            <CloseIcon fontSize="small" />
          </IconButton>
        </DialogTitle>
        <DialogContent
          sx={{
            position: "relative",
            px: 0,
            pt: "0 !important",
            pb: 0,
            bgcolor: "#121820",
            overflow: "hidden",
          }}
        >
          <IconButton
            aria-label={helpTab === "keyboard" ? "Show Xbox map" : "Show Teleop map"}
            onClick={() => setHelpTab((v) => (v === "keyboard" ? "xbox" : "keyboard"))}
            sx={{
              position: "absolute",
              left: 4,
              top: "50%",
              transform: "translateY(-50%)",
              zIndex: 2,
              color: "rgba(255,255,255,0.85)",
              bgcolor: "rgba(0,0,0,0.35)",
              "&:hover": { bgcolor: "rgba(0,0,0,0.55)" },
            }}
          >
            <ChevronLeftIcon />
          </IconButton>
          <IconButton
            aria-label={helpTab === "keyboard" ? "Show Xbox map" : "Show Teleop map"}
            onClick={() => setHelpTab((v) => (v === "keyboard" ? "xbox" : "keyboard"))}
            sx={{
              position: "absolute",
              right: 4,
              top: "50%",
              transform: "translateY(-50%)",
              zIndex: 2,
              color: "rgba(255,255,255,0.85)",
              bgcolor: "rgba(0,0,0,0.35)",
              "&:hover": { bgcolor: "rgba(0,0,0,0.55)" },
            }}
          >
            <ChevronRightIcon />
          </IconButton>
          <Box
            sx={{
              px: 5.5,
              py: 2.5,
              display: "flex",
              justifyContent: "center",
              overflow: "auto",
              maxHeight: "min(70vh, 560px)",
            }}
          >
            {helpTab === "keyboard" ? (
              <KeyboardLayout
                pressed={pressedKeys}
                armed={armed}
                lightFlPct={lightPwmToPercent(lightPwm[0])}
                lightBlPct={lightPwmToPercent(lightPwm[1])}
                onAxisDown={onMouseAxisDown}
                onAxisUp={onMouseAxisUp}
                onArmClick={toggleArm}
                onNeutralClick={disarmAndNeutral}
                onLightFlUp={() => adjustLight("fl", LIGHT_STEP_PERCENT)}
                onLightFlDown={() => adjustLight("fl", -LIGHT_STEP_PERCENT)}
                onLightBlUp={() => adjustLight("bl", LIGHT_STEP_PERCENT)}
                onLightBlDown={() => adjustLight("bl", -LIGHT_STEP_PERCENT)}
              />
            ) : (
              <XboxControllerMap />
            )}
          </Box>
        </DialogContent>
      </Dialog>
    </Box>
  );
}
