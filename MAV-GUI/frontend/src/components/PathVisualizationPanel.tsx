import { useEffect, useMemo, useRef, useState, type PointerEvent as ReactPointerEvent } from "react";
import { Box, Button, IconButton, Stack, Typography } from "@mui/material";
import RefreshIcon from "@mui/icons-material/Refresh";
import CenterFocusStrongIcon from "@mui/icons-material/CenterFocusStrong";
import DeleteSweepIcon from "@mui/icons-material/DeleteSweep";
import ROSLIB from "roslib";
import { extractNumericSeries } from "../ros/plotExtract";
import { getTopicTypeViaRosapi, normalizeRoslibMessageType } from "../ros/rosbridgeTopic";
import { OdometryPosePanel } from "./OdometryPosePanel";

type ApiFetch = (path: string, init?: RequestInit) => Promise<Response>;

type Props = {
  topics: string[];
  getRos: () => any | null;
  apiFetch?: ApiFetch;
  /** Offline demo dashboard — synthetic path + mission points for UI check. */
  offlinePreview?: boolean;
  /** Xbox pad is armed (driving thrusters from the dashboard teleop panel). */
  xboxArmed?: boolean;
};

type StatusView = "checking" | "unknown" | "active" | "inactive";

type Plane = "xy" | "yz" | "xz";

type PointNed = { n: number; e: number; d: number };
/** Circle manoeuvre: NED centre + depth, radius (m), +1 clockwise / -1 counter-clockwise. */
type MissionCircle = { n: number; e: number; d: number; radius: number; direction: number };

/** Closed outline of the circle as NED points (a line in the side views, a circle from above). */
function circleOutline(c: MissionCircle, segments = 96): PointNed[] {
  const out: PointNed[] = [];
  for (let i = 0; i <= segments; i++) {
    const th = (2 * Math.PI * i) / segments;
    out.push({ n: c.n + c.radius * Math.cos(th), e: c.e + c.radius * Math.sin(th), d: c.d });
  }
  return out;
}

const MAX_POINTS = 2000;
const MIN_HALF_EXTENT_M = 5;
const ODOM_TOPIC = "/navigation/odometry";
/** Recorded-mission replay is published here (remapped) so it never collides with live nav. */
const REPLAY_ODOM_TOPIC = "/replay/odometry";

function pickPositionNed(series: Record<string, number>): PointNed | null {
  const x = series["pos.x"] ?? series["position.x"] ?? series["pose.pose.position.x"];
  const y = series["pos.y"] ?? series["position.y"] ?? series["pose.pose.position.y"];
  const z = series["pos.z"] ?? series["position.z"] ?? series["pose.pose.position.z"];
  if (![x, y, z].every((v) => typeof v === "number" && Number.isFinite(v))) return null;
  // navigation/odometry is already magnetic NED (x=N, y=E, z=D).
  return { n: x as number, e: y as number, d: z as number };
}

/** NED yaw (rad): 0 = North, + toward East. */
function pickYawRad(series: Record<string, number>): number | null {
  if (typeof series.yaw_deg === "number" && Number.isFinite(series.yaw_deg)) {
    return (series.yaw_deg * Math.PI) / 180;
  }
  if (typeof series.yaw === "number" && Number.isFinite(series.yaw)) {
    // Prefer degrees if magnitude looks like deg; else treat as rad.
    const v = series.yaw;
    return Math.abs(v) > Math.PI * 2.5 ? (v * Math.PI) / 180 : v;
  }
  return null;
}

function planeAxes(plane: Plane): {
  xKey: keyof PointNed;
  yKey: keyof PointNed;
  xLabel: string;
  yLabel: string;
  /** +1 = data +Y is screen-up; −1 = data +Y is screen-down (NED depth). */
  ySign: 1 | -1;
} {
  if (plane === "xy") {
    return { xKey: "e", yKey: "n", xLabel: "E (m)", yLabel: "N (m)", ySign: 1 };
  }
  if (plane === "yz") {
    // +D increases downward on the plot (NED).
    return { xKey: "e", yKey: "d", xLabel: "E (m)", yLabel: "D (m)", ySign: -1 };
  }
  return { xKey: "n", yKey: "d", xLabel: "N (m)", yLabel: "D (m)", ySign: -1 };
}

function dataHalfExtents(points: PointNed[], plane: Plane): { rx: number; ry: number } {
  const { xKey, yKey } = planeAxes(plane);
  let rx = MIN_HALF_EXTENT_M;
  let ry = MIN_HALF_EXTENT_M;
  for (const p of points) {
    rx = Math.max(rx, Math.abs(p[xKey]));
    ry = Math.max(ry, Math.abs(p[yKey]));
  }
  return { rx: Math.max(MIN_HALF_EXTENT_M, Math.ceil(rx + 1)), ry: Math.max(MIN_HALF_EXTENT_M, Math.ceil(ry + 1)) };
}

/** NED triad = XYZ colors: N=X red, E=Y green, D=Z blue */
const AXIS_N = "#e53935";
const AXIS_E = "#43a047";
const AXIS_D = "#1e88e5";

const CUBE_SIZE = 52;
const CUBE_HALF = CUBE_SIZE / 2;
const AXIS_LEN = 16; // clear stick-out past the cube (Fusion-like)

type CubeFaceId = "top" | "bottom" | "front" | "back" | "right" | "left";

/**
 * Cube local frame (CSS): +X = +N, +Y = +D (down), +Z = +E.
 * Shared triad origin = (−N, −D, −E) = top-left-back corner — the only corner where
 * +N, +E, +D all run along cube edges.
 *
 * Deep E-D rule (right-hand NED):
 *   Looking from +N onto the +N face ⇒ screen-right = −E  (E points LEFT).
 *   Looking from −N onto the −N face ⇒ screen-right = +E  (E points RIGHT).
 * So every E-D snap uses the −N face (rotY = 90) to match the plot (E→ D↓).
 * Opposite faces share that same camera so axes never flip.
 */
const FACE_META: Record<
  CubeFaceId,
  { label: string; plane: Plane; rotX: number; rotY: number; transform: string; shade: number }
> = {
  top: {
    label: "N-E",
    plane: "xy",
    rotX: -90,
    rotY: 90,
    transform: `rotateX(90deg) translateZ(${CUBE_HALF}px)`,
    shade: 0,
  },
  bottom: {
    label: "N-E",
    plane: "xy",
    rotX: -90,
    rotY: 90,
    transform: `rotateX(-90deg) translateZ(${CUBE_HALF}px)`,
    shade: 2,
  },
  front: {
    label: "N-D",
    plane: "xz",
    rotX: 0,
    rotY: 0,
    transform: `translateZ(${CUBE_HALF}px)`,
    shade: 1,
  },
  back: {
    label: "N-D",
    plane: "xz",
    rotX: 0,
    rotY: 0,
    transform: `rotateY(180deg) translateZ(${CUBE_HALF}px)`,
    shade: 2,
  },
  // +N face mesh (ISO “right”); click still snaps to −N camera so E→.
  right: {
    label: "E-D",
    plane: "yz",
    rotX: 0,
    rotY: 90,
    transform: `rotateY(90deg) translateZ(${CUBE_HALF}px)`,
    shade: 1,
  },
  // −N face mesh — contains triad origin; this is the E-D view we actually show.
  left: {
    label: "E-D",
    plane: "yz",
    rotX: 0,
    rotY: 90,
    transform: `rotateY(-90deg) translateZ(${CUBE_HALF}px)`,
    shade: 2,
  },
};

/** Canonical flat cameras per plane — always E→ / N→ with D↓ (or N↑ on N-E). */
const PLANE_SNAP: Record<Plane, { rotX: number; rotY: number }> = {
  xy: { rotX: -90, rotY: 90 },
  xz: { rotX: 0, rotY: 0 },
  yz: { rotX: 0, rotY: 90 }, // −N look → E→ D↓
};

function shortestAngleDelta(from: number, to: number): number {
  return ((((to - from) % 360) + 540) % 360) - 180;
}

/** A view within this many degrees of a canonical plane camera counts as "flat" everywhere (cube, plot, labels). */
const FLAT_TOL_DEG = 1;
/** Releasing an orbit drag within this many degrees of a flat view snaps to it exactly. */
const SNAP_TOL_DEG = 5;

/** Nearest quarter-turn roll (flat views only exist at 0/90/180/270° roll). */
function snapRoll(roll: number | undefined): number {
  return Math.round((roll ?? 0) / 90) * 90;
}

function flatOffsetDeg(rot: Rot, plane: Plane): number {
  const t = PLANE_SNAP[plane];
  const r = rot.roll ?? 0;
  return Math.max(
    Math.abs(shortestAngleDelta(rot.rotX, t.rotX)),
    Math.abs(shortestAngleDelta(rot.rotY, t.rotY)),
    Math.abs(shortestAngleDelta(r, snapRoll(r))),
  );
}

/** Orbit update for a screen drag (dx, dy px); drag follows the screen even when the view is rolled. */
function orbitByDrag(r: Rot, dx: number, dy: number, degPerPx: number): Rot {
  const rl = (((r.roll ?? 0) % 360) * Math.PI) / 180;
  const c = Math.cos(rl);
  const sn = Math.sin(rl);
  const px = dx * c + dy * sn;
  const py = -dx * sn + dy * c;
  return {
    rotX: Math.max(-90, Math.min(90, r.rotX - py * degPerPx)),
    rotY: r.rotY + px * degPerPx,
    roll: r.roll ?? 0,
  };
}

function isFlatSnap(rot: Rot, plane: Plane): boolean {
  return flatOffsetDeg(rot, plane) < FLAT_TOL_DEG;
}

const ALL_PLANES: Plane[] = ["xy", "xz", "yz"];

/** Closest flat view (plane + quarter-turn roll) within `SNAP_TOL_DEG`, else null. */
function nearestFlatView(rot: Rot): { plane: Plane; target: Rot; offset: number } | null {
  let best: Plane | null = null;
  let bestOff = SNAP_TOL_DEG;
  for (const p of ALL_PLANES) {
    const off = flatOffsetDeg(rot, p);
    if (off <= bestOff) {
      best = p;
      bestOff = off;
    }
  }
  if (!best) return null;
  return { plane: best, target: { ...PLANE_SNAP[best], roll: snapRoll(rot.roll) }, offset: bestOff };
}

const PLANE_NAME: Record<Plane, string> = { xy: "N-E", xz: "N-D", yz: "E-D" };

type FlatAxisSpec = { letter: string; color: string };
type FlatIntoSpec = FlatAxisSpec & { sense: "toward" | "away" };
type ScreenCorner = "tl" | "tr" | "bl" | "br";
type ScreenDir = "up" | "down" | "left" | "right";

/**
 * Flat triad = path-plot axes from ONE origin on the face that contains the
 * 3D triad corner (−N,−D,−E):
 *   N-E: BL — N↑ E→ , D away
 *   N-D: TL — N→ D↓ , E toward
 *   E-D: TL — E→ D↓ , N away   ← never E← (that only happens from +N)
 */
function flatTriadForPlane(plane: Plane): {
  origin: ScreenCorner;
  axisA: FlatAxisSpec & { dir: ScreenDir };
  axisB: FlatAxisSpec & { dir: ScreenDir };
  into: FlatIntoSpec;
  label: string;
} {
  const N = { letter: "N", color: AXIS_N };
  const E = { letter: "E", color: AXIS_E };
  const D = { letter: "D", color: AXIS_D };

  if (plane === "xy") {
    return {
      label: "N-E",
      origin: "bl",
      axisA: { ...N, dir: "up" },
      axisB: { ...E, dir: "right" },
      into: { ...D, sense: "away" },
    };
  }
  if (plane === "xz") {
    return {
      label: "N-D",
      origin: "tl",
      axisA: { ...N, dir: "right" },
      axisB: { ...D, dir: "down" },
      into: { ...E, sense: "toward" },
    };
  }
  return {
    label: "E-D",
    origin: "tl",
    axisA: { ...E, dir: "right" },
    axisB: { ...D, dir: "down" },
    into: { ...N, sense: "away" },
  };
}

function faceFill(shade: number, active: boolean, hovered: boolean): string {
  // Fusion-like light gray faces with soft shade variation
  if (active) return "rgba(210, 228, 245, 0.95)";
  if (hovered) return "rgba(230, 236, 242, 0.98)";
  const bases = [
    "rgba(236, 239, 241, 0.94)", // lightest (top)
    "rgba(224, 228, 232, 0.94)",
    "rgba(210, 214, 218, 0.94)", // darkest
  ];
  return bases[Math.min(2, shade)] ?? bases[1];
}

/** Fusion-style CSS 3D NED ViewCube — drag to orbit, click face to snap (rotation shared with the plot). */
function NedViewCube({
  plane,
  rot,
  onRotChange,
  onRotEnd,
  onRoll,
  onSelect,
}: {
  plane: Plane;
  rot: Rot;
  onRotChange: (r: Rot) => void;
  /** Orbit drag finished (used for magnetic snap to flat views). */
  onRotEnd?: () => void;
  /** Quarter-turn roll (90° clockwise in the screen plane). */
  onRoll?: () => void;
  onSelect: (p: Plane) => void;
}) {
  const wrapRef = useRef<HTMLDivElement | null>(null);
  const rotRef = useRef(rot);
  rotRef.current = rot;
  const [hoverFace, setHoverFace] = useState<CubeFaceId | null>(null);
  const [dragging, setDragging] = useState(false);
  const dragRef = useRef<{
    active: boolean;
    moved: boolean;
    lastX: number;
    lastY: number;
    pointerId: number | null;
    face: CubeFaceId | null;
  }>({ active: false, moved: false, lastX: 0, lastY: 0, pointerId: null, face: null });

  const beginPointer = (e: ReactPointerEvent, face: CubeFaceId | null) => {
    if (e.button !== 0) return;
    e.stopPropagation();
    e.preventDefault();
    dragRef.current = {
      active: true,
      moved: false,
      lastX: e.clientX,
      lastY: e.clientY,
      pointerId: e.pointerId,
      face,
    };
    setDragging(true);
    try {
      wrapRef.current?.setPointerCapture(e.pointerId);
    } catch {
      // ignore
    }
  };

  const onPointerMove = (e: ReactPointerEvent) => {
    if (!dragRef.current.active) return;
    const dx = e.clientX - dragRef.current.lastX;
    const dy = e.clientY - dragRef.current.lastY;
    if (!dragRef.current.moved && Math.hypot(dx, dy) > 4) dragRef.current.moved = true;
    if (!dragRef.current.moved) return;
    dragRef.current.lastX = e.clientX;
    dragRef.current.lastY = e.clientY;
    const next = orbitByDrag(rotRef.current, dx, dy, 0.45);
    rotRef.current = next;
    onRotChange(next);
  };

  const endDrag = (e: ReactPointerEvent) => {
    if (!dragRef.current.active) return;
    if (dragRef.current.pointerId != null && e.pointerId !== dragRef.current.pointerId) return;
    const { moved, face } = dragRef.current;
    dragRef.current.active = false;
    dragRef.current.pointerId = null;
    setDragging(false);
    try {
      wrapRef.current?.releasePointerCapture(e.pointerId);
    } catch {
      // ignore
    }
    if (!moved && face) {
      const meta = FACE_META[face];
      // Always the canonical plane camera (E-D → rotY 90, never the +N / E← view).
      onSelect(meta.plane);
    } else if (moved) {
      onRotEnd?.();
    }
  };

  const faceIds = Object.keys(FACE_META) as CubeFaceId[];
  // "Flat" for the cube = looking straight at a face; the in-plane roll is ignored so the cube,
  // triad and markers stay in flat mode (and turn rigidly) all the way through a roll animation.
  const flatPlane = ALL_PLANES.find((p) => flatOffsetDeg({ ...rot, roll: 0 }, p) < FLAT_TOL_DEG) ?? null;
  const flat = flatPlane !== null;
  const flatTriad = flatPlane ? flatTriadForPlane(flatPlane) : null;

  // Roll arrow: a quarter-circle arc centred ON the cube's top-right corner (default view), wrapping
  // from the top edge round to the right edge. It is only offered in flat plane views (roll ignored,
  // so it stays through the roll animation) and is rigid: the corner rotates about the cube centre
  // with the roll, and the arrow rotates about that corner.
  const planeFlat = flat;
  // The arrow sits on the corner diagonally opposite the triad origin, i.e. the corner between the
  // two axis arrowheads (N-E: top-right, N-D / E-D: bottom-right at roll 0). The arc is drawn for the
  // top-right corner, so a corner reached by turning k quarter-turns clockwise from there uses k × 90°.
  const OPPOSITE: Record<ScreenCorner, ScreenCorner> = { tl: "br", tr: "bl", bl: "tr", br: "tl" };
  const CORNER_ANGLE: Record<ScreenCorner, number> = { tr: 0, br: 90, bl: 180, tl: 270 };
  const baseAngle = flatPlane ? CORNER_ANGLE[OPPOSITE[flatTriadForPlane(flatPlane).origin]] : 0;
  const arrowDeg = baseAngle + (rot.roll ?? 0);
  const rollRad = (arrowDeg * Math.PI) / 180;
  // Corner (26, -26) from the cube centre (60, 60), rotated clockwise by baseAngle + roll.
  const cornerX = 60 + 26 * Math.cos(rollRad) + 26 * Math.sin(rollRad);
  const cornerY = 60 + 26 * Math.sin(rollRad) - 26 * Math.cos(rollRad);

  return (
    <Box
      ref={wrapRef}
      title="NED ViewCube — drag to rotate, click a face"
      onPointerDown={(e) => {
        const t = e.target as HTMLElement;
        if (t.closest?.("[data-face],[data-roll]")) return;
        beginPointer(e, null);
      }}
      onPointerMove={onPointerMove}
      onPointerUp={endDrag}
      onPointerCancel={endDrag}
      onLostPointerCapture={() => {
        dragRef.current.active = false;
        setDragging(false);
      }}
      sx={{
        position: "relative",
        width: 120,
        height: 120,
        userSelect: "none",
        cursor: dragging ? "grabbing" : "grab",
        touchAction: "none",
      }}
    >
      <Box
        sx={{
          position: "absolute",
          inset: 0,
          // Orthographic when flat: no foreshortened “N up / E on the wrong corner”.
          perspective: flat ? undefined : "420px",
          perspectiveOrigin: "50% 50%",
          filter: "drop-shadow(0 2px 6px rgba(0,0,0,0.35))",
        }}
      >
        <Box
          sx={{
            position: "relative",
            width: "100%",
            height: "100%",
            transformStyle: "preserve-3d",
            transform: `rotateZ(${rot.roll ?? 0}deg) rotateX(${rot.rotX}deg) rotateY(${rot.rotY}deg)`,
          }}
        >
          {faceIds.map((id) => {
            const meta = FACE_META[id];
            const active = meta.plane === plane;
            const hovered = hoverFace === id;
            return (
              <Box
                key={id}
                component="button"
                type="button"
                data-face={id}
                onPointerDown={(e) => beginPointer(e, id)}
                onPointerEnter={() => setHoverFace(id)}
                onPointerLeave={() => setHoverFace((h) => (h === id ? null : h))}
                sx={{
                  position: "absolute",
                  left: "50%",
                  top: "50%",
                  width: CUBE_SIZE,
                  height: CUBE_SIZE,
                  ml: `${-CUBE_HALF}px`,
                  mt: `${-CUBE_HALF}px`,
                  transform: meta.transform,
                  border: active ? "1.5px solid #546e7a" : "1px solid rgba(120,130,140,0.85)",
                  borderRadius: "2px",
                  bgcolor: faceFill(meta.shade, active, hovered),
                  color: active ? "#1565c0" : "#455a64",
                  fontWeight: 700,
                  fontSize: 9,
                  fontFamily: '"Segoe UI", "Helvetica Neue", Arial, sans-serif',
                  letterSpacing: 0.4,
                  display: "flex",
                  alignItems: "center",
                  justifyContent: "center",
                  backfaceVisibility: "hidden",
                  boxShadow: active
                    ? "inset 0 0 0 1px rgba(25,118,210,0.35)"
                    : "inset 0 1px 0 rgba(255,255,255,0.65), inset 0 -1px 0 rgba(0,0,0,0.06)",
                  cursor: "inherit",
                  p: 0,
                  outline: "none",
                  WebkitTapHighlightColor: "transparent",
                  transition: "background-color 80ms ease",
                  "&:hover": {
                    bgcolor: faceFill(meta.shade, active, true),
                  },
                }}
              >
                {meta.label}
              </Box>
            );
          })}
        </Box>
      </Box>

      {/* Screen-projected triad — solid outward arrows (not CSS mesh cones) */}
      {!flat && <EdgeAxisTriad rotX={rot.rotX} rotY={rot.rotY} roll={rot.roll ?? 0} />}

      {flatTriad && (
        <FlatEdgeAxisOverlay
          origin={flatTriad.origin}
          axisA={flatTriad.axisA}
          axisB={flatTriad.axisB}
          into={flatTriad.into}
          roll={rot.roll ?? 0}
        />
      )}

      {onRoll && planeFlat && (
        <Box
          component="button"
          type="button"
          data-roll="true"
          aria-label="Rotate view 90 degrees clockwise"
          title="Rotate view 90° clockwise (in the same plane)"
          onPointerDown={(e) => e.stopPropagation()}
          onClick={onRoll}
          sx={{
            position: "absolute",
            // Icon box 28×28 with the arc centre at (8, 18) → that point sits exactly on the corner.
            left: cornerX - 8,
            top: cornerY - 18,
            zIndex: 4,
            width: 28,
            height: 28,
            p: 0,
            border: "none",
            bgcolor: "transparent",
            color: "rgba(255,255,255,0.78)",
            cursor: "pointer",
            outline: "none",
            // Only the arrow itself is clickable — never the cube face under the icon box.
            pointerEvents: "none",
            transition: "color 100ms ease",
            "&:hover": { color: "#fff" },
          }}
        >
          <svg
            width={28}
            height={28}
            viewBox="0 0 28 28"
            fill="none"
            style={{
              display: "block",
              overflow: "visible",
              transformOrigin: "8px 18px",
              transform: `rotate(${arrowDeg}deg)`,
            }}
          >
            {/* Quarter-circle centred on the corner: tail beside the top edge → head beside the right edge. */}
            <path d="M8.00 8.00 A10 10 0 0 1 17.78 20.08" stroke="currentColor" strokeWidth={2.2} strokeLinecap="round" />
            <path d="M21.89 20.95 L16.33 26.93 L13.67 19.21 Z" fill="currentColor" stroke="currentColor" strokeWidth={0.8} strokeLinejoin="round" />
            {/* Generous invisible hit area along the arrow. */}
            <path
              d="M8.00 8.00 A10 10 0 0 1 17.78 20.08"
              stroke="transparent"
              strokeWidth={12}
              strokeLinecap="round"
              pointerEvents="stroke"
              style={{ pointerEvents: "stroke" }}
            />
          </svg>
        </Box>
      )}
    </Box>
  );
}

function cornerXY(corner: ScreenCorner, cx: number, cy: number, h: number) {
  return {
    x: corner === "tl" || corner === "bl" ? cx - h : cx + h,
    y: corner === "tl" || corner === "tr" ? cy - h : cy + h,
  };
}

/** One shared origin → two edge axes (full edge + tip) + into/out mark at origin. */
function FlatEdgeAxisOverlay({
  origin,
  axisA,
  axisB,
  into,
  roll = 0,
}: {
  origin: ScreenCorner;
  axisA: FlatAxisSpec & { dir: ScreenDir };
  axisB: FlatAxisSpec & { dir: ScreenDir };
  into: FlatIntoSpec;
  /** Continuous screen roll (deg, clockwise): the whole drawing turns rigidly, letters stay upright. */
  roll?: number;
}) {
  const out = AXIS_LEN;
  const edge = CUBE_SIZE;
  const total = edge + out;
  const t = 2;
  const labelSx = {
    fontSize: 11,
    fontWeight: 800,
    lineHeight: 1,
    textShadow: "0 0 4px #000, 0 1px 2px #000",
  } as const;
  const cx = 60;
  const cy = 60;
  const h = CUBE_HALF;
  const o = cornerXY(origin, cx, cy, h);

  function EdgeAxis({ letter, color, dir }: FlatAxisSpec & { dir: ScreenDir }) {
    const stem =
      dir === "right"
        ? { left: 0, top: -t / 2, width: total, height: t }
        : dir === "left"
          ? { left: -total, top: -t / 2, width: total, height: t }
          : dir === "down"
            ? { left: -t / 2, top: 0, width: t, height: total }
            : { left: -t / 2, top: -total, width: t, height: total };

    const head =
      dir === "right"
        ? {
            left: total - 1,
            top: -4,
            borderTop: "4px solid transparent",
            borderBottom: "4px solid transparent",
            borderLeft: `7px solid ${color}`,
          }
        : dir === "left"
          ? {
              left: -total - 6,
              top: -4,
              borderTop: "4px solid transparent",
              borderBottom: "4px solid transparent",
              borderRight: `7px solid ${color}`,
            }
          : dir === "down"
            ? {
                left: -4,
                top: total - 1,
                borderLeft: "4px solid transparent",
                borderRight: "4px solid transparent",
                borderTop: `7px solid ${color}`,
              }
            : {
                left: -4,
                top: -total - 6,
                borderLeft: "4px solid transparent",
                borderRight: "4px solid transparent",
                borderBottom: `7px solid ${color}`,
              };

    // Label centre (relative to the axis origin).
    const labelPos =
      dir === "right"
        ? { left: total + 10, top: 0 }
        : dir === "left"
          ? { left: -total - 12, top: 0 }
          : dir === "down"
            ? { left: 0, top: total + 17.5 }
            : { left: 0, top: -total - 10.5 };

    return (
      <Box sx={{ position: "absolute", left: o.x, top: o.y, width: 0, height: 0 }}>
        <Box
          sx={{
            position: "absolute",
            ...stem,
            borderRadius: "1px",
            background: `linear-gradient(${
              dir === "right" ? "90deg" : dir === "left" ? "270deg" : dir === "down" ? "180deg" : "0deg"
            }, ${color}55 0%, ${color}55 ${edge}px, ${color} ${edge}px)`,
          }}
        />
        <Box sx={{ position: "absolute", width: 0, height: 0, ...head }} />
        <Box sx={{ position: "absolute", width: 0, height: 0, ...labelPos, transform: `rotate(${-roll}deg)` }}>
          <Box
            component="span"
            sx={{ position: "absolute", left: 0, top: 0, transform: "translate(-50%, -50%)", whiteSpace: "nowrap", color, ...labelSx }}
          >
            {letter}
          </Box>
        </Box>
      </Box>
    );
  }

  return (
    <Box
      sx={{
        position: "absolute",
        inset: 0,
        pointerEvents: "none",
        zIndex: 2,
        transformOrigin: "60px 60px",
        transform: `rotate(${roll}deg)`,
      }}
    >
      <EdgeAxis {...axisA} />
      <EdgeAxis {...axisB} />

      {/* Into/out of page at the same origin */}
      <Box sx={{ position: "absolute", left: o.x, top: o.y, width: 0, height: 0 }}>
        <Box sx={{ position: "absolute", left: origin.endsWith("l") ? -20 : 6, top: origin.startsWith("t") ? -20 : 6 }}>
          {/* ⊙ = axis points out of the screen (toward you) · ⊗ = into the screen (away) */}
          <svg
            width={16}
            height={16}
            viewBox="0 0 16 16"
            style={{ position: "absolute", left: -2, top: -2, overflow: "visible", filter: "drop-shadow(0 0 2px #000)" }}
          >
            <circle cx={8} cy={8} r={6.5} fill="rgba(0,0,0,0.35)" stroke={into.color} strokeWidth={1.8} />
            {into.sense === "toward" ? (
              <circle cx={8} cy={8} r={2.4} fill={into.color} />
            ) : (
              <path
                d="M4.6 4.6 L11.4 11.4 M11.4 4.6 L4.6 11.4"
                stroke={into.color}
                strokeWidth={1.9}
                strokeLinecap="round"
              />
            )}
          </svg>
          <Box sx={{ position: "absolute", left: 22, top: 10.5, width: 0, height: 0, transform: `rotate(${-roll}deg)` }}>
            <Box
              component="span"
              sx={{ position: "absolute", left: 0, top: 0, transform: "translate(-50%, -50%)", color: into.color, ...labelSx }}
            >
              {into.letter}
            </Box>
          </Box>
        </Box>
      </Box>
    </Box>
  );
}

/**
 * Project cube-local point through the same rotateX/rotateY + perspective
 * as the CSS ViewCube, into the 120×120 overlay.
 */
function projectCubePoint(
  x: number,
  y: number,
  z: number,
  rotXDeg: number,
  rotYDeg: number,
  cx: number,
  cy: number,
  perspective: number,
  rollDeg = 0,
): { x: number; y: number; depth: number } {
  const ry = (rotYDeg * Math.PI) / 180;
  const rx = (rotXDeg * Math.PI) / 180;
  // CSS `rotateX(rx) rotateY(ry)` → apply Ry first, then Rx
  const x1 = x * Math.cos(ry) + z * Math.sin(ry);
  const z1 = -x * Math.sin(ry) + z * Math.cos(ry);
  const y1 = y;
  const y2 = y1 * Math.cos(rx) - z1 * Math.sin(rx);
  const z2 = y1 * Math.sin(rx) + z1 * Math.cos(rx);
  // Screen roll (clockwise) around the view axis, same as CSS `rotateZ` on the cube.
  const rl = (rollDeg * Math.PI) / 180;
  const x2 = x1 * Math.cos(rl) - y2 * Math.sin(rl);
  const y3 = x1 * Math.sin(rl) + y2 * Math.cos(rl);
  const d = perspective / (perspective - z2);
  return { x: cx + x2 * d, y: cy + y3 * d, depth: z2 };
}

function shadeHex(hex: string, factor: number): string {
  const n = hex.replace("#", "");
  const r = Math.round(Math.min(255, parseInt(n.slice(0, 2), 16) * factor));
  const g = Math.round(Math.min(255, parseInt(n.slice(2, 4), 16) * factor));
  const b = Math.round(Math.min(255, parseInt(n.slice(4, 6), 16) * factor));
  return `rgb(${r},${g},${b})`;
}

/** One outward arrow: shaded cylinder shaft + cone tip with round base. */
function SvgAxisArrow({
  x1,
  y1,
  x2,
  y2,
  color,
  letter,
  edgeLen,
  totalLen,
  gradId,
}: {
  x1: number;
  y1: number;
  x2: number;
  y2: number;
  color: string;
  letter: string;
  edgeLen: number;
  totalLen: number;
  gradId: string;
}) {
  const dx = x2 - x1;
  const dy = y2 - y1;
  const len = Math.hypot(dx, dy) || 1;
  const ux = dx / len;
  const uy = dy / len;
  const px = -uy;
  const py = ux;

  const coneLen = Math.min(16, len * 0.28);
  const coneW = 7;
  const shaftW = 3.6;
  const shaftEnd = Math.max(0, len - coneLen);
  const edgeAlong = Math.min(shaftEnd, (edgeLen / totalLen) * len);

  const shaftPoly = (from: number, to: number) => {
    const ax = x1 + ux * from;
    const ay = y1 + uy * from;
    const bx = x1 + ux * to;
    const by = y1 + uy * to;
    const hw = shaftW / 2;
    return `${ax + px * hw},${ay + py * hw} ${bx + px * hw},${by + py * hw} ${bx - px * hw},${by - py * hw} ${ax - px * hw},${ay - py * hw}`;
  };

  const tipX = x2;
  const tipY = y2;
  const baseX = x1 + ux * shaftEnd;
  const baseY = y1 + uy * shaftEnd;
  // Wide at shaft end → point at far tip (outward)
  const cone = `${baseX + px * coneW},${baseY + py * coneW} ${tipX},${tipY} ${baseX - px * coneW},${baseY - py * coneW}`;

  // Small elliptical tube end (not as wide as the cone) so the tip reads as a cone, not inverted
  const ellRx = shaftW * 1.05;
  const ellRy = Math.max(1.4, shaftW * 0.55);
  const ellAngle = (Math.atan2(uy, ux) * 180) / Math.PI;

  const labelX = tipX + ux * 10;
  const labelY = tipY + uy * 10;

  // Gradient axis across the shaft (perpendicular) → cylinder lighting
  const g0x = baseX - px * shaftW;
  const g0y = baseY - py * shaftW;
  const g1x = baseX + px * shaftW;
  const g1y = baseY + py * shaftW;

  return (
    <g>
      <defs>
        <linearGradient id={`${gradId}-shaft`} gradientUnits="userSpaceOnUse" x1={g0x} y1={g0y} x2={g1x} y2={g1y}>
          <stop offset="0%" stopColor={shadeHex(color, 0.55)} />
          <stop offset="45%" stopColor={shadeHex(color, 1.05)} />
          <stop offset="100%" stopColor={shadeHex(color, 0.45)} />
        </linearGradient>
        <linearGradient id={`${gradId}-cone`} gradientUnits="userSpaceOnUse" x1={g0x} y1={g0y} x2={g1x} y2={g1y}>
          <stop offset="0%" stopColor={shadeHex(color, 0.5)} />
          <stop offset="40%" stopColor={shadeHex(color, 1.1)} />
          <stop offset="100%" stopColor={shadeHex(color, 0.4)} />
        </linearGradient>
      </defs>

      {edgeAlong > 1 && (
        <polygon points={shaftPoly(0, edgeAlong)} fill={`url(#${gradId}-shaft)`} opacity={0.5} />
      )}
      <polygon points={shaftPoly(Math.max(0, edgeAlong - 0.5), shaftEnd)} fill={`url(#${gradId}-shaft)`} />

      {/* Round collar where cylinder meets cone */}
      <ellipse
        cx={baseX}
        cy={baseY}
        rx={ellRx}
        ry={ellRy}
        transform={`rotate(${ellAngle} ${baseX} ${baseY})`}
        fill={shadeHex(color, 0.62)}
        stroke={shadeHex(color, 0.35)}
        strokeWidth={0.4}
      />

      {/* Cone tip pointing outward */}
      <polygon points={cone} fill={`url(#${gradId}-cone)`} stroke={shadeHex(color, 0.35)} strokeWidth={0.35} strokeLinejoin="round" />

      <text
        x={labelX}
        y={labelY}
        fill={color}
        fontSize={11}
        fontWeight={800}
        fontFamily='"Segoe UI", "Helvetica Neue", Arial, sans-serif'
        textAnchor="middle"
        dominantBaseline="middle"
        style={{ paintOrder: "stroke", stroke: "#000", strokeWidth: 2.5, strokeLinejoin: "round" }}
      >
        {letter}
      </text>
    </g>
  );
}

/**
 * 3D triad drawn in screen space from ONE origin (−N,−D,−E).
 * Always a proper outward shaft + cone tip (CSS 3D cones were collapsing).
 */
function EdgeAxisTriad({ rotX, rotY, roll = 0 }: { rotX: number; rotY: number; roll?: number }) {
  const h = CUBE_HALF;
  const edge = CUBE_SIZE;
  const total = edge + AXIS_LEN;
  const cx = 60;
  const cy = 60;
  const persp = 420;

  const o = projectCubePoint(-h, -h, -h, rotX, rotY, cx, cy, persp, roll);
  const nTip = projectCubePoint(-h + total, -h, -h, rotX, rotY, cx, cy, persp, roll);
  const eTip = projectCubePoint(-h, -h, -h + total, rotX, rotY, cx, cy, persp, roll);
  const dTip = projectCubePoint(-h, -h + total, -h, rotX, rotY, cx, cy, persp, roll);

  // Painter's algorithm: farther axes first
  const axes = [
    { tip: nTip, color: AXIS_N, letter: "N" },
    { tip: eTip, color: AXIS_E, letter: "E" },
    { tip: dTip, color: AXIS_D, letter: "D" },
  ].sort((a, b) => a.tip.depth - b.tip.depth);

  return (
    <Box
      component="svg"
      viewBox="0 0 120 120"
      sx={{
        position: "absolute",
        inset: 0,
        width: 120,
        height: 120,
        pointerEvents: "none",
        overflow: "visible",
        zIndex: 2,
      }}
    >
      {axes.map((a) => (
        <SvgAxisArrow
          key={a.letter}
          x1={o.x}
          y1={o.y}
          x2={a.tip.x}
          y2={a.tip.y}
          color={a.color}
          letter={a.letter}
          edgeLen={edge}
          totalLen={total}
          gradId={`axis-${a.letter}`}
        />
      ))}
    </Box>
  );
}

/** Fixed-pixel axis arrow at the plot origin (does not scale with zoom). */
function plotAxisArrow(
  ox: number,
  oy: number,
  dx: number,
  dy: number,
  color: string,
  letter: string,
  lenPx: number,
) {
  const L = Math.hypot(dx, dy) || 1;
  const ux = dx / L;
  const uy = dy / L;
  const px = -uy;
  const py = ux;
  const coneLen = 10;
  const coneW = 5;
  const shaftW = 2.8;
  const shaftEnd = lenPx - coneLen;
  const tipX = ox + ux * lenPx;
  const tipY = oy + uy * lenPx;
  const baseX = ox + ux * shaftEnd;
  const baseY = oy + uy * shaftEnd;
  const hw = shaftW / 2;
  const shaft = `${ox + px * hw},${oy + py * hw} ${baseX + px * hw},${baseY + py * hw} ${baseX - px * hw},${baseY - py * hw} ${ox - px * hw},${oy - py * hw}`;
  const cone = `${baseX + px * coneW},${baseY + py * coneW} ${tipX},${tipY} ${baseX - px * coneW},${baseY - py * coneW}`;
  const lx = tipX + ux * 10;
  const ly = tipY + uy * 10;
  return (
    <g key={letter}>
      <polygon points={shaft} fill={color} />
      <polygon points={cone} fill={color} stroke={color} strokeWidth={0.4} strokeLinejoin="round" />
      <text
        x={lx}
        y={ly}
        fill={color}
        fontSize={11}
        fontWeight={800}
        fontFamily='"Segoe UI", "Helvetica Neue", Arial, sans-serif'
        textAnchor="middle"
        dominantBaseline="middle"
        style={{ paintOrder: "stroke", stroke: "#000", strokeWidth: 2.2, strokeLinejoin: "round" }}
      >
        {letter}
      </text>
    </g>
  );
}

/** Camera orientation. `roll` = screen-plane rotation (deg, clockwise), applied last. */
type Rot = { rotX: number; rotY: number; roll?: number };

/**
 * Orthographic camera matching the CSS ViewCube (`rotateZ(roll) rotateX(rotX) rotateY(rotY)`).
 * World NED → cube local: x = N, y = D (down), z = E.
 * Flat snaps reproduce the 2D plots: N-E (N↑ E→), N-D (N→ D↓), E-D (E→ D↓).
 */
function makeCam(rot: Rot) {
  const ry = (rot.rotY * Math.PI) / 180;
  const rx = (rot.rotX * Math.PI) / 180;
  const cry = Math.cos(ry);
  const sry = Math.sin(ry);
  const crx = Math.cos(rx);
  const srx = Math.sin(rx);
  const rl = (((rot.roll ?? 0) % 360) * Math.PI) / 180;
  const crl = Math.cos(rl);
  const srl = Math.sin(rl);
  /** NED point (metres) → screen offset (x right, y down) + depth (+ toward viewer). */
  const project = (n: number, e: number, d: number) => {
    const x = n;
    const y = d;
    const z = e;
    const x1 = x * cry + z * sry;
    const z1 = -x * sry + z * cry;
    const y2 = y * crx - z1 * srx;
    const z2 = y * srx + z1 * crx;
    // Screen roll (clockwise, y-down) around the view axis; depth unchanged.
    return { x: x1 * crl - y2 * srl, y: x1 * srl + y2 * crl, z: z2 };
  };
  /** Inverse of `project` for a screen-space vector (+ depth sz) → NED delta. */
  const unproject = (sxRolled: number, syRolled: number, sz = 0): PointNed => {
    // Undo the screen roll first.
    const sx = sxRolled * crl + syRolled * srl;
    const sy = -sxRolled * srl + syRolled * crl;
    const y1 = sy * crx + sz * srx;
    const z1 = -sy * srx + sz * crx;
    const x1 = sx;
    const x = x1 * cry - z1 * sry;
    const z = x1 * sry + z1 * cry;
    return { n: x, e: z, d: y1 };
  };
  return { project, unproject };
}

type Cam = ReturnType<typeof makeCam>;

const GRID_STEPS = [1, 2, 5, 10, 20, 50, 100, 200, 500, 1000];

function pickGridStep(pxPerM: number): number {
  for (const s of GRID_STEPS) if (s * pxPerM >= 14) return s;
  return GRID_STEPS[GRID_STEPS.length - 1]!;
}

function planeNormalKey(plane: Plane): keyof PointNed {
  return plane === "xy" ? "d" : plane === "xz" ? "e" : "n";
}

/**
 * NED axes at the world origin — fixed screen length (ignores zoom), foreshortened
 * with the camera; an axis pointing into the screen is hidden (flat views show 2).
 */
function OriginAxesOverlay({ ox, oy, cam }: { ox: number; oy: number; cam: Cam }) {
  const full = 52;
  const minLen = 20; // never let an axis shrink below a readable arrow
  const flatEps = Math.sin((FLAT_TOL_DEG * Math.PI) / 180); // same tolerance as the flat view
  const dotBelow = 0.12; // projected length (0..1) below which the axis points at/away from the viewer
  const axes = [
    { letter: "N", color: AXIS_N, v: cam.project(1, 0, 0) },
    { letter: "E", color: AXIS_E, v: cam.project(0, 1, 0) },
    { letter: "D", color: AXIS_D, v: cam.project(0, 0, 1) },
  ]
    .map((a, i) => {
      const proj = Math.hypot(a.v.x, a.v.y);
      return { ...a, i, proj, lenPx: Math.max(minLen, full * proj) };
    })
    .sort((a, b) => a.v.z - b.v.z);

  return (
    <g pointerEvents="none">
      {axes.map((a) => {
        // Exactly axis-aligned (flat 90° view): the axis pointing into the screen is not shown.
        // It appears as soon as the view is rotated even slightly.
        if (a.proj < flatEps) return null;
        if (a.proj >= dotBelow) return plotAxisArrow(ox, oy, a.v.x, a.v.y, a.color, a.letter, a.lenPx);
        // Axis is (nearly) along the view direction: ring + label, fanned out so labels don't overlap.
        const ang = (Math.PI / 4) + a.i * ((2 * Math.PI) / 3);
        const lx = ox + Math.cos(ang) * 16;
        const ly = oy + Math.sin(ang) * 16;
        const towardViewer = a.v.z > 0;
        return (
          <g key={a.letter}>
            <circle cx={ox} cy={oy} r={7} fill="none" stroke={a.color} strokeWidth={2} />
            {towardViewer ? (
              <circle cx={ox} cy={oy} r={2.2} fill={a.color} />
            ) : (
              <path
                d={`M${ox - 3.5},${oy - 3.5} L${ox + 3.5},${oy + 3.5} M${ox + 3.5},${oy - 3.5} L${ox - 3.5},${oy + 3.5}`}
                stroke={a.color}
                strokeWidth={1.8}
              />
            )}
            <text
              x={lx}
              y={ly}
              fill={a.color}
              fontSize={11}
              fontWeight={800}
              fontFamily='"Segoe UI", "Helvetica Neue", Arial, sans-serif'
              textAnchor="middle"
              dominantBaseline="middle"
              style={{ paintOrder: "stroke", stroke: "#000", strokeWidth: 2.2, strokeLinejoin: "round" }}
            >
              {a.letter}
            </text>
          </g>
        );
      })}
      <circle cx={ox} cy={oy} r={2.5} fill="#fff" stroke="rgba(0,0,0,0.55)" strokeWidth={1} />
    </g>
  );
}

type GridPlotProps = {
  points: PointNed[];
  /** Plane the reference grid lies in (always N-E / xy for this visualizer). */
  plane: Plane;
  missionPoints?: PointNed[];
  /** Circle manoeuvre outline (dashed) when a circle mission is running. */
  missionCircle?: MissionCircle | null;
  /** Latest NED yaw (rad); heading arrow. */
  headingYawRad?: number | null;
  /** Replayed mission trail + heading (drawn yellow, independent of the live vehicle). */
  replayPoints?: PointNed[];
  replayHeadingYawRad?: number | null;
  /** Shared camera rotation (same as the ViewCube). */
  rot: Rot;
  onRotChange: (r: Rot) => void;
  /** Orbit drag finished (magnetic snap to flat views). */
  onRotEnd?: () => void;
  /**
   * Double-click / parent full reset: restore top-down N-E camera (and bump resetNonce to fit).
   * Must NOT be invoked from the resetNonce fit path — that caused a reset loop.
   */
  onResetView: () => void;
  /** Increment to reset zoom/pan only (toolbar "Reset view" / after onResetView). */
  resetNonce?: number;
};

const PX_PER_M_MIN = 2; // zoomed far out
const PX_PER_M_MAX = 400; // zoomed in
const PLOT_PAD = 28;
const ORBIT_DEG_PER_PX = 0.45; // same as the ViewCube

function NedGridPlot({
  points,
  plane,
  missionPoints = [],
  missionCircle = null,
  headingYawRad = null,
  replayPoints = [],
  replayHeadingYawRad = null,
  rot,
  onRotChange,
  onRotEnd,
  onResetView,
  resetNonce = 0,
}: GridPlotProps) {
  const wrapRef = useRef<HTMLDivElement | null>(null);
  const [size, setSize] = useState({ w: 800, h: 500 });
  /** Pixels per metre (scroll zoom). */
  const [pxPerM, setPxPerM] = useState<number | null>(null);
  /** World point (NED, m) at the centre of the view — orbit pivot + pan target. */
  const [tgt, setTgt] = useState<PointNed>({ n: 0, e: 0, d: 0 });
  const axes = planeAxes(plane);

  const sizeRef = useRef(size);
  sizeRef.current = size;
  const pointsRef = useRef(points);
  // Double-click fit covers the live path, the replayed path and the mission waypoints.
  const circlePts = missionCircle ? circleOutline(missionCircle) : [];
  pointsRef.current = points.concat(replayPoints, missionPoints, circlePts);
  const planeRef = useRef(plane);
  planeRef.current = plane;
  const rotRef = useRef(rot);
  rotRef.current = rot;
  const onRotChangeRef = useRef(onRotChange);
  onRotChangeRef.current = onRotChange;
  const onResetViewRef = useRef(onResetView);
  onResetViewRef.current = onResetView;
  const onRotEndRef = useRef(onRotEnd);
  onRotEndRef.current = onRotEnd;
  const resetFnRef = useRef<(() => void) | null>(null);
  const viewRef = useRef<{ pxPerM: number; tgt: PointNed }>({ pxPerM: 20, tgt: { n: 0, e: 0, d: 0 } });

  useEffect(() => {
    const el = wrapRef.current;
    if (!el) return;
    const ro = new ResizeObserver((entries) => {
      const cr = entries[0]?.contentRect;
      if (!cr) return;
      // Hidden tab (display: none) reports 0×0 — keep the last real size.
      if (cr.width < 1 || cr.height < 1) return;
      setSize({
        w: Math.max(120, Math.floor(cr.width)),
        h: Math.max(120, Math.floor(cr.height)),
      });
    });
    ro.observe(el);
    return () => ro.disconnect();
  }, []);

  // Fit once when size is known; keep pxPerM (grid resolution) across plane switches.
  useEffect(() => {
    if (pxPerM != null) return;
    const innerW = Math.max(40, size.w - PLOT_PAD * 2);
    const innerH = Math.max(40, size.h - PLOT_PAD * 2);
    if (innerW < 40 || innerH < 40) return;
    const ext = dataHalfExtents(points.concat(missionPoints, circlePts), plane);
    const fit = Math.min(innerW / (2 * ext.rx), innerH / (2 * ext.ry));
    setPxPerM(fit);
    viewRef.current = { pxPerM: fit, tgt: viewRef.current.tgt };
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [size.w, size.h, pxPerM, plane]);

  useEffect(() => {
    viewRef.current.pxPerM = pxPerM ?? viewRef.current.pxPerM;
    viewRef.current.tgt = tgt;
  }, [pxPerM, tgt]);

  // Toolbar "Reset view" bumps resetNonce → fit zoom/pan only (camera reset is handled by parent).
  useEffect(() => {
    if (resetNonce > 0) resetFnRef.current?.();
  }, [resetNonce]);

  const [dragMode, setDragMode] = useState<"orbit" | "pan" | null>(null);
  const dragRef = useRef<{
    mode: "orbit" | "pan" | null;
    lastX: number;
    lastY: number;
    pointerId: number | null;
  }>({ mode: null, lastX: 0, lastY: 0, pointerId: null });

  useEffect(() => {
    const el = wrapRef.current;
    if (!el) return;

    const onWheel = (ev: WheelEvent) => {
      ev.preventDefault();
      const rect = el.getBoundingClientRect();
      const innerW = Math.max(40, rect.width - PLOT_PAD * 2);
      const innerH = Math.max(40, rect.height - PLOT_PAD * 2);
      const { pxPerM: s0, tgt: t0 } = viewRef.current;
      const cxOff = ev.clientX - rect.left - PLOT_PAD - innerW / 2;
      const cyOff = ev.clientY - rect.top - PLOT_PAD - innerH / 2;
      const factor = Math.exp(-ev.deltaY * 0.0015);
      const s1 = Math.min(PX_PER_M_MAX, Math.max(PX_PER_M_MIN, s0 * factor));
      // Keep the world point under the cursor fixed (on the view plane through tgt).
      const cam = makeCam(rotRef.current);
      const a = cam.unproject(cxOff / s0, cyOff / s0, 0);
      const b = cam.unproject(cxOff / s1, cyOff / s1, 0);
      const t1 = { n: t0.n + a.n - b.n, e: t0.e + a.e - b.e, d: t0.d + a.d - b.d };
      viewRef.current = { pxPerM: s1, tgt: t1 };
      setPxPerM(s1);
      setTgt(t1);
    };

    /** Zoom/pan to fit path around origin — does not touch camera rotation. */
    const fitView = () => {
      const { w, h } = sizeRef.current;
      const innerW = Math.max(40, w - PLOT_PAD * 2);
      const innerH = Math.max(40, h - PLOT_PAD * 2);
      const ext = dataHalfExtents(pointsRef.current, planeRef.current);
      const fit = Math.min(innerW / (2 * ext.rx), innerH / (2 * ext.ry));
      const zero = { n: 0, e: 0, d: 0 };
      viewRef.current = { pxPerM: fit, tgt: zero };
      setPxPerM(fit);
      setTgt(zero);
    };
    // Parent resetView bumps resetNonce → fit only. Must not call onResetView here (that looped).
    resetFnRef.current = fitView;

    // Double-click: parent does camera + nonce (fit). Do not fit here to avoid double work.
    const onDblClick = () => {
      onResetViewRef.current();
    };

    const onPointerDown = (ev: PointerEvent) => {
      // Left = orbit, right/middle = pan.
      const mode = ev.button === 0 ? "orbit" : ev.button === 1 || ev.button === 2 ? "pan" : null;
      if (!mode) return;
      ev.preventDefault();
      dragRef.current = { mode, lastX: ev.clientX, lastY: ev.clientY, pointerId: ev.pointerId };
      setDragMode(mode);
      try {
        el.setPointerCapture(ev.pointerId);
      } catch {
        // ignore
      }
    };

    const onPointerMove = (ev: PointerEvent) => {
      const d = dragRef.current;
      if (!d.mode) return;
      const dxPx = ev.clientX - d.lastX;
      const dyPx = ev.clientY - d.lastY;
      d.lastX = ev.clientX;
      d.lastY = ev.clientY;
      if (d.mode === "orbit") {
        const next = orbitByDrag(rotRef.current, dxPx, dyPx, ORBIT_DEG_PER_PX);
        rotRef.current = next;
        onRotChangeRef.current(next);
      } else {
        const { pxPerM: s, tgt: t0 } = viewRef.current;
        // Drag right → content moves right → target moves left (in the view plane).
        const dw = makeCam(rotRef.current).unproject(-dxPx / s, -dyPx / s, 0);
        const t1 = { n: t0.n + dw.n, e: t0.e + dw.e, d: t0.d + dw.d };
        viewRef.current = { pxPerM: s, tgt: t1 };
        setTgt(t1);
      }
    };

    const endDrag = (ev: PointerEvent) => {
      const d = dragRef.current;
      if (!d.mode) return;
      if (d.pointerId != null && ev.pointerId !== d.pointerId) return;
      const wasOrbit = d.mode === "orbit";
      d.mode = null;
      d.pointerId = null;
      setDragMode(null);
      if (wasOrbit) onRotEndRef.current?.();
      try {
        el.releasePointerCapture(ev.pointerId);
      } catch {
        // ignore
      }
    };

    const onContextMenu = (ev: Event) => ev.preventDefault();

    el.addEventListener("wheel", onWheel, { passive: false });
    el.addEventListener("dblclick", onDblClick);
    el.addEventListener("pointerdown", onPointerDown);
    el.addEventListener("pointermove", onPointerMove);
    el.addEventListener("pointerup", endDrag);
    el.addEventListener("pointercancel", endDrag);
    el.addEventListener("contextmenu", onContextMenu);
    return () => {
      el.removeEventListener("wheel", onWheel);
      el.removeEventListener("dblclick", onDblClick);
      el.removeEventListener("pointerdown", onPointerDown);
      el.removeEventListener("pointermove", onPointerMove);
      el.removeEventListener("pointerup", endDrag);
      el.removeEventListener("pointercancel", endDrag);
      el.removeEventListener("contextmenu", onContextMenu);
    };
  }, []);

  const innerW = Math.max(40, size.w - PLOT_PAD * 2);
  const innerH = Math.max(40, size.h - PLOT_PAD * 2);
  const scale = pxPerM ?? Math.min(innerW / (2 * MIN_HALF_EXTENT_M), innerH / (2 * MIN_HALF_EXTENT_M));

  const vcx = PLOT_PAD + innerW / 2;
  const vcy = PLOT_PAD + innerH / 2;
  const gridLeft = PLOT_PAD;
  const gridTop = PLOT_PAD;
  const gridW = innerW;
  const gridH = innerH;

  const cam = useMemo(() => makeCam(rot), [rot.rotX, rot.rotY, rot.roll]);

  /** NED (m) → screen px through the orbit camera around `tgt`. */
  const toScreen = (n: number, e: number, d: number) => {
    const p = cam.project(n - tgt.n, e - tgt.e, d - tgt.d);
    return { x: vcx + p.x * scale, y: vcy + p.y * scale };
  };
  const pt = (p: PointNed) => toScreen(p.n, p.e, p.d);
  const mk = (a: number, b: number): PointNed => {
    const p: PointNed = { n: 0, e: 0, d: 0 };
    p[axes.xKey] = a;
    p[axes.yKey] = b;
    return p;
  };

  // Reference grid: lies in `plane` (N-E: D=0, N-D: E=0, E-D: N=0), seen through the camera.
  const step = pickGridStep(scale);
  const thirdKey = planeNormalKey(plane);
  const viewDir = cam.unproject(0, 0, 1);
  const align = Math.abs(viewDir[thirdKey]);
  let gcx = tgt[axes.xKey];
  let gcy = tgt[axes.yKey];
  if (align > 0.2 && Math.abs(tgt[thirdKey]) > 1e-9) {
    // Plane point behind the screen centre (parallax when tgt is off the plane).
    const t = -tgt[thirdKey] / viewDir[thirdKey];
    gcx = tgt[axes.xKey] + t * viewDir[axes.xKey];
    gcy = tgt[axes.yKey] + t * viewDir[axes.yKey];
  }
  const halfDiag = Math.hypot(innerW, innerH) / 2;
  const R = Math.ceil(halfDiag / scale / Math.max(0.35, align) / step) * step + step;
  const gx0 = Math.round(gcx / step) * step;
  const gy0 = Math.round(gcy / step) * step;
  const ticksX: number[] = [];
  for (let t = gx0 - R; t <= gx0 + R; t += step) ticksX.push(t);
  const ticksY: number[] = [];
  for (let t = gy0 - R; t <= gy0 + R; t += step) ticksY.push(t);

  const pathD = useMemo(() => {
    if (points.length < 1) return "";
    return points
      .map((p, i) => {
        const { x, y } = pt(p);
        return `${i === 0 ? "M" : "L"}${x.toFixed(2)},${y.toFixed(2)}`;
      })
      .join(" ");
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [points, cam, tgt.n, tgt.e, tgt.d, scale, size.w, size.h]);

  const pathFor = (pts: PointNed[]) =>
    pts.length < 1
      ? ""
      : pts
          .map((p, i) => {
            const { x, y } = pt(p);
            return `${i === 0 ? "M" : "L"}${x.toFixed(2)},${y.toFixed(2)}`;
          })
          .join(" ");
  const replayPathD = pathFor(replayPoints);

  // Vehicle arrow: heading (NED yaw, 0 = North) projected through the camera.
  const arrowFor = (pts: PointNed[], yawRad: number | null) => {
    const lastP = pts.length > 0 ? pts[pts.length - 1]! : null;
    if (!lastP) return null;
    const px = pt(lastP);
    let rotDeg: number | null = null;
    if (yawRad != null && Number.isFinite(yawRad)) {
      const v = cam.project(Math.cos(yawRad), Math.sin(yawRad), 0);
      if (Math.hypot(v.x, v.y) > 0.2) rotDeg = (Math.atan2(v.y, v.x) * 180) / Math.PI;
    }
    if (rotDeg == null && pts.length >= 2) {
      const a = pt(pts[pts.length - 2]!);
      const dx = px.x - a.x;
      const dy = px.y - a.y;
      if (Math.hypot(dx, dy) > 0.5) rotDeg = (Math.atan2(dy, dx) * 180) / Math.PI;
    }
    return { px, rotDeg };
  };
  const liveArrow = arrowFor(points, headingYawRad);
  const replayArrow = arrowFor(replayPoints, replayHeadingYawRad);
  const originPx = toScreen(0, 0, 0);

  // Edge tick labels only make sense in a flat (axis-aligned) view.
  const flat = isFlatSnap(rot, plane);
  const labelEvery = Math.max(1, Math.ceil(30 / (step * scale)));
  // Which data axis is horizontal on screen? (x-axis unless the view is rolled a quarter turn.)
  const xUnit = cam.project(axes.xKey === "n" ? 1 : 0, axes.xKey === "e" ? 1 : 0, axes.xKey === "d" ? 1 : 0);
  const xIsHorizontal = Math.abs(xUnit.x) >= Math.abs(xUnit.y);
  const hTicks = xIsHorizontal ? ticksX : ticksY;
  const vTicks = xIsHorizontal ? ticksY : ticksX;
  const hPos = (t: number) => (xIsHorizontal ? pt(mk(t, gcy)) : pt(mk(gcx, t))).x;
  const vPos = (t: number) => (xIsHorizontal ? pt(mk(gcx, t)) : pt(mk(t, gcy))).y;
  const hLabel = xIsHorizontal ? axes.xLabel : axes.yLabel;
  const vLabel = xIsHorizontal ? axes.yLabel : axes.xLabel;

  return (
    <Box
      ref={wrapRef}
      sx={{
        position: "absolute",
        inset: 0,
        bgcolor: "rgba(0,0,0,0.35)",
        overflow: "hidden",
        cursor: dragMode === "pan" ? "move" : dragMode === "orbit" ? "grabbing" : "grab",
        touchAction: "none",
      }}
      title="Left-drag rotate · right-drag pan · scroll zoom · double-click reset view"
    >
      <svg width={size.w} height={size.h} style={{ display: "block", width: "100%", height: "100%" }}>
        <rect
          x={gridLeft}
          y={gridTop}
          width={gridW}
          height={gridH}
          fill="rgba(255,255,255,0.03)"
          stroke="rgba(255,255,255,0.35)"
          strokeWidth={1.5}
        />
        <clipPath id="ned-grid-clip">
          <rect x={gridLeft} y={gridTop} width={gridW} height={gridH} />
        </clipPath>

        <g clipPath="url(#ned-grid-clip)">
          {ticksX.map((t) => {
            const a = pt(mk(t, gy0 - R));
            const b = pt(mk(t, gy0 + R));
            const isMajor = t === 0;
            return (
              <line
                key={`vx-${t}`}
                x1={a.x}
                y1={a.y}
                x2={b.x}
                y2={b.y}
                stroke={isMajor ? "rgba(255,255,255,0.45)" : "rgba(255,255,255,0.12)"}
                strokeWidth={isMajor ? 1.5 : 1}
              />
            );
          })}
          {ticksY.map((t) => {
            const a = pt(mk(gx0 - R, t));
            const b = pt(mk(gx0 + R, t));
            const isMajor = t === 0;
            return (
              <line
                key={`hy-${t}`}
                x1={a.x}
                y1={a.y}
                x2={b.x}
                y2={b.y}
                stroke={isMajor ? "rgba(255,255,255,0.45)" : "rgba(255,255,255,0.12)"}
                strokeWidth={isMajor ? 1.5 : 1}
              />
            );
          })}

          {replayPathD && (
            <path d={replayPathD} fill="none" stroke="#ffd54f" strokeWidth={2} strokeLinejoin="round" />
          )}
          {pathD && (
            <path d={pathD} fill="none" stroke="#82ca9d" strokeWidth={2} strokeLinejoin="round" />
          )}

          {/* Mission waypoints / setpoint (NED) */}
          {missionPoints.length > 1 && (
            <path
              d={missionPoints
                .map((p, i) => {
                  const { x, y } = pt(p);
                  return `${i === 0 ? "M" : "L"}${x.toFixed(2)},${y.toFixed(2)}`;
                })
                .join(" ")}
              fill="none"
              stroke="#ffb74d"
              strokeWidth={1.75}
              strokeDasharray="6 4"
              strokeLinejoin="round"
            />
          )}
          {missionCircle && circlePts.length > 1 && (
            <g>
              <path
                d={`${pathFor(circlePts)} Z`}
                fill="none"
                stroke="#ffb74d"
                strokeWidth={1.75}
                strokeDasharray="6 4"
                strokeLinejoin="round"
              />
              {(() => {
                const { x, y } = pt({ n: missionCircle.n, e: missionCircle.e, d: missionCircle.d });
                return (
                  <g stroke="#ff9800" strokeWidth={1.5}>
                    <line x1={x - 5} y1={y} x2={x + 5} y2={y} />
                    <line x1={x} y1={y - 5} x2={x} y2={y + 5} />
                  </g>
                );
              })()}
            </g>
          )}
          {missionPoints.map((p, i) => {
            const { x, y } = pt(p);
            return (
              <g key={`wp-${i}`}>
                <circle cx={x} cy={y} r={3.5} fill="#ff9800" stroke="#fff" strokeWidth={1} />
                <text
                  x={x}
                  y={y - 7}
                  textAnchor="middle"
                  fill="#ffcc80"
                  fontSize={10}
                  fontWeight={700}
                  style={{ paintOrder: "stroke", stroke: "#000", strokeWidth: 2.5, strokeLinejoin: "round" }}
                >
                  {i + 1}
                </text>
              </g>
            );
          })}

          {/* NED axes at the world origin — fixed screen size (ignore zoom) */}
          <OriginAxesOverlay ox={originPx.x} oy={originPx.y} cam={cam} />

          {replayArrow &&
            (replayArrow.rotDeg != null ? (
              <g transform={`translate(${replayArrow.px.x},${replayArrow.px.y}) rotate(${replayArrow.rotDeg})`}>
                <polygon
                  points="12,0 -8,-7 -5,0 -8,7"
                  fill="#ffd740"
                  stroke="#000"
                  strokeWidth={1.1}
                  strokeLinejoin="round"
                />
              </g>
            ) : (
              <circle cx={replayArrow.px.x} cy={replayArrow.px.y} r={4.5} fill="#ffd740" stroke="#000" strokeWidth={1} />
            ))}

          {liveArrow &&
            (liveArrow.rotDeg != null ? (
              <g transform={`translate(${liveArrow.px.x},${liveArrow.px.y}) rotate(${liveArrow.rotDeg})`}>
                {/* Tip points along the vehicle heading (NED yaw) as seen from this camera. */}
                <polygon
                  points="12,0 -8,-7 -5,0 -8,7"
                  fill="#69f0ae"
                  stroke="#000"
                  strokeWidth={1.1}
                  strokeLinejoin="round"
                />
              </g>
            ) : (
              <circle cx={liveArrow.px.x} cy={liveArrow.px.y} r={4.5} fill="#69f0ae" stroke="#000" strokeWidth={1} />
            ))}
        </g>

        {/* Edge tick labels (flat views only). After a 90°/270° roll the data x-axis runs vertically,
            so labels follow whichever data axis is horizontal on screen. */}
        {flat &&
          hTicks.map((t) => {
            if (Math.abs(t) > 100000 || (t / step) % labelEvery !== 0) return null;
            const x = hPos(t);
            if (x < gridLeft - 2 || x > gridLeft + gridW + 2) return null;
            return (
              <text
                key={`lh-${t}`}
                x={x}
                y={gridTop + gridH + 14}
                textAnchor="middle"
                fill="rgba(255,255,255,0.55)"
                fontSize={9}
              >
                {t}
              </text>
            );
          })}
        {flat &&
          vTicks.map((t) => {
            if (Math.abs(t) > 100000 || (t / step) % labelEvery !== 0) return null;
            const y = vPos(t);
            if (y < gridTop - 2 || y > gridTop + gridH + 2) return null;
            return (
              <text
                key={`lv-${t}`}
                x={gridLeft - 6}
                y={y + 3}
                textAnchor="end"
                fill="rgba(255,255,255,0.55)"
                fontSize={9}
              >
                {t}
              </text>
            );
          })}

        {/* Scale / plane readout — always visible, even in tilted views. */}
        <text
          x={gridLeft + gridW - 8}
          y={gridTop + gridH - 8}
          textAnchor="end"
          fill="rgba(255,255,255,0.55)"
          fontSize={10}
          style={{ paintOrder: "stroke", stroke: "rgba(0,0,0,0.6)", strokeWidth: 2.5, strokeLinejoin: "round" }}
        >
          {`Grid ${step} m · ${PLANE_NAME[plane]} plane${flat ? "" : " · 3D view"}`}
        </text>

        {flat && (
          <>
            <text
              x={gridLeft + gridW - 4}
              y={gridTop + gridH + 26}
              textAnchor="end"
              fill="rgba(255,255,255,0.75)"
              fontSize={11}
              fontWeight={700}
            >
              {hLabel}
            </text>
            <text
              x={Math.max(8, gridLeft)}
              y={gridTop + 12}
              textAnchor="start"
              fill="rgba(255,255,255,0.75)"
              fontSize={11}
              fontWeight={700}
            >
              {vLabel}
            </text>
          </>
        )}
      </svg>
    </Box>
  );
}

function StatusPill({ label, active }: { label: string; active: boolean }) {
  return (
    <Box
      sx={{
        display: "inline-flex",
        alignItems: "center",
        px: 1.25,
        py: 0.35,
        borderRadius: 999,
        bgcolor: active ? "rgba(67,160,71,0.92)" : "rgba(229,57,53,0.92)",
        border: active ? "1px solid rgba(165,214,167,0.55)" : "1px solid rgba(239,154,154,0.55)",
        boxShadow: "0 1px 2px rgba(0,0,0,0.25)",
      }}
    >
      <Typography
        variant="caption"
        sx={{ color: "#fff", fontWeight: 800, letterSpacing: 0.35, lineHeight: 1.2 }}
      >
        {label}
      </Typography>
    </Box>
  );
}

/** Demo 2D point-tracking loop — D=0 so N-D / E-D views stay on the surface line. */
const DEMO_MISSION_POINTS: PointNed[] = [
  { n: 0, e: 0, d: 0 },
  { n: 4, e: 1, d: 0 },
  { n: 6, e: 4, d: 0 },
  { n: 3, e: 7, d: 0 },
  { n: -1, e: 5, d: 0 },
  { n: 0, e: 0, d: 0 },
];

/**
 * ViewCube / flat-snap plane that faces the camera most. Used for cube highlighting only —
 * the path grid stays locked to the N-E plane.
 */
function pickFacingPlane(rot: Rot, current: Plane): Plane {
  const v = makeCam(rot).unproject(0, 0, 1);
  const facing: Record<Plane, number> = { xy: Math.abs(v.d), xz: Math.abs(v.e), yz: Math.abs(v.n) };
  let best = current;
  for (const p of ALL_PLANES) if (facing[p] > facing[best] + 0.12) best = p;
  return best;
}

/** Reference grid is always the horizontal N-E plane (D = 0). */
const GRID_PLANE: Plane = "xy";

type RecordedRun = { name: string; label: string };

const DEMO_RECORDED_RUNS: RecordedRun[] = [
  { name: "run12", label: "Mission 1" },
  { name: "run11", label: "Mission 2" },
  { name: "run10", label: "Pool checkout" },
];

export function PathVisualizationPanel({
  topics: _topics,
  getRos,
  apiFetch,
  offlinePreview = false,
  xboxArmed = false,
}: Props) {
  /** Which ViewCube face is "active" (camera-facing). */
  const [viewPlane, setViewPlane] = useState<Plane>("xy");
  /**
   * Reference grid plane. Free orbit does not auto-switch this (avoids N-E ↔ E-D flicker);
   * clicking a ViewCube face sets it to that plane.
   */
  const [gridPlane, setGridPlane] = useState<Plane>(GRID_PLANE);
  const [resetNonce, setResetNonce] = useState(0);
  const prevMissionStatusRef = useRef<StatusView | null>(null);
  /** Camera rotation shared by the ViewCube and the plot (starts flat N-E). */
  const [rot, setRot] = useState<Rot>({ ...PLANE_SNAP.xy });
  const rotRef = useRef(rot);
  rotRef.current = rot;
  const rotAnimRef = useRef<number | null>(null);
  const [points, setPoints] = useState<PointNed[]>([]);
  const [missionPoints, setMissionPoints] = useState<PointNed[]>([]);
  const [missionCircle, setMissionCircle] = useState<MissionCircle | null>(null);
  const [headingYawRad, setHeadingYawRad] = useState<number | null>(null);
  /** Replayed mission (yellow) — separate from the live vehicle (green). */
  const [replayPoints, setReplayPoints] = useState<PointNed[]>([]);
  const [replayYawRad, setReplayYawRad] = useState<number | null>(null);
  const [error, setError] = useState<string | null>(null);
  const [navStatus, setNavStatus] = useState<StatusView>(offlinePreview ? "active" : "checking");
  const [missionStatus, setMissionStatus] = useState<StatusView>(offlinePreview ? "active" : "checking");
  const [missionName, setMissionName] = useState<string | null>(
    offlinePreview ? "2D - Point Tracking (ILOS)" : null,
  );
  const [missionLabel, setMissionLabel] = useState<string | null>(
    offlinePreview ? "Mission 1" : null,
  );
  const [recordedRuns, setRecordedRuns] = useState<RecordedRun[]>(
    offlinePreview ? DEMO_RECORDED_RUNS : [],
  );
  const [recordedLoading, setRecordedLoading] = useState(false);
  const [playingRun, setPlayingRun] = useState<string | null>(null);
  const [playBusy, setPlayBusy] = useState<string | null>(null);
  const [stopBusy, setStopBusy] = useState(false);

  const subRef = useRef<any | null>(null);
  const pendingPointsRef = useRef<PointNed[]>([]);
  const rafRef = useRef(0);
  const getRosRef = useRef(getRos);
  getRosRef.current = getRos;
  const apiFetchRef = useRef(apiFetch);
  apiFetchRef.current = apiFetch;
  const missionActive = missionStatus === "active";
  // Replay uses its own topic (/replay/odometry), so it can run alongside live nav and missions.
  const replayBlocked = offlinePreview;

  function cancelRotAnim() {
    if (rotAnimRef.current != null) {
      cancelAnimationFrame(rotAnimRef.current);
      rotAnimRef.current = null;
    }
  }

  /** User-driven rotation (drag on cube or plot) — cancels any snap animation. */
  function setRotUser(next: Rot) {
    cancelRotAnim();
    rotRef.current = next;
    setRot(next);
    // Cube highlight follows the camera; grid stays on the last cube-selected plane.
    setViewPlane((cur) => pickFacingPlane(next, cur));
  }

  /** Orbit drag released: magnetic snap to the nearest flat view (like CAD view cubes). */
  function onOrbitEnd() {
    const near = nearestFlatView(rotRef.current);
    if (!near || near.offset < 1e-6) return;
    setViewPlane(near.plane);
    // Do not move the grid here — only an explicit ViewCube face click changes gridPlane.
    animateRotTo(near.target); // keeps the quarter-turn roll the user is in
  }

  /** Roll the view 90° clockwise inside the screen plane (triad and cube rotate together). */
  function rollView() {
    animateRotTo({ ...rotRef.current, roll: (rotRef.current.roll ?? 0) + 90 });
  }

  /** Toolbar: back to the default top-down N-E view, fitted and centred. */
  function resetView() {
    setViewPlane("xy");
    setGridPlane(GRID_PLANE);
    animateRotTo(PLANE_SNAP.xy);
    setResetNonce((n) => n + 1);
  }

  function animateRotTo(target: Rot) {
    cancelRotAnim();
    const start = { ...rotRef.current };
    const dX = shortestAngleDelta(start.rotX, target.rotX);
    const dY = shortestAngleDelta(start.rotY, target.rotY);
    const startRoll = start.roll ?? 0;
    const dR = shortestAngleDelta(startRoll, target.roll ?? 0);
    const t0 = performance.now();
    const dur = 280;
    const tick = (now: number) => {
      const t = Math.min(1, (now - t0) / dur);
      const e = 1 - (1 - t) ** 3;
      const next = { rotX: start.rotX + dX * e, rotY: start.rotY + dY * e, roll: startRoll + dR * e };
      rotRef.current = next;
      setRot(next);
      rotAnimRef.current = t < 1 ? requestAnimationFrame(tick) : null;
    };
    rotAnimRef.current = requestAnimationFrame(tick);
  }

  function snapToPlane(p: Plane) {
    setViewPlane(p);
    setGridPlane(p);
    animateRotTo(PLANE_SNAP[p]);
  }

  useEffect(() => () => cancelRotAnim(), []);

  function stopInternal() {
    try {
      subRef.current?.unsubscribe();
    } catch {
      // ignore
    }
    subRef.current = null;
    pendingPointsRef.current = [];
    if (rafRef.current) {
      cancelAnimationFrame(rafRef.current);
      rafRef.current = 0;
    }
  }

  useEffect(() => () => stopInternal(), []);

  async function refreshRecordedRuns() {
    if (offlinePreview) {
      setRecordedRuns(DEMO_RECORDED_RUNS);
      return;
    }
    const fetchFn = apiFetchRef.current;
    if (!fetchFn) return;
    setRecordedLoading(true);
    try {
      const r = await fetchFn("/api/rosbag/runs");
      if (!r.ok) return;
      const j = (await r.json()) as {
        runs?: string[];
        notes?: Record<string, string>;
        missionRuns?: string[];
      };
      // Only bags recorded by a running mission (flagged by the backend).
      const missionOnly = new Set(Array.isArray(j.missionRuns) ? j.missionRuns : []);
      const runs = (Array.isArray(j.runs) ? j.runs : []).filter((n) => missionOnly.has(n));
      const notes = j.notes ?? {};
      setRecordedRuns(
        runs.map((name) => ({
          name,
          label: (notes[name] ?? "").trim(),
        })),
      );
    } catch {
      // ignore — keep last list
    } finally {
      setRecordedLoading(false);
    }
  }

  async function playRecordedRun(name: string) {
    if (replayBlocked || playBusy || stopBusy) return;
    const fetchFn = apiFetchRef.current;
    if (!fetchFn) return;
    setPlayBusy(name);
    try {
      const r = await fetchFn(`/api/rosbag/runs/${encodeURIComponent(name)}/play`, { method: "POST" });
      const j = (await r.json().catch(() => null)) as { code?: number; stderr?: string } | null;
      if (!r.ok || (j?.code !== undefined && j.code !== 0)) {
        setError(`Replay failed: ${j?.stderr ?? r.status}`);
        return;
      }
      // Live trail stays untouched; the replay draws its own yellow trail.
      setReplayPoints([]);
      setReplayYawRad(null);
      setPlayingRun(name);
      setError(null);
    } catch (e) {
      setError(`Replay error: ${String(e)}`);
    } finally {
      setPlayBusy(null);
    }
  }

  async function stopRecordedPlayback() {
    const fetchFn = apiFetchRef.current;
    if (!fetchFn) return;
    setStopBusy(true);
    try {
      const r = await fetchFn(`/api/rosbag/playback/stop`, { method: "POST" });
      if (!r.ok) {
        setError(`Stop replay failed: ${r.status}`);
        return;
      }
      setPlayingRun(null);
    } catch (e) {
      setError(`Stop replay error: ${String(e)}`);
    } finally {
      setStopBusy(false);
    }
  }

  // Offline demo: synthetic vehicle path + mission waypoints (no ROS).
  useEffect(() => {
    if (!offlinePreview) return;
    setNavStatus("active");
    setMissionStatus("active");
    setMissionName("2D - Point Tracking (ILOS)");
    setMissionLabel("Mission 1");
    setMissionPoints(DEMO_MISSION_POINTS);
    setRecordedRuns(DEMO_RECORDED_RUNS);
    setError(null);

    let t = 0;
    const id = window.setInterval(() => {
      t += 0.12;
      const n = 3 * Math.sin(t * 0.35);
      const e = 3 * (1 - Math.cos(t * 0.35));
      // 2D demo track — stay at D=0 (no artificial depth wobble).
      const d = 0;
      // Circle path: tangent heading (NED yaw, 0 = North).
      setHeadingYawRad(t * 0.35);
      setPoints((prev) => {
        const next = prev.concat([{ n, e, d }]);
        if (next.length > MAX_POINTS) return next.slice(next.length - MAX_POINTS);
        return next;
      });
    }, 200);
    return () => window.clearInterval(id);
  }, [offlinePreview]);

  // Live: subscribe /navigation/odometry whenever rosbridge is up.
  useEffect(() => {
    if (offlinePreview) return;
    let cancelled = false;
    let retry: number | undefined;

    async function connect() {
      if (cancelled || subRef.current) return;
      const ros = getRosRef.current();
      if (!ros) {
        retry = window.setTimeout(() => void connect(), 1000);
        return;
      }
      try {
        const messageType = await getTopicTypeViaRosapi(ros, ODOM_TOPIC);
        if (cancelled) return;
        const roslibType = normalizeRoslibMessageType(messageType);
        const sub = new ROSLIB.Topic({ ros, name: ODOM_TOPIC, messageType: roslibType });
        subRef.current = sub;
        setError(null);

        sub.subscribe((msg: unknown) => {
          const { series } = extractNumericSeries(msg, messageType);
          const p = pickPositionNed(series);
          if (!p) return;
          const yaw = pickYawRad(series);
          if (yaw != null) setHeadingYawRad(yaw);
          pendingPointsRef.current.push(p);
          if (rafRef.current) return;
          rafRef.current = requestAnimationFrame(() => {
            rafRef.current = 0;
            const batch = pendingPointsRef.current;
            pendingPointsRef.current = [];
            if (batch.length === 0) return;
            setPoints((prev) => {
              const next = prev.concat(batch);
              if (next.length > MAX_POINTS) return next.slice(next.length - MAX_POINTS);
              return next;
            });
          });
        });
      } catch (e) {
        if (!cancelled) {
          setError(String(e));
          retry = window.setTimeout(() => void connect(), 2000);
        }
      }
    }

    void connect();
    return () => {
      cancelled = true;
      if (retry) window.clearTimeout(retry);
      stopInternal();
    };
  }, [offlinePreview]);

  // Replay: subscribe /replay/odometry only while a recorded mission is playing.
  useEffect(() => {
    if (offlinePreview || !playingRun) return;
    let cancelled = false;
    let retry: number | undefined;
    let sub: any = null;
    let raf = 0;
    let pending: PointNed[] = [];

    async function connect() {
      if (cancelled || sub) return;
      const ros = getRosRef.current();
      if (!ros) {
        retry = window.setTimeout(() => void connect(), 1000);
        return;
      }
      try {
        const messageType = await getTopicTypeViaRosapi(ros, REPLAY_ODOM_TOPIC);
        if (cancelled) return;
        const roslibType = normalizeRoslibMessageType(messageType);
        sub = new ROSLIB.Topic({ ros, name: REPLAY_ODOM_TOPIC, messageType: roslibType });
        sub.subscribe((msg: unknown) => {
          const { series } = extractNumericSeries(msg, messageType);
          const p = pickPositionNed(series);
          if (!p) return;
          const yaw = pickYawRad(series);
          if (yaw != null) setReplayYawRad(yaw);
          pending.push(p);
          if (raf) return;
          raf = requestAnimationFrame(() => {
            raf = 0;
            const batch = pending;
            pending = [];
            if (batch.length === 0) return;
            setReplayPoints((prev) => {
              const next = prev.concat(batch);
              return next.length > MAX_POINTS ? next.slice(next.length - MAX_POINTS) : next;
            });
          });
        });
      } catch {
        // The topic only exists once playback has actually started — retry shortly.
        if (!cancelled) retry = window.setTimeout(() => void connect(), 700);
      }
    }

    void connect();
    return () => {
      cancelled = true;
      if (retry) window.clearTimeout(retry);
      if (raf) cancelAnimationFrame(raf);
      try {
        sub?.unsubscribe();
      } catch {
        // ignore
      }
    };
  }, [offlinePreview, playingRun]);

  // Replay stopped (or finished): remove the yellow trail and arrow.
  useEffect(() => {
    if (playingRun) return;
    setReplayPoints([]);
    setReplayYawRad(null);
  }, [playingRun]);

  // Poll navigation + active mission (name + waypoints).
  useEffect(() => {
    if (offlinePreview) return;
    const fetchFn = apiFetchRef.current;
    if (!fetchFn) {
      setNavStatus("unknown");
      setMissionStatus("unknown");
      return;
    }

    let cancelled = false;

    async function refresh() {
      try {
        const navRes = await fetchFn!("/api/nav/status");
        if (!cancelled) {
          if (navRes.ok) {
            const j = (await navRes.json()) as {
              navigationRunning?: boolean;
              bagPlayback?: boolean;
              bagRun?: string | null;
            };
            setNavStatus(j.navigationRunning ? "active" : "inactive");
            // Replay state comes from the backend so it ends when the bag finishes.
            setPlayingRun(j.bagPlayback && j.bagRun ? String(j.bagRun) : null);
          } else {
            setNavStatus("unknown");
          }
        }
      } catch {
        if (!cancelled) setNavStatus("unknown");
      }

      try {
        const mRes = await fetchFn!("/api/missions/active");
        if (!cancelled) {
          if (mRes.ok) {
            const j = (await mRes.json()) as {
              running?: boolean;
              name?: string | null;
              label?: string | null;
              points?: Array<{ n?: number; e?: number; d?: number }>;
              circle?: { n?: number; e?: number; d?: number; radius?: number; direction?: number } | null;
            };
            const running = !!j.running;
            const c = j.circle;
            const circle =
              running && c && [c.n, c.e, c.d, c.radius].every((v) => Number.isFinite(Number(v))) && Number(c.radius) > 0
                ? {
                    n: Number(c.n),
                    e: Number(c.e),
                    d: Number(c.d),
                    radius: Number(c.radius),
                    direction: Number(c.direction) < 0 ? -1 : 1,
                  }
                : null;
            setMissionCircle((prev) =>
              prev && circle && prev.n === circle.n && prev.e === circle.e && prev.d === circle.d &&
              prev.radius === circle.radius && prev.direction === circle.direction
                ? prev
                : circle
            );
            setMissionStatus(running ? "active" : "inactive");
            // Type id + optional operator record name while mission is active.
            setMissionName(running && j.name ? String(j.name) : null);
            setMissionLabel(running && j.label ? String(j.label) : null);
            if (running && Array.isArray(j.points) && j.points.length > 0) {
              const pts: PointNed[] = [];
              for (const p of j.points) {
                const n = Number(p.n);
                const e = Number(p.e);
                const d = Number(p.d ?? 0);
                if ([n, e, d].every(Number.isFinite)) pts.push({ n, e, d });
              }
              setMissionPoints(pts);
            } else {
              setMissionPoints([]);
              if (!running) {
                setMissionName(null);
                setMissionLabel(null);
              }
            }
          } else {
            setMissionStatus("unknown");
            setMissionName(null);
            setMissionLabel(null);
          }
        }
      } catch {
        if (!cancelled) {
          setMissionStatus("unknown");
          setMissionName(null);
          setMissionLabel(null);
        }
      }
    }

    setNavStatus("checking");
    setMissionStatus("checking");
    void refresh();
    const id = window.setInterval(() => void refresh(), 1500);
    return () => {
      cancelled = true;
      window.clearInterval(id);
    };
  }, [offlinePreview, apiFetch]);

  // Load recorded mission bags; refresh periodically.
  useEffect(() => {
    if (offlinePreview) {
      setRecordedRuns(DEMO_RECORDED_RUNS);
      return;
    }
    void refreshRecordedRuns();
    const id = window.setInterval(() => void refreshRecordedRuns(), 5000);
    return () => window.clearInterval(id);
  }, [offlinePreview, apiFetch]);

  // A new mission (inactive → active) starts with a clean trail.
  useEffect(() => {
    const prev = prevMissionStatusRef.current;
    prevMissionStatusRef.current = missionStatus;
    if (!offlinePreview && prev === "inactive" && missionStatus === "active") {
      // Fresh trail, but keep the vehicle marker at its current position.
      setPoints((prev) => prev.slice(-1));
    }
  }, [missionStatus, offlinePreview]);

  return (
    <Box sx={{ display: "flex", flexDirection: "column", height: "100%", minHeight: 0, overflow: "hidden" }}>
      <Stack
        direction="row"
        spacing={2}
        alignItems="center"
        flexWrap="wrap"
        useFlexGap
        sx={{
          flexShrink: 0,
          width: "100%",
          px: 1.5,
          py: 0.75,
          borderBottom: "1px solid rgba(255,255,255,0.12)",
          bgcolor: "rgba(0,0,0,0.35)",
        }}
      >
        <StatusPill label={xboxArmed ? "Xbox armed" : "Xbox disarmed"} active={xboxArmed} />
        <StatusPill label="Nav" active={navStatus === "active"} />
        <StatusPill label="Mission" active={missionStatus === "active"} />
        {missionStatus === "active" && missionLabel && (
          <Typography variant="caption" sx={{ color: "#fff59d", fontWeight: 800 }}>
            {missionLabel}
          </Typography>
        )}
        {missionStatus === "active" && missionName && (
          <Typography variant="caption" sx={{ color: "#ffe082", fontWeight: 600, opacity: missionLabel ? 0.85 : 1 }}>
            {missionName}
          </Typography>
        )}
        {playingRun && (
          <Typography variant="caption" sx={{ color: "#81c784", fontWeight: 700 }}>
            Replaying {playingRun}
          </Typography>
        )}
        {offlinePreview && (
          <Typography variant="caption" sx={{ color: "#90caf9", fontWeight: 800 }}>
            DEMO
          </Typography>
        )}
        <Box sx={{ flex: 1 }} />
        <Button
          size="small"
          color="inherit"
          startIcon={<CenterFocusStrongIcon fontSize="small" />}
          onClick={resetView}
          sx={{ opacity: 0.85, textTransform: "none", fontWeight: 600 }}
          title="Fit the path and return to the top-down N-E view (or double-click the plot)"
        >
          Reset view
        </Button>
        <Button
          size="small"
          color="inherit"
          startIcon={<DeleteSweepIcon fontSize="small" />}
          // Erase the traced path only — keep the latest point so the vehicle stays visible.
          onClick={() => {
            setPoints((prev) => prev.slice(-1));
            setReplayPoints([]);
            setReplayYawRad(null);
          }}
          disabled={points.length <= 1 && replayPoints.length === 0}
          sx={{ opacity: 0.85, textTransform: "none", fontWeight: 600 }}
          title="Clear the traced path (the vehicle stays at its current position)"
        >
          Clear trail
        </Button>
      </Stack>

      <Box sx={{ flex: 1, minHeight: 0, display: "flex", overflow: "hidden" }}>
        <Box sx={{ position: "relative", flex: 1, minHeight: 0, overflow: "hidden" }}>
          <NedGridPlot
            points={points}
            plane={gridPlane}
            missionPoints={missionPoints}
            missionCircle={missionCircle}
            headingYawRad={headingYawRad}
            replayPoints={replayPoints}
            replayHeadingYawRad={replayYawRad}
            rot={rot}
            onRotChange={setRotUser}
            onRotEnd={onOrbitEnd}
            onResetView={resetView}
            resetNonce={resetNonce}
          />

          <Box
            sx={{
              position: "absolute",
              right: 12,
              top: 12,
              zIndex: 3,
            }}
            onPointerDown={(e) => e.stopPropagation()}
          >
            <NedViewCube
              plane={viewPlane}
              rot={rot}
              onRotChange={setRotUser}
              onRotEnd={onOrbitEnd}
              onRoll={rollView}
              onSelect={snapToPlane}
            />
          </Box>

          {error && (
            <Typography
              variant="body2"
              color="error"
              sx={{ position: "absolute", left: 12, bottom: 12, zIndex: 3, bgcolor: "rgba(0,0,0,0.6)", px: 1, py: 0.5 }}
            >
              {error}
            </Typography>
          )}
        </Box>

        <Box
          sx={{
            width: 300,
            flexShrink: 0,
            borderLeft: "1px solid rgba(255,255,255,0.12)",
            bgcolor: "rgba(0,0,0,0.28)",
            display: "flex",
            flexDirection: "column",
            minHeight: 0,
          }}
        >
          <Box
            sx={{
              flex: "1 1 0",
              minHeight: 0,
              display: "flex",
              flexDirection: "column",
              overflow: "hidden",
            }}
          >
            <Box
              sx={{
                px: 1.25,
                py: 0.85,
                display: "flex",
                alignItems: "center",
                gap: 1,
                borderBottom: "1px solid rgba(255,255,255,0.1)",
              }}
            >
              <Typography variant="subtitle2" sx={{ flex: 1, fontWeight: 700 }}>
                Recorded missions
              </Typography>
              <IconButton
                size="small"
                aria-label="Refresh recorded missions"
                disabled={recordedLoading || offlinePreview}
                onClick={() => void refreshRecordedRuns()}
              >
                <RefreshIcon fontSize="small" />
              </IconButton>
            </Box>
            <Typography variant="caption" sx={{ px: 1.25, pt: 0.75, color: "#ffd54f", fontWeight: 600 }}>
              Replay shows as a yellow arrow; green is the live vehicle
            </Typography>
            <Box sx={{ flex: 1, overflow: "auto", px: 1, py: 0.75 }}>
              {recordedLoading && recordedRuns.length === 0 ? (
                <Typography variant="body2" sx={{ opacity: 0.6, px: 0.5 }}>
                  Loading…
                </Typography>
              ) : recordedRuns.length === 0 ? (
                <Typography variant="body2" sx={{ opacity: 0.6, px: 0.5 }}>
                  No mission recordings yet.
                </Typography>
              ) : (
                recordedRuns.map((run) => {
                  const isPlaying = playingRun === run.name;
                  return (
                    <Box
                      key={run.name}
                      sx={{
                        display: "flex",
                        alignItems: "center",
                        gap: 1,
                        px: 1,
                        py: 0.75,
                        mb: 0.75,
                        borderRadius: 1,
                        border: "1px solid",
                        borderColor: isPlaying ? "success.main" : "divider",
                        bgcolor: isPlaying ? "rgba(76, 175, 80, 0.12)" : "rgba(255,255,255,0.03)",
                      }}
                    >
                      <Box sx={{ flex: 1, minWidth: 0 }}>
                        <Typography variant="body2" sx={{ fontWeight: 700 }} noWrap title={run.label || run.name}>
                          {run.label || run.name}
                        </Typography>
                        {run.label ? (
                          <Typography variant="caption" sx={{ opacity: 0.65, fontFamily: "monospace" }} noWrap>
                            {run.name}
                          </Typography>
                        ) : null}
                      </Box>
                      {isPlaying ? (
                        <Button
                          size="small"
                          variant="outlined"
                          color="error"
                          disabled={stopBusy}
                          onClick={() => void stopRecordedPlayback()}
                          sx={{ flexShrink: 0, minWidth: 64 }}
                        >
                          {stopBusy ? "…" : "Stop"}
                        </Button>
                      ) : (
                        <Button
                          size="small"
                          variant="outlined"
                          color="primary"
                          disabled={replayBlocked || playBusy !== null || stopBusy}
                          onClick={() => void playRecordedRun(run.name)}
                          sx={{ flexShrink: 0, minWidth: 72 }}
                        >
                          {playBusy === run.name ? "…" : "Replay"}
                        </Button>
                      )}
                    </Box>
                  );
                })
              )}
            </Box>
          </Box>

          <OdometryPosePanel getRos={getRos} offlinePreview={offlinePreview} />
        </Box>
      </Box>
    </Box>
  );
}
