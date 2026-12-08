import { forwardRef, useEffect, useImperativeHandle, useRef, useState } from "react";
import {
  Alert,
  Box,
  Button,
  FormControl,
  IconButton,
  InputLabel,
  MenuItem,
  Select,
  Slider,
  Stack,
  Tab,
  Tabs,
  Typography,
} from "@mui/material";
import ZoomOutMapRoundedIcon from "@mui/icons-material/ZoomOutMapRounded";
import ROSLIB from "roslib";

const ECHO_TOPIC = "/scan_echo";
const SCAN_TOPIC = "/scan";
const IMAGE_TOPIC = "/scan_image";
const ECHO_TYPE = "ping360_sonar_msgs/msg/SonarEcho";
const SCAN_TYPE = "sensor_msgs/msg/LaserScan";
const IMAGE_TYPE = "sensor_msgs/msg/Image";

const CANVAS_SIZE = 720;
const MARGIN = 32; // room for FWD/AFT/PORT/STBD labels

/**
 * Ping360 bearing -> screen point. Sonar angle 0 is the cable/penetrator side (vehicle AFT) and
 * 200 gradians (pi rad) is the sonar front (vehicle FORWARD). Angle increases clockwise seen from
 * above. The display is forward-up, starboard-right, aft-down, matching the vehicle marker.
 */
function sonarToScreen(cx: number, cy: number, a: number, r: number): [number, number] {
  return [cx - r * Math.sin(a), cy + r * Math.cos(a)];
}

export type Ping360ScanPanelHandle = { stop: () => void };

type ViewMode = "echo" | "image";

type Props = {
  getRos: () => any | null;
  /** Expand into the same middle+right space cameras use when maximized. */
  onMaximize?: () => void;
  /** Layout fills the maximized camera area (no fixed min heights). */
  maximized?: boolean;
  /** Subscribe immediately on mount (used when opening maximized view). */
  autoStart?: boolean;
};

type EchoMsg = {
  angle?: number;
  range?: number;
  intensities?: number[] | string;
  number_of_samples?: number;
};

type ScanMsg = {
  angle_min?: number;
  angle_max?: number;
  angle_increment?: number;
  range_max?: number;
};

type ImageMsg = {
  height?: number;
  width?: number;
  encoding?: string;
  step?: number;
  data?: number[] | string | Uint8Array;
};

type ColorScaleId =
  | "orange"
  | "yellow"
  | "turquoise"
  | "greyscale"
  | "mako"
  | "inferno"
  | "swamp"
  | "amber";

type RGB = [number, number, number];

const COLOR_SCALES: { id: ColorScaleId; label: string; stops: RGB[] }[] = [
  {
    id: "orange",
    label: "orange",
    stops: [
      [0, 0, 0],
      [60, 20, 0],
      [160, 60, 0],
      [255, 140, 20],
      [255, 220, 120],
    ],
  },
  {
    id: "yellow",
    label: "yellow",
    stops: [
      [0, 0, 0],
      [40, 40, 0],
      [120, 110, 0],
      [220, 200, 20],
      [255, 255, 120],
    ],
  },
  {
    id: "turquoise",
    label: "turquoise",
    stops: [
      [0, 0, 0],
      [0, 40, 50],
      [0, 120, 130],
      [40, 210, 210],
      [180, 255, 255],
    ],
  },
  {
    id: "greyscale",
    label: "greyscale",
    stops: [
      [0, 0, 0],
      [64, 64, 64],
      [128, 128, 128],
      [192, 192, 192],
      [255, 255, 255],
    ],
  },
  {
    id: "mako",
    label: "mako",
    stops: [
      [0, 0, 0],
      [40, 10, 60],
      [20, 60, 140],
      [40, 160, 180],
      [200, 240, 220],
    ],
  },
  {
    id: "inferno",
    label: "inferno",
    stops: [
      [0, 0, 0],
      [40, 0, 60],
      [140, 20, 40],
      [230, 100, 10],
      [250, 240, 120],
    ],
  },
  {
    id: "swamp",
    label: "swamp",
    stops: [
      [0, 0, 0],
      [10, 30, 10],
      [30, 90, 40],
      [120, 160, 40],
      [220, 230, 120],
    ],
  },
  {
    id: "amber",
    label: "amber",
    stops: [
      [0, 0, 0],
      [40, 20, 0],
      [140, 70, 0],
      [220, 140, 20],
      [255, 220, 160],
    ],
  },
];

function lerpStop(stops: RGB[], t: number): RGB {
  const x = Math.max(0, Math.min(1, t));
  if (stops.length === 1) return stops[0];
  const f = x * (stops.length - 1);
  const i = Math.min(stops.length - 2, Math.floor(f));
  const u = f - i;
  const a = stops[i];
  const b = stops[i + 1];
  return [
    Math.round(a[0] + (b[0] - a[0]) * u),
    Math.round(a[1] + (b[1] - a[1]) * u),
    Math.round(a[2] + (b[2] - a[2]) * u),
  ];
}

function intensityAt(samples: number[] | string | undefined, i: number): number {
  if (samples == null) return 0;
  if (typeof samples === "string") {
    return samples.charCodeAt(i) & 0xff;
  }
  const v = samples[i];
  return typeof v === "number" ? v & 0xff : 0;
}

function decodeImageBytes(data: ImageMsg["data"], expected: number): Uint8Array | null {
  if (data == null) return null;
  if (data instanceof Uint8Array) {
    return data.length >= expected ? data.subarray(0, expected) : data;
  }
  if (Array.isArray(data)) {
    const out = new Uint8Array(Math.min(data.length, expected));
    for (let i = 0; i < out.length; i++) out[i] = Number(data[i]) & 0xff;
    return out;
  }
  if (typeof data === "string") {
    // rosbridge often sends Image.data as base64
    try {
      const bin = atob(data);
      const out = new Uint8Array(Math.min(bin.length, expected || bin.length));
      for (let i = 0; i < out.length; i++) out[i] = bin.charCodeAt(i) & 0xff;
      return out;
    } catch {
      // fallback: latin1 string of bytes
      const out = new Uint8Array(Math.min(data.length, expected || data.length));
      for (let i = 0; i < out.length; i++) out[i] = data.charCodeAt(i) & 0xff;
      return out;
    }
  }
  return null;
}

function gradientCss(stops: RGB[]): string {
  return `linear-gradient(to right, ${stops.map((c, i) => `rgb(${c.join(",")}) ${(i / (stops.length - 1)) * 100}%`).join(", ")})`;
}

function gradientCssVertical(stops: RGB[]): string {
  return `linear-gradient(to top, ${stops.map((c, i) => `rgb(${c.join(",")}) ${(i / (stops.length - 1)) * 100}%`).join(", ")})`;
}

/**
 * Ping360 PPI: /scan_echo (ray rebuild) or /scan_image (driver-filled mono8 PPI).
 */
export const Ping360ScanPanel = forwardRef<Ping360ScanPanelHandle, Props>(function Ping360ScanPanel(
  { getRos, onMaximize, maximized = false, autoStart = false },
  ref
) {
  const canvasRef = useRef<HTMLCanvasElement | null>(null);
  const vizBoxRef = useRef<HTMLDivElement | null>(null);
  const overlayTmpRef = useRef<HTMLCanvasElement | null>(null);
  /** Separate PPI buffers so each tab keeps its own picture. */
  const intensityEchoRef = useRef<Uint8Array | null>(null);
  const intensityImageRef = useRef<Uint8Array | null>(null);
  const subsEchoRef = useRef<any[]>([]);
  const subsImageRef = useRef<any[]>([]);
  const liveEchoRef = useRef(false);
  const liveImageRef = useRef(false);
  const viewModeRef = useRef<ViewMode>("echo");
  const angleMinRef = useRef<number | null>(null);
  const angleMaxRef = useRef<number | null>(null);
  const beamAngleRef = useRef<number | null>(null);
  const lastEchoAngleRef = useRef<number | null>(null);
  /** Absolute angular step (rad) for beam wedge overwrite; from /scan or echo deltas. */
  const angleStepRef = useRef(0.0157); // ~0.9° default (1 gradian)
  const rangeMaxRef = useRef(5);
  const colorScaleRef = useRef<ColorScaleId>("orange");
  /** SonarView-style 0..1 display controls (defaults match SonarView). */
  const brightnessRef = useRef(0.5);
  const contrastRef = useRef(0.3);
  const rangeBoostRef = useRef(0);
  const drawRafRef = useRef<number | null>(null);

  const [viewMode, setViewMode] = useState<ViewMode>("echo");
  const [liveEcho, setLiveEcho] = useState(false);
  const [liveImage, setLiveImage] = useState(false);
  const [err, setErr] = useState<string | null>(null);
  const [colorScale, setColorScale] = useState<ColorScaleId>("orange");
  /** Display-only (SonarView scale). Does not change transducer gain. */
  const [brightness, setBrightness] = useState(0.5);
  const [contrast, setContrast] = useState(0.3);
  const [rangeBoost, setRangeBoost] = useState(0);
  const [dispSize, setDispSize] = useState(maximized ? 720 : 480);

  colorScaleRef.current = colorScale;
  brightnessRef.current = brightness;
  contrastRef.current = contrast;
  rangeBoostRef.current = rangeBoost;
  viewModeRef.current = viewMode;
  liveEchoRef.current = liveEcho;
  liveImageRef.current = liveImage;

  useEffect(() => {
    const el = vizBoxRef.current;
    if (!el || typeof ResizeObserver === "undefined") return;
    const ro = new ResizeObserver((entries) => {
      const cr = entries[0]?.contentRect;
      if (!cr) return;
      const s = Math.max(160, Math.floor(Math.min(cr.width, cr.height)));
      setDispSize(s);
    });
    ro.observe(el);
    return () => ro.disconnect();
  }, [maximized]);

  function stopsFor(id: ColorScaleId): RGB[] {
    return COLOR_SCALES.find((s) => s.id === id)?.stops ?? COLOR_SCALES[0].stops;
  }

  /** Apply SonarView-like contrast / brightness / range boost → 0..255 for colormap. */
  function displayValue(raw: number, rangeFrac: number): number {
    if (raw <= 0) return 0;
    const boost = 1 + Math.max(0, rangeBoostRef.current) * 4 * Math.max(0, Math.min(1, rangeFrac));
    let v = Math.min(255, raw * boost);
    // Defaults contrast=0.3, brightness=0.5 → near-identity on mid tones.
    const cNorm = Math.max(0.05, contrastRef.current) / 0.3;
    const bOff = (brightnessRef.current - 0.5) * 2;
    let n = v / 255;
    n = (n - 0.5) * cNorm + 0.5 + bOff * 0.5;
    return Math.max(0, Math.min(255, n * 255));
  }

  function colorize(raw: number, rangeFrac: number, id: ColorScaleId = colorScaleRef.current): RGB {
    const adj = displayValue(raw, rangeFrac);
    if (adj <= 0) return [12, 14, 18];
    const t = Math.pow(adj / 255, 0.8);
    return lerpStop(stopsFor(id), t);
  }

  function rMaxPx() {
    return CANVAS_SIZE / 2 - MARGIN;
  }

  function ensureIntensity(mode: ViewMode = viewModeRef.current) {
    const slot = mode === "echo" ? intensityEchoRef : intensityImageRef;
    if (!slot.current || slot.current.length !== CANVAS_SIZE * CANVAS_SIZE) {
      slot.current = new Uint8Array(CANVAS_SIZE * CANVAS_SIZE);
    }
    return slot.current;
  }

  function clearIntensity(mode: ViewMode = viewModeRef.current) {
    const buf = ensureIntensity(mode);
    buf.fill(0);
    if (mode === "echo") beamAngleRef.current = null;
    if (mode === viewModeRef.current) renderFrame();
  }

  function activeIntensity() {
    return ensureIntensity(viewModeRef.current);
  }

  function renderFrame() {
    const canvas = canvasRef.current;
    if (!canvas) return;
    const ctx = canvas.getContext("2d", { alpha: false });
    if (!ctx) return;
    if (canvas.width !== CANVAS_SIZE || canvas.height !== CANVAS_SIZE) {
      canvas.width = CANVAS_SIZE;
      canvas.height = CANVAS_SIZE;
    }

    const cx = CANVAS_SIZE / 2;
    const cy = CANVAS_SIZE / 2;
    const R = rMaxPx();
    const rangeMax = Math.max(0.5, rangeMaxRef.current || 5);
    const amin = angleMinRef.current;
    const amax = angleMaxRef.current;
    const hasSector = amin != null && amax != null && Number.isFinite(amin) && Number.isFinite(amax);
    const a0 = hasSector ? Math.min(amin!, amax!) : -Math.PI;
    const a1 = hasSector ? Math.max(amin!, amax!) : Math.PI;

    ctx.fillStyle = "#000000";
    ctx.fillRect(0, 0, CANVAS_SIZE, CANVAS_SIZE);
    ctx.beginPath();
    ctx.arc(cx, cy, R, 0, Math.PI * 2);
    ctx.fillStyle = "#000000";
    ctx.fill();

    if (hasSector && viewModeRef.current === "echo") {
      ctx.beginPath();
      ctx.moveTo(cx, cy);
      for (let i = 0; i <= 64; i++) {
        const a = a0 + ((a1 - a0) * i) / 64;
        const [px, py] = sonarToScreen(cx, cy, a, R);
        ctx.lineTo(px, py);
      }
      ctx.closePath();
      ctx.fillStyle = "#000000";
      ctx.fill();
    }

    const inten = activeIntensity();
    if (inten) {
      const img = ctx.createImageData(CANVAS_SIZE, CANVAS_SIZE);
      const d = img.data;
      const Rsq = R * R;
      for (let i = 0; i < inten.length; i++) {
        const v = inten[i];
        const o = i * 4;
        if (!v) {
          d[o + 3] = 0;
          continue;
        }
        const px = i % CANVAS_SIZE;
        const py = (i / CANVAS_SIZE) | 0;
        const dx = px - cx;
        const dy = py - cy;
        const rangeFrac = R > 0 ? Math.min(1, Math.sqrt(dx * dx + dy * dy) / R) : 0;
        if (dx * dx + dy * dy > Rsq) {
          d[o + 3] = 0;
          continue;
        }
        const [r, g, b] = colorize(v, rangeFrac);
        d[o] = r;
        d[o + 1] = g;
        d[o + 2] = b;
        d[o + 3] = 255;
      }
      if (!overlayTmpRef.current) {
        overlayTmpRef.current = document.createElement("canvas");
        overlayTmpRef.current.width = CANVAS_SIZE;
        overlayTmpRef.current.height = CANVAS_SIZE;
      }
      const tmp = overlayTmpRef.current;
      const tctx = tmp.getContext("2d");
      if (tctx) {
        tctx.putImageData(img, 0, 0);
        // Clip sonar disk so square image corners stay black.
        ctx.save();
        ctx.beginPath();
        ctx.arc(cx, cy, R, 0, Math.PI * 2);
        ctx.clip();
        ctx.drawImage(tmp, 0, 0);
        ctx.restore();
      }
    }

    const ringCount = Math.max(1, Math.min(8, Math.round(rangeMax)));
    ctx.strokeStyle = "rgba(120, 160, 190, 0.45)";
    ctx.fillStyle = "rgba(170, 190, 210, 0.85)";
    ctx.lineWidth = 1;
    ctx.font = "11px ui-monospace, monospace";
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    for (let k = 1; k <= ringCount; k++) {
      const meters = (rangeMax * k) / ringCount;
      const r = (R * k) / ringCount;
      ctx.beginPath();
      ctx.arc(cx, cy, r, 0, Math.PI * 2);
      ctx.stroke();
      const label =
        meters >= 10 ? `${meters.toFixed(0)}m` : meters < 1 ? `${meters.toFixed(1)}m` : `${meters.toFixed(0)}m`;
      // Ring labels sit just right of the vertical axis so they don't collide with the AFT label.
      ctx.textAlign = "left";
      ctx.fillText(label, cx + 16, cy + r + 10);
    }

    ctx.beginPath();
    ctx.moveTo(cx, cy - R);
    ctx.lineTo(cx, cy + R);
    ctx.moveTo(cx - R, cy);
    ctx.lineTo(cx + R, cy);
    ctx.stroke();

    ctx.fillStyle = "rgba(200, 220, 240, 0.9)";
    ctx.font = "bold 13px ui-sans-serif, system-ui, sans-serif";
    ctx.textAlign = "center";
    ctx.fillText("FWD", cx, cy - R - 14);
    ctx.fillText("AFT", cx, cy + R + 14);
    ctx.fillText("PORT", cx - R - 14, cy);
    ctx.fillText("STBD", cx + R + 14, cy);

    if (viewModeRef.current === "echo" && beamAngleRef.current != null && Number.isFinite(beamAngleRef.current)) {
      const a = beamAngleRef.current;
      ctx.strokeStyle = "rgba(255, 255, 255, 0.85)";
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      ctx.moveTo(cx, cy);
      const [bx, by] = sonarToScreen(cx, cy, a, R);
      ctx.lineTo(bx, by);
      ctx.stroke();
    }

    // Vehicle marker
    ctx.fillStyle = "rgba(255, 235, 59, 0.95)";
    ctx.beginPath();
    ctx.moveTo(cx, cy - 8);
    ctx.lineTo(cx + 6, cy + 7);
    ctx.lineTo(cx - 6, cy + 7);
    ctx.closePath();
    ctx.fill();
  }

  function scheduleDraw() {
    if (drawRafRef.current != null) return;
    drawRafRef.current = requestAnimationFrame(() => {
      drawRafRef.current = null;
      renderFrame();
    });
  }

  function paintEcho(msg: EchoMsg) {
    const inten = ensureIntensity("echo");
    const angle = Number(msg.angle);
    if (!Number.isFinite(angle)) return;
    const samples = msg.intensities;
    const n =
      typeof msg.number_of_samples === "number" && msg.number_of_samples > 0
        ? msg.number_of_samples
        : Array.isArray(samples)
          ? samples.length
          : typeof samples === "string"
            ? samples.length
            : 0;
    if (n <= 0) return;

    const rangeMax = Math.max(0.5, Number(msg.range) || rangeMaxRef.current || 5);
    rangeMaxRef.current = rangeMax;
    beamAngleRef.current = angle;

    if (angleMinRef.current == null || angle < angleMinRef.current) angleMinRef.current = angle;
    if (angleMaxRef.current == null || angle > angleMaxRef.current) angleMaxRef.current = angle;

    // Learn step from consecutive rays (fallback until /scan angle_increment arrives).
    const prev = lastEchoAngleRef.current;
    if (prev != null && Number.isFinite(prev)) {
      const d = Math.abs(angle - prev);
      // Ignore wrap / sector reverse jumps when estimating step.
      if (d > 1e-4 && d < Math.PI / 2) {
        angleStepRef.current = angleStepRef.current * 0.7 + d * 0.3;
      }
    }
    lastEchoAngleRef.current = angle;

    const cx = CANVAS_SIZE / 2;
    const cy = CANVAS_SIZE / 2;
    const R = rMaxPx();
    // Match driver sector paint: clear this beam wedge, then overwrite (no forever max-blend).
    const halfStep = Math.max(0.006, Math.abs(angleStepRef.current) * 0.5);
    const angSamples = Math.max(3, Math.ceil((2 * halfStep) / 0.004));

    const plotAt = (a: number, r: number, value: number) => {
      const [sx, sy] = sonarToScreen(cx, cy, a, r);
      const x = Math.round(sx);
      const y = Math.round(sy);
      if (x < 0 || y < 0 || x >= CANVAS_SIZE || y >= CANVAS_SIZE) return;
      inten[y * CANVAS_SIZE + x] = value;
    };

    // 1) Clear previous returns in this bearing wedge.
    for (let i = 0; i < n; i++) {
      const r = ((i + 0.5) / n) * R;
      for (let s = 0; s <= angSamples; s++) {
        const a = angle - halfStep + ((2 * halfStep) * s) / angSamples;
        plotAt(a, r, 0);
      }
    }

    // 2) Paint current echo (overwrite). Near-center collisions keep the stronger sample.
    for (let i = 0; i < n; i++) {
      const v = intensityAt(samples, i) & 0xff;
      const r = ((i + 0.5) / n) * R;
      for (let s = 0; s <= angSamples; s++) {
        const a = angle - halfStep + ((2 * halfStep) * s) / angSamples;
        const [sx, sy] = sonarToScreen(cx, cy, a, r);
        const x = Math.round(sx);
        const y = Math.round(sy);
        if (x < 0 || y < 0 || x >= CANVAS_SIZE || y >= CANVAS_SIZE) continue;
        const idx = y * CANVAS_SIZE + x;
        if (v >= inten[idx]) inten[idx] = v;
      }
    }
    if (viewModeRef.current === "echo") scheduleDraw();
  }

  function paintImage(msg: ImageMsg) {
    const w = Number(msg.width) || 0;
    const h = Number(msg.height) || 0;
    if (w <= 0 || h <= 0) return;
    const enc = String(msg.encoding || "mono8").toLowerCase();
    if (enc !== "mono8" && enc !== "8uc1") {
      setErr(`Unsupported /scan_image encoding: ${enc} (need mono8)`);
      return;
    }
    const step = typeof msg.step === "number" && msg.step > 0 ? msg.step : w;
    const bytes = decodeImageBytes(msg.data, step * h);
    if (!bytes || bytes.length < w) return;

    const inten = ensureIntensity("image");
    inten.fill(0);

    const cx = CANVAS_SIZE / 2;
    const cy = CANVAS_SIZE / 2;
    const R = rMaxPx();
    const scale = (2 * R) / Math.min(w, h);
    const x0 = cx - (w * scale) / 2;
    const y0 = cy - (h * scale) / 2;

    for (let py = 0; py < CANVAS_SIZE; py++) {
      for (let px = 0; px < CANVAS_SIZE; px++) {
        const dx = px - cx;
        const dy = py - cy;
        if (dx * dx + dy * dy > R * R) continue;
        // Driver image has angle 0 at the top (and +angle to the left). Its left-right is already
        // consistent with the echo view, so only flip vertically to put angle 0 (aft) at the bottom.
        const sx = Math.floor((px - x0) / scale);
        const sy = Math.floor(h - (py - y0) / scale);
        if (sx < 0 || sy < 0 || sx >= w || sy >= h) continue;
        const v = bytes[sy * step + sx] & 0xff;
        if (v > 0) inten[py * CANVAS_SIZE + px] = v;
      }
    }
    if (viewModeRef.current === "image") scheduleDraw();
  }

  function unsubscribeAll(list: any[]) {
    for (const s of list) {
      try {
        s.unsubscribe();
      } catch {
        /* ignore */
      }
    }
  }

  function stopEcho() {
    unsubscribeAll(subsEchoRef.current);
    subsEchoRef.current = [];
    liveEchoRef.current = false;
    setLiveEcho(false);
  }

  function stopImage() {
    unsubscribeAll(subsImageRef.current);
    subsImageRef.current = [];
    liveImageRef.current = false;
    setLiveImage(false);
  }

  function stopInternal() {
    if (drawRafRef.current != null) {
      cancelAnimationFrame(drawRafRef.current);
      drawRafRef.current = null;
    }
    stopEcho();
    stopImage();
  }

  useImperativeHandle(ref, () => ({ stop: stopInternal }), []);

  useEffect(() => {
    ensureIntensity("echo");
    ensureIntensity("image");
    renderFrame();
    return () => stopInternal();
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, []);

  useEffect(() => {
    scheduleDraw();
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [colorScale, brightness, contrast, rangeBoost, viewMode]);

  function startEcho() {
    stopEcho();
    setErr(null);
    const ros = getRos();
    if (!ros) {
      setErr("Rosbridge not connected (port 9090).");
      return;
    }

    angleMinRef.current = null;
    angleMaxRef.current = null;
    beamAngleRef.current = null;
    lastEchoAngleRef.current = null;
    angleStepRef.current = 0.0157;
    clearIntensity("echo");
    liveEchoRef.current = true;
    setLiveEcho(true);

    const echo = new ROSLIB.Topic({
      ros,
      name: ECHO_TOPIC,
      messageType: ECHO_TYPE,
      compression: "none",
    });
    echo.subscribe((msg: EchoMsg) => {
      if (!liveEchoRef.current) return;
      paintEcho(msg);
    });

    const scan = new ROSLIB.Topic({
      ros,
      name: SCAN_TOPIC,
      messageType: SCAN_TYPE,
      compression: "none",
    });
    scan.subscribe((msg: ScanMsg) => {
      if (!liveEchoRef.current) return;
      if (typeof msg.angle_min === "number" && typeof msg.angle_max === "number") {
        const lo = Math.min(msg.angle_min, msg.angle_max);
        const hi = Math.max(msg.angle_min, msg.angle_max);
        angleMinRef.current = lo;
        angleMaxRef.current = hi;
        if (viewModeRef.current === "echo") scheduleDraw();
      }
      if (typeof msg.angle_increment === "number" && Number.isFinite(msg.angle_increment) && msg.angle_increment !== 0) {
        angleStepRef.current = Math.abs(msg.angle_increment);
      }
      if (typeof msg.range_max === "number" && msg.range_max > 0) {
        rangeMaxRef.current = msg.range_max;
        if (viewModeRef.current === "echo") scheduleDraw();
      }
    });

    subsEchoRef.current = [echo, scan];
  }

  function startImage() {
    stopImage();
    setErr(null);
    const ros = getRos();
    if (!ros) {
      setErr("Rosbridge not connected (port 9090).");
      return;
    }

    clearIntensity("image");
    liveImageRef.current = true;
    setLiveImage(true);

    const image = new ROSLIB.Topic({
      ros,
      name: IMAGE_TOPIC,
      messageType: IMAGE_TYPE,
      compression: "none",
    });
    image.subscribe((msg: ImageMsg) => {
      if (!liveImageRef.current) return;
      paintImage(msg);
    });

    const scan = new ROSLIB.Topic({
      ros,
      name: SCAN_TOPIC,
      messageType: SCAN_TYPE,
      compression: "none",
    });
    scan.subscribe((msg: ScanMsg) => {
      if (!liveImageRef.current) return;
      if (typeof msg.range_max === "number" && msg.range_max > 0) {
        rangeMaxRef.current = msg.range_max;
        if (viewModeRef.current === "image") scheduleDraw();
      }
    });

    subsImageRef.current = [image, scan];
  }

  function selectTab(_e: React.SyntheticEvent, next: ViewMode) {
    if (next === viewMode) return;
    setViewMode(next);
  }

  useEffect(() => {
    if (!autoStart) return;
    startEcho();
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [autoStart]);

  const activeScale = COLOR_SCALES.find((s) => s.id === colorScale) ?? COLOR_SCALES[0];
  const activeLive = viewMode === "echo" ? liveEcho : liveImage;

  return (
    <Box sx={{ display: "flex", flexDirection: "column", gap: 1, height: "100%", minHeight: 0 }}>
      <Box
        sx={{
          display: "flex",
          alignItems: "center",
          gap: 1,
          borderBottom: 1,
          borderColor: "divider",
          flexShrink: 0,
        }}
      >
        <Tabs
          value={viewMode}
          onChange={selectTab}
          textColor="inherit"
          TabIndicatorProps={{ sx: { backgroundColor: "#ffeb3b", height: 2 } }}
          sx={{
            minHeight: 40,
            flex: 1,
            "& .MuiTab-root": {
              minHeight: 40,
              py: 0.5,
              textTransform: "none",
              color: "rgba(255,255,255,0.55)",
            },
            "& .MuiTab-root.Mui-selected": { color: "#ffeb3b" },
          }}
        >
          <Tab
            value="echo"
            label={liveEcho ? "scan_echo · live" : "scan_echo"}
          />
          <Tab
            value="image"
            label={liveImage ? "scan_image · live" : "scan_image"}
          />
        </Tabs>
        {onMaximize && !maximized && (
          <IconButton
            size="small"
            aria-label="Maximize Ping360"
            onClick={onMaximize}
            sx={{ color: "#fff", p: 0.25, mr: 0.5 }}
          >
            <ZoomOutMapRoundedIcon sx={{ fontSize: 18 }} />
          </IconButton>
        )}
      </Box>

      <Stack direction="row" spacing={1} alignItems="center" flexWrap="wrap" useFlexGap>
        {viewMode === "echo" ? (
          <>
            <Button size="small" variant="contained" onClick={startEcho} disabled={liveEcho}>
              Start echo
            </Button>
            <Button size="small" variant="outlined" onClick={stopEcho} disabled={!liveEcho}>
              Stop echo
            </Button>
          </>
        ) : (
          <>
            <Button size="small" variant="contained" onClick={startImage} disabled={liveImage}>
              Start image
            </Button>
            <Button size="small" variant="outlined" onClick={stopImage} disabled={!liveImage}>
              Stop image
            </Button>
          </>
        )}
        <Button
          size="small"
          variant="outlined"
          onClick={() => clearIntensity(viewMode)}
        >
          Clear
        </Button>
        <Typography variant="caption" sx={{ opacity: 0.55 }}>
          {viewMode === "echo" ? "/scan_echo · ray PPI" : "/scan_image · driver PPI"}
          {activeLive ? " · receiving" : ""}
        </Typography>
      </Stack>

      {err && <Alert severity="error">{err}</Alert>}

      <Box
        sx={{
          flex: 1,
          minHeight: maximized ? 0 : 400,
          display: "flex",
          alignItems: "stretch",
          gap: 1.5,
          minWidth: 0,
        }}
      >
        <Box
          ref={vizBoxRef}
          sx={{
            flex: 1,
            minWidth: 0,
            minHeight: maximized ? 0 : 400,
            display: "flex",
            alignItems: "center",
            justifyContent: "center",
            bgcolor: "#000000",
            borderRadius: 1,
            overflow: "hidden",
          }}
        >
          <canvas
            ref={canvasRef}
            width={CANVAS_SIZE}
            height={CANVAS_SIZE}
            style={{
              display: "block",
              width: dispSize,
              height: dispSize,
              maxWidth: "100%",
              maxHeight: "100%",
              aspectRatio: "1 / 1",
              objectFit: "contain",
            }}
          />
        </Box>

        <Box
          sx={{
            width: maximized ? 140 : 168,
            flexShrink: 0,
            display: "flex",
            flexDirection: "column",
            gap: 1.25,
            pt: 0.5,
          }}
        >
          <Box sx={{ px: 0.5 }}>
            <Typography variant="caption" sx={{ opacity: 0.7, display: "block", mb: 0.25 }}>
              Contrast {contrast.toFixed(2)}
            </Typography>
            <Slider
              size="small"
              min={0}
              max={1}
              step={0.01}
              value={contrast}
              onChange={(_e, v) => setContrast(v as number)}
              sx={{ color: "#ffeb3b", py: 0.5 }}
            />
            <Typography variant="caption" sx={{ opacity: 0.7, display: "block", mb: 0.25 }}>
              Brightness {brightness.toFixed(2)}
            </Typography>
            <Slider
              size="small"
              min={0}
              max={1}
              step={0.01}
              value={brightness}
              onChange={(_e, v) => setBrightness(v as number)}
              sx={{ color: "#ffeb3b", py: 0.5 }}
            />
            <Typography variant="caption" sx={{ opacity: 0.7, display: "block", mb: 0.25 }}>
              Range Boost {rangeBoost.toFixed(2)}
            </Typography>
            <Slider
              size="small"
              min={0}
              max={1}
              step={0.01}
              value={rangeBoost}
              onChange={(_e, v) => setRangeBoost(v as number)}
              sx={{ color: "#ffeb3b", py: 0.5 }}
            />
            <Button
              size="small"
              variant="text"
              onClick={() => {
                setContrast(0.3);
                setBrightness(0.5);
                setRangeBoost(0);
              }}
              sx={{ textTransform: "none", px: 0, minWidth: 0, fontSize: 11, opacity: 0.75 }}
            >
              Reset (SonarView defaults)
            </Button>
          </Box>

          <FormControl size="small" fullWidth>
            <InputLabel id="ping360-color-scale-label">Color Scale</InputLabel>
            <Select
              labelId="ping360-color-scale-label"
              label="Color Scale"
              value={colorScale}
              onChange={(e) => setColorScale(e.target.value as ColorScaleId)}
              renderValue={(v) => {
                const s = COLOR_SCALES.find((x) => x.id === v) ?? COLOR_SCALES[0];
                return s.label;
              }}
            >
              {COLOR_SCALES.map((s) => (
                <MenuItem key={s.id} value={s.id}>
                  <Box sx={{ display: "flex", flexDirection: "column", gap: 0.5, width: "100%" }}>
                    <Typography variant="caption">{s.label}</Typography>
                    <Box
                      sx={{
                        height: 12,
                        borderRadius: 6,
                        background: gradientCss(s.stops),
                        width: "100%",
                      }}
                    />
                  </Box>
                </MenuItem>
              ))}
            </Select>
          </FormControl>

          <Box
            sx={{
              flex: 1,
              minHeight: maximized ? 80 : 120,
              borderRadius: 1,
              background: gradientCssVertical(activeScale.stops),
              border: "1px solid rgba(255,255,255,0.12)",
            }}
          />
        </Box>
      </Box>
    </Box>
  );
});
