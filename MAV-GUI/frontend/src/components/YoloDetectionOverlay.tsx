import { useEffect, useRef, useState } from "react";
import ROSLIB from "roslib";
import { getTopicTypeViaRosapi, normalizeRoslibMessageType } from "../ros/rosbridgeTopic";

const DET_TOPIC = "/perception/camera_detections_2d";
const DET_STRIDE = 8;

type Det = {
  classId: number;
  u: number;
  v: number;
  w: number;
  h: number;
  conf: number;
  imgW: number;
  imgH: number;
  uLeft: number | null;
  uRight: number | null;
};

type Props = {
  getRos: () => any | null;
  /** When false, unsubscribe and clear. */
  active: boolean;
};

function decodeDetections(data: number[]): Det[] {
  if (!Array.isArray(data) || data.length < 4) return [];
  const imgW = Math.max(1, Math.round(data[1]));
  const imgH = Math.max(1, Math.round(data[2]));
  const count = Math.max(0, Math.round(data[3]));
  const out: Det[] = [];
  let o = 4;
  for (let i = 0; i < count; i++) {
    if (o + DET_STRIDE > data.length) break;
    const uLeft = data[o + 5];
    const uRight = data[o + 6];
    out.push({
      classId: Math.round(data[o]),
      u: data[o + 1],
      v: data[o + 2],
      w: data[o + 3],
      h: data[o + 4],
      uLeft: Number.isFinite(uLeft) && uLeft >= 0 ? uLeft : null,
      uRight: Number.isFinite(uRight) && uRight >= 0 ? uRight : null,
      conf: data[o + 7],
      imgW,
      imgH,
    });
    o += DET_STRIDE;
  }
  return out;
}

const COLORS = ["#00e676", "#ffea00", "#40c4ff", "#ff1744", "#e040fb", "#ff9100"];

/**
 * Canvas overlay for YOLO boxes on the front MJPEG feed (object-fit: contain).
 * Subscribes to /perception/camera_detections_2d when active.
 */
export function YoloDetectionOverlay({ getRos, active }: Props) {
  const canvasRef = useRef<HTMLCanvasElement | null>(null);
  const wrapRef = useRef<HTMLDivElement | null>(null);
  const detsRef = useRef<Det[]>([]);
  const [count, setCount] = useState(0);

  useEffect(() => {
    if (!active) {
      detsRef.current = [];
      setCount(0);
      return;
    }
    let sub: any = null;
    let cancelled = false;

    void (async () => {
      const ros = getRos();
      if (!ros) return;
      try {
        let messageType = "std_msgs/msg/Float64MultiArray";
        try {
          const t = await getTopicTypeViaRosapi(ros, DET_TOPIC);
          if (t) messageType = normalizeRoslibMessageType(t);
        } catch {
          /* topic may appear only after object tracking starts */
        }
        if (cancelled) return;
        sub = new ROSLIB.Topic({ ros, name: DET_TOPIC, messageType });
        sub.subscribe((msg: { data?: number[] }) => {
          const dets = decodeDetections(msg?.data ?? []);
          detsRef.current = dets;
          setCount(dets.length);
        });
      } catch {
        /* ignore */
      }
    })();

    return () => {
      cancelled = true;
      try {
        sub?.unsubscribe?.();
      } catch {
        /* ignore */
      }
    };
  }, [active, getRos]);

  useEffect(() => {
    let raf = 0;
    const draw = () => {
      const canvas = canvasRef.current;
      const wrap = wrapRef.current;
      if (canvas && wrap) {
        const cw = wrap.clientWidth;
        const ch = wrap.clientHeight;
        if (canvas.width !== cw || canvas.height !== ch) {
          canvas.width = cw;
          canvas.height = ch;
        }
        const ctx = canvas.getContext("2d");
        if (ctx) {
          ctx.clearRect(0, 0, cw, ch);
          const dets = detsRef.current;
          if (dets.length > 0) {
            const imgW = dets[0].imgW;
            const imgH = dets[0].imgH;
            const scale = Math.min(cw / imgW, ch / imgH);
            const dw = imgW * scale;
            const dh = imgH * scale;
            const ox = (cw - dw) / 2;
            const oy = (ch - dh) / 2;

            for (const d of dets) {
              const color = COLORS[Math.abs(d.classId) % COLORS.length];
              const x = ox + (d.u - d.w / 2) * scale;
              const y = oy + (d.v - d.h / 2) * scale;
              const bw = d.w * scale;
              const bh = d.h * scale;
              ctx.strokeStyle = color;
              ctx.lineWidth = 2;
              ctx.strokeRect(x, y, bw, bh);
              if (d.uLeft != null) {
                const lx = ox + d.uLeft * scale;
                ctx.beginPath();
                ctx.moveTo(lx, y);
                ctx.lineTo(lx, y + bh);
                ctx.stroke();
              }
              if (d.uRight != null) {
                const rx = ox + d.uRight * scale;
                ctx.beginPath();
                ctx.moveTo(rx, y);
                ctx.lineTo(rx, y + bh);
                ctx.stroke();
              }
              const label = `cls ${d.classId} ${(d.conf * 100).toFixed(0)}%`;
              ctx.font = "bold 11px monospace";
              const tw = ctx.measureText(label).width + 6;
              ctx.fillStyle = "rgba(0,0,0,0.65)";
              ctx.fillRect(x, Math.max(0, y - 14), tw, 14);
              ctx.fillStyle = color;
              ctx.fillText(label, x + 3, Math.max(10, y - 3));
            }
          }
        }
      }
      raf = window.requestAnimationFrame(draw);
    };
    raf = window.requestAnimationFrame(draw);
    return () => window.cancelAnimationFrame(raf);
  }, []);

  if (!active) return null;

  return (
    <div
      ref={wrapRef}
      style={{
        position: "absolute",
        inset: 0,
        pointerEvents: "none",
        zIndex: 2,
      }}
    >
      <canvas
        ref={canvasRef}
        style={{ position: "absolute", inset: 0, width: "100%", height: "100%" }}
      />
      {count > 0 && (
        <div
          style={{
            position: "absolute",
            top: 4,
            left: 4,
            background: "rgba(0,0,0,0.55)",
            color: "#00e676",
            fontFamily: "monospace",
            fontSize: 10,
            fontWeight: 700,
            padding: "2px 6px",
            borderRadius: 3,
          }}
        >
          YOLO {count}
        </div>
      )}
    </div>
  );
}
