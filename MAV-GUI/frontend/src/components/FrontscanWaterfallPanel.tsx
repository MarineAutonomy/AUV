import { forwardRef, useEffect, useImperativeHandle, useRef, useState } from "react";
import { Alert, Box, Button } from "@mui/material";
import ROSLIB from "roslib";

const DEFAULT_TOPIC = "/frontscan450/range";
const MSG_TYPE = "frontscan_ros2/msg/FrontScanSonar";
const MAX_ROWS = 512;

function dbToRgb(value: number, minDb: number, maxDb: number): [number, number, number] {
  let t = (value - minDb) / (maxDb - minDb);
  if (!Number.isFinite(t)) t = 0;
  t = Math.max(0, Math.min(1, t));
  const r = Math.floor(255 * Math.max(0, Math.min(1, (t - 0.5) * 2)));
  const g = Math.floor(255 * Math.max(0, Math.min(1, t * 1.4)));
  const b = Math.floor(255 * Math.max(0, Math.min(1, 1 - t * 1.2)));
  return [r, g, b];
}

class WaterfallPlot {
  private ctx: CanvasRenderingContext2D;
  private maxRows: number;
  private width = 0;
  private height: number;
  rangeLabel = "";

  constructor(
    private canvas: HTMLCanvasElement,
    maxRows: number
  ) {
    const ctx = canvas.getContext("2d", { alpha: false });
    if (!ctx) throw new Error("2d context unavailable");
    this.ctx = ctx;
    this.maxRows = maxRows;
    this.height = maxRows;
  }

  clear() {
    if (this.width > 0) {
      this.ctx.fillStyle = "#010409";
      this.ctx.fillRect(0, 0, this.width, this.height);
    }
  }

  addRow(samples: number[], minDb: number, maxDb: number, startMm: number, lengthMm: number) {
    const n = samples.length;
    if (n === 0) return;

    if (this.width !== n) {
      this.width = n;
      this.canvas.width = n;
      this.canvas.height = this.height;
      this.clear();
    }

    this.rangeLabel = `${(startMm / 1000).toFixed(1)}–${((startMm + lengthMm) / 1000).toFixed(1)} m`;

    this.ctx.drawImage(this.canvas, 0, 0, this.width, this.height - 1, 0, 1, this.width, this.height - 1);

    const imageData = this.ctx.createImageData(n, 1);
    const data = imageData.data;
    for (let i = 0; i < n; i++) {
      const [r, g, b] = dbToRgb(samples[i], minDb, maxDb);
      const idx = i * 4;
      data[idx] = r;
      data[idx + 1] = g;
      data[idx + 2] = b;
      data[idx + 3] = 255;
    }
    this.ctx.putImageData(imageData, 0, 0);
  }
}

type FrontscanMsg = {
  scaled_data?: number[];
  min_pwr_db?: number;
  max_pwr_db?: number;
  start_mm?: number;
  length_mm?: number;
  ping_number?: number;
  num_results?: number;
};

export type FrontscanWaterfallPanelHandle = { stop: () => void };

type Props = {
  getRos: () => any | null;
};

export const FrontscanWaterfallPanel = forwardRef<FrontscanWaterfallPanelHandle, Props>(
  function FrontscanWaterfallPanel({ getRos }, ref) {
    const canvasRef = useRef<HTMLCanvasElement>(null);
    const plotRef = useRef<WaterfallPlot | null>(null);
    const topicRef = useRef<any>(null);
    const liveRef = useRef(false);

    const [live, setLive] = useState(false);
    const [err, setErr] = useState("");

    function stopInternal() {
      try {
        topicRef.current?.unsubscribe();
      } catch {
        /* ignore */
      }
      topicRef.current = null;
      liveRef.current = false;
      setLive(false);
    }

    useImperativeHandle(ref, () => ({ stop: stopInternal }), []);

    useEffect(() => () => stopInternal(), []);

    function clearPlot() {
      plotRef.current?.clear();
    }

    function start() {
      stopInternal();
      setErr("");
      const canvas = canvasRef.current;
      if (!canvas) return;

      const ros = getRos();
      if (!ros) {
        setErr("No rosbridge connection (check vehicle host and port 9090).");
        return;
      }

      plotRef.current = new WaterfallPlot(canvas, MAX_ROWS);
      liveRef.current = true;
      setLive(true);

      const topic = new ROSLIB.Topic({
        ros,
        name: DEFAULT_TOPIC,
        messageType: MSG_TYPE,
        compression: "none",
      });
      topicRef.current = topic;

      topic.subscribe((msg: FrontscanMsg) => {
        if (!liveRef.current) return;
        const data = msg.scaled_data ?? [];
        plotRef.current?.addRow(
          data,
          msg.min_pwr_db ?? 0,
          msg.max_pwr_db ?? 1,
          msg.start_mm ?? 0,
          msg.length_mm ?? 0
        );
      });
    }

    return (
      <Box sx={{ display: "flex", flexDirection: "column", gap: 1.25, height: "100%", minHeight: 0 }}>
        <Box sx={{ display: "flex", alignItems: "center", gap: 1, flexWrap: "wrap" }}>
          <Button size="small" variant="contained" onClick={start} disabled={live}>
            Start
          </Button>
          <Button size="small" variant="outlined" onClick={stopInternal} disabled={!live}>
            Stop
          </Button>
          <Button size="small" variant="outlined" onClick={clearPlot}>
            Clear
          </Button>
        </Box>

        {err && <Alert severity="error">{err}</Alert>}

        <Box
          sx={{
            flex: 1,
            minHeight: 220,
            bgcolor: "#010409",
            borderRadius: 1,
            overflow: "hidden",
            display: "flex",
            alignItems: "stretch",
          }}
        >
          <canvas
            ref={canvasRef}
            style={{ width: "100%", height: "100%", objectFit: "fill", imageRendering: "pixelated" }}
          />
        </Box>
      </Box>
    );
  }
);
