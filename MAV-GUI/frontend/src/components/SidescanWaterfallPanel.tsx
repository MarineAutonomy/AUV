import { useCallback, useEffect, useRef, useState } from "react";
import { Alert, Box, Button, Typography } from "@mui/material";
import ROSLIB from "roslib";

const DEFAULT_TOPIC = "/omniscan450/range";
const MSG_TYPE = "sidescan_ros2/msg/SideScanSonar";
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

type SidescanMsg = {
  port_scaled_data?: number[];
  starboard_scaled_data?: number[];
  port_min_pwr_db?: number;
  port_max_pwr_db?: number;
  starboard_min_pwr_db?: number;
  starboard_max_pwr_db?: number;
  start_mm?: number;
  length_mm?: number;
  port_ping_number?: number;
  starboard_ping_number?: number;
};

type Props = {
  getRos: () => any | null;
};

export function SidescanWaterfallPanel({ getRos }: Props) {
  const portCanvasRef = useRef<HTMLCanvasElement>(null);
  const starboardCanvasRef = useRef<HTMLCanvasElement>(null);
  const portPlotRef = useRef<WaterfallPlot | null>(null);
  const starboardPlotRef = useRef<WaterfallPlot | null>(null);
  const topicRef = useRef<any>(null);

  const [pingInfo, setPingInfo] = useState("Waiting for pings…");
  const [err, setErr] = useState("");

  const clearPlots = useCallback(() => {
    portPlotRef.current?.clear();
    starboardPlotRef.current?.clear();
    setPingInfo("Cleared — waiting for pings…");
  }, []);

  useEffect(() => {
    const portCanvas = portCanvasRef.current;
    const starboardCanvas = starboardCanvasRef.current;
    if (!portCanvas || !starboardCanvas) return;

    portPlotRef.current = new WaterfallPlot(portCanvas, MAX_ROWS);
    starboardPlotRef.current = new WaterfallPlot(starboardCanvas, MAX_ROWS);

    const ros = getRos();
    if (!ros) {
      setErr("No rosbridge connection (check vehicle host and port 9090).");
      return;
    }

    setErr("");

    const onError = () => {
      setErr("rosbridge connection error.");
    };

    ros.on("error", onError);

    const topic = new ROSLIB.Topic({
      ros,
      name: DEFAULT_TOPIC,
      messageType: MSG_TYPE,
      compression: "none",
    });
    topicRef.current = topic;

    topic.subscribe((msg: SidescanMsg) => {
      const portData = msg.port_scaled_data ?? [];
      const starboardData = msg.starboard_scaled_data ?? [];

      portPlotRef.current?.addRow(
        portData,
        msg.port_min_pwr_db ?? 0,
        msg.port_max_pwr_db ?? 1,
        msg.start_mm ?? 0,
        msg.length_mm ?? 0
      );
      starboardPlotRef.current?.addRow(
        starboardData,
        msg.starboard_min_pwr_db ?? 0,
        msg.starboard_max_pwr_db ?? 1,
        msg.start_mm ?? 0,
        msg.length_mm ?? 0
      );

      const rangeLabel = portPlotRef.current?.rangeLabel ?? "";
      setPingInfo(
        `Port ping #${msg.port_ping_number ?? "—"} · Starboard ping #${msg.starboard_ping_number ?? "—"} · ` +
          `${portData.length} bins · ${rangeLabel}`
      );
    });

    return () => {
      topic.unsubscribe();
      topicRef.current = null;
      ros.off("error", onError);
    };
  }, [getRos]);

  return (
    <Box sx={{ p: 2, display: "flex", flexDirection: "column", gap: 1.5, flex: 1, minHeight: 0, overflow: "hidden" }}>
      <Alert severity="info">
        Live waterfall from <code>{DEFAULT_TOPIC}</code> via rosbridge. Launch the sidescan driver with{" "}
        <code>ros2 launch sidescan_ros2 sidescan.launch.py</code> (no separate rosbridge needed).
      </Alert>

      <Box sx={{ display: "flex", alignItems: "center", gap: 2, flexWrap: "wrap" }}>
        <Typography variant="body2" sx={{ fontFamily: "monospace", opacity: 0.85, flex: 1 }}>
          {pingInfo}
        </Typography>
        <Button size="small" variant="outlined" onClick={clearPlots}>
          Clear
        </Button>
      </Box>

      {err && <Alert severity="error">{err}</Alert>}

      <Box sx={{ display: "grid", gridTemplateRows: "1fr 1fr", gap: 1.5, flex: 1, minHeight: 0 }}>
        <Box sx={{ display: "flex", flexDirection: "column", minHeight: 0 }}>
          <Typography variant="caption" sx={{ mb: 0.5, opacity: 0.8 }}>
            Port
          </Typography>
          <Box
            sx={{
              flex: 1,
              minHeight: 120,
              bgcolor: "#010409",
              borderRadius: 1,
              overflow: "hidden",
              display: "flex",
              alignItems: "stretch",
            }}
          >
            <Box
              component="canvas"
              ref={portCanvasRef}
              sx={{ width: "100%", height: "100%", imageRendering: "pixelated" }}
            />
          </Box>
        </Box>
        <Box sx={{ display: "flex", flexDirection: "column", minHeight: 0 }}>
          <Typography variant="caption" sx={{ mb: 0.5, opacity: 0.8 }}>
            Starboard
          </Typography>
          <Box
            sx={{
              flex: 1,
              minHeight: 120,
              bgcolor: "#010409",
              borderRadius: 1,
              overflow: "hidden",
              display: "flex",
              alignItems: "stretch",
            }}
          >
            <Box
              component="canvas"
              ref={starboardCanvasRef}
              sx={{ width: "100%", height: "100%", imageRendering: "pixelated" }}
            />
          </Box>
        </Box>
      </Box>
    </Box>
  );
}
