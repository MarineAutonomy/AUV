import { useEffect, useRef, useState } from "react";
import { Box, Typography } from "@mui/material";
import ROSLIB from "roslib";
import { extractNumericSeries } from "../ros/plotExtract";
import { getTopicTypeViaRosapi, normalizeRoslibMessageType } from "../ros/rosbridgeTopic";

type Props = {
  getRos: () => any | null;
  offlinePreview?: boolean;
};

type PoseNed = {
  x: number;
  y: number;
  z: number;
  rollDeg: number;
  pitchDeg: number;
  yawDeg: number;
};

const ODOM_TOPIC = "/navigation/odometry";

function fmt(v: number | null | undefined, digits = 2): string {
  if (v == null || !Number.isFinite(v)) return "—";
  return v.toFixed(digits);
}

function pickPose(series: Record<string, number>): PoseNed | null {
  const x = series["pos.x"] ?? series["position.x"] ?? series["pose.pose.position.x"];
  const y = series["pos.y"] ?? series["position.y"] ?? series["pose.pose.position.y"];
  const z = series["pos.z"] ?? series["position.z"] ?? series["pose.pose.position.z"];
  if (![x, y, z].every((v) => typeof v === "number" && Number.isFinite(v))) return null;

  let rollDeg = series.roll_deg;
  let pitchDeg = series.pitch_deg;
  let yawDeg = series.yaw_deg;
  if (typeof rollDeg !== "number" && typeof series.roll === "number") {
    rollDeg = Math.abs(series.roll) > Math.PI * 2.5 ? series.roll : series.roll * (180 / Math.PI);
  }
  if (typeof pitchDeg !== "number" && typeof series.pitch === "number") {
    pitchDeg = Math.abs(series.pitch) > Math.PI * 2.5 ? series.pitch : series.pitch * (180 / Math.PI);
  }
  if (typeof yawDeg !== "number" && typeof series.yaw === "number") {
    yawDeg = Math.abs(series.yaw) > Math.PI * 2.5 ? series.yaw : series.yaw * (180 / Math.PI);
  }

  return {
    x: x as number,
    y: y as number,
    z: z as number,
    rollDeg: typeof rollDeg === "number" && Number.isFinite(rollDeg) ? rollDeg : NaN,
    pitchDeg: typeof pitchDeg === "number" && Number.isFinite(pitchDeg) ? pitchDeg : NaN,
    yawDeg: typeof yawDeg === "number" && Number.isFinite(yawDeg) ? yawDeg : NaN,
  };
}

type CellProps = { label: string; sub?: string; value: string; unit: string };

function PoseCell({ label, sub, value, unit }: CellProps) {
  return (
    <Box
      sx={{
        border: "1px solid",
        borderColor: "divider",
        borderRadius: 1,
        px: 1,
        py: 0.75,
        minWidth: 0,
        bgcolor: "rgba(255,255,255,0.03)",
      }}
    >
      <Typography
        variant="caption"
        sx={{
          display: "block",
          fontWeight: 800,
          letterSpacing: 0.4,
          lineHeight: 1.2,
          opacity: 0.9,
        }}
      >
        {label}
        {sub ? (
          <Box component="span" sx={{ ml: 0.5, fontWeight: 600, opacity: 0.65 }}>
            {sub}
          </Box>
        ) : null}
      </Typography>
      <Typography
        sx={{
          fontFamily: "ui-monospace, SFMono-Regular, Menlo, Monaco, Consolas, monospace",
          fontWeight: 700,
          fontSize: 15,
          lineHeight: 1.35,
          mt: 0.25,
        }}
      >
        {value}
        <Box component="span" sx={{ ml: 0.5, fontSize: 11, fontWeight: 600, opacity: 0.55 }}>
          {unit}
        </Box>
      </Typography>
    </Box>
  );
}

/**
 * Live NED pose from /navigation/odometry.
 * Position: x=N, y=E, z=D. Attitude: φ=roll, θ=pitch, ψ=yaw (deg).
 */
export function OdometryPosePanel({ getRos, offlinePreview = false }: Props) {
  const [pose, setPose] = useState<PoseNed | null>(null);
  const [error, setError] = useState<string | null>(null);
  const getRosRef = useRef(getRos);
  getRosRef.current = getRos;

  useEffect(() => {
    if (!offlinePreview) return;
    setError(null);
    let t = 0;
    const id = window.setInterval(() => {
      t += 0.12;
      setPose({
        x: 3 * Math.sin(t * 0.35),
        y: 3 * (1 - Math.cos(t * 0.35)),
        z: 0,
        rollDeg: 2 * Math.sin(t * 0.2),
        pitchDeg: 3 * Math.cos(t * 0.15),
        yawDeg: ((t * 0.35 * 180) / Math.PI) % 360,
      });
    }, 200);
    return () => window.clearInterval(id);
  }, [offlinePreview]);

  useEffect(() => {
    if (offlinePreview) return;
    let cancelled = false;
    let retry: number | undefined;
    let sub: { unsubscribe: () => void } | null = null;
    let raf = 0;
    let pending: PoseNed | null = null;

    async function connect() {
      if (cancelled || sub) return;
      const ros = getRosRef.current();
      if (!ros) {
        retry = window.setTimeout(() => void connect(), 1000);
        return;
      }
      try {
        const messageType = await getTopicTypeViaRosapi(ros, ODOM_TOPIC);
        if (cancelled) return;
        const topic = new ROSLIB.Topic({
          ros,
          name: ODOM_TOPIC,
          messageType: normalizeRoslibMessageType(messageType),
        });
        sub = topic;
        setError(null);
        topic.subscribe((msg: unknown) => {
          const { series } = extractNumericSeries(msg, messageType);
          const next = pickPose(series);
          if (!next) return;
          pending = next;
          if (raf) return;
          raf = requestAnimationFrame(() => {
            raf = 0;
            if (!pending) return;
            setPose(pending);
            pending = null;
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
      if (raf) cancelAnimationFrame(raf);
      try {
        sub?.unsubscribe();
      } catch {
        // ignore
      }
    };
  }, [offlinePreview]);

  return (
    <Box
      sx={{
        flex: "0 0 auto",
        mt: "auto",
        display: "flex",
        flexDirection: "column",
        overflow: "hidden",
        borderTop: "1px solid rgba(255,255,255,0.12)",
        bgcolor: "rgba(0,0,0,0.32)",
      }}
    >
      <Box
        sx={{
          px: 1.25,
          pt: 1,
          pb: 1.1,
          display: "flex",
          flexDirection: "column",
          gap: 0.75,
        }}
      >
        <Box sx={{ display: "grid", gridTemplateColumns: "1fr 1fr 1fr", gap: 0.75 }}>
          <PoseCell label="x" sub="N" value={fmt(pose?.x)} unit="m" />
          <PoseCell label="y" sub="E" value={fmt(pose?.y)} unit="m" />
          <PoseCell label="z" sub="D" value={fmt(pose?.z)} unit="m" />
        </Box>

        <Box sx={{ display: "grid", gridTemplateColumns: "1fr 1fr 1fr", gap: 0.75 }}>
          <PoseCell label="φ" sub="roll" value={fmt(pose?.rollDeg, 1)} unit="°" />
          <PoseCell label="θ" sub="pitch" value={fmt(pose?.pitchDeg, 1)} unit="°" />
          <PoseCell label="ψ" sub="yaw" value={fmt(pose?.yawDeg, 1)} unit="°" />
        </Box>

        {error && (
          <Typography variant="caption" color="error" sx={{ mt: 0.5 }}>
            {error}
          </Typography>
        )}
      </Box>
    </Box>
  );
}
