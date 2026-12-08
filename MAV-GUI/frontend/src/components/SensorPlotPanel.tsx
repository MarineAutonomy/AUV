import { forwardRef, useEffect, useImperativeHandle, useMemo, useRef, useState } from "react";
import {
  Autocomplete,
  Box,
  Button,
  Chip,
  TextField,
  Typography,
} from "@mui/material";
import ROSLIB from "roslib";
import {
  CartesianGrid,
  Legend,
  Line,
  LineChart,
  ResponsiveContainer,
  Tooltip,
  XAxis,
  YAxis,
} from "recharts";
import { extractNumericSeries } from "../ros/plotExtract";
import { getTopicTypeViaRosapi, normalizeRoslibMessageType } from "../ros/rosbridgeTopic";

const LINE_COLORS = [
  "#82ca9d",
  "#8884d8",
  "#ffc658",
  "#ff7300",
  "#00bcd4",
  "#e91e63",
  "#9c27b0",
  "#4caf50",
];

const MAX_POINTS = 500;

/** One chart when only generic series; taller when split into accel/gyro/other. */
const CHART_HEIGHT_ONE = 400;
const CHART_HEIGHT_EACH = 320;

function computeYDomain(data: Record<string, number>[], keys: string[]): [number, number] | undefined {
  let min = Infinity;
  let max = -Infinity;
  for (const row of data) {
    for (const k of keys) {
      const v = row[k];
      if (typeof v === "number" && Number.isFinite(v)) {
        min = Math.min(min, v);
        max = Math.max(max, v);
      }
    }
  }
  if (!Number.isFinite(min) || !Number.isFinite(max)) return undefined;
  const span = max - min;
  if (span === 0) {
    const c = min;
    const p = Math.max(Math.abs(c) * 0.02, 1e-6);
    return [c - p, c + p];
  }
  const pad = span * 0.08;
  return [min - pad, max + pad];
}

function partitionSeriesKeys(keys: string[]) {
  const orientation = keys.filter(
    (k) => k === "roll_deg" || k === "pitch_deg" || k === "yaw_deg" || k.startsWith("ori_deg.")
  );
  const accel = keys.filter((k) => k.startsWith("accel."));
  const gyro = keys.filter((k) => k.startsWith("gyro."));
  const used = new Set([...orientation, ...accel, ...gyro]);
  const other = keys.filter((k) => !used.has(k));
  return { orientation, accel, gyro, other };
}

export type SensorPlotPanelHandle = { stop: () => void };

export type SensorPlotPanelProps = {
  label: string;
  /** When true, hide the section title (e.g. parent uses tabs for the name). */
  omitTitle?: boolean;
  topics: string[];
  defaultTopic: string;
  /** Prefer these when listing autocomplete options (still allows freeSolo). */
  topicSuggestion?: (t: string) => boolean;
  getRos: () => any | null;
};

export const SensorPlotPanel = forwardRef<SensorPlotPanelHandle, SensorPlotPanelProps>(
  function SensorPlotPanel(
    { label, omitTitle, topics, defaultTopic, topicSuggestion, getRos },
    ref
  ) {
    const [topic, setTopic] = useState(defaultTopic);
    const [chartData, setChartData] = useState<Record<string, number>[]>([]);
    const [seriesKeys, setSeriesKeys] = useState<string[]>([]);
    const [error, setError] = useState<string | null>(null);
    const [live, setLive] = useState(false);
    const [paused, setPaused] = useState(false);
    /** Read inside ros subscription so pause takes effect without resubscribing. */
    const pausedRef = useRef(false);

    const plotFlushRafRef = useRef<number | null>(null);
    const plotSubRef = useRef<any | null>(null);

    useEffect(() => {
      if (!topic && defaultTopic) setTopic(defaultTopic);
    }, [defaultTopic, topic]);

    function stopInternal() {
      if (plotFlushRafRef.current != null) {
        cancelAnimationFrame(plotFlushRafRef.current);
        plotFlushRafRef.current = null;
      }
      try {
        plotSubRef.current?.unsubscribe();
      } catch {
        /* ignore */
      }
      plotSubRef.current = null;
      setChartData([]);
      setSeriesKeys([]);
      setError(null);
      setLive(false);
      pausedRef.current = false;
      setPaused(false);
    }

    function togglePause() {
      const next = !pausedRef.current;
      pausedRef.current = next;
      setPaused(next);
    }

    useImperativeHandle(ref, () => ({ stop: stopInternal }), []);

    useEffect(() => () => stopInternal(), []);

    const options = topicSuggestion ? topics.filter(topicSuggestion) : topics;

    async function startPlot() {
      const t = topic.trim();
      if (!t) {
        setError("Enter or select a topic.");
        return;
      }
      stopInternal();
      setError(null);

      const ros = getRos();
      if (!ros) {
        setError("Rosbridge not connected (port 9090).");
        return;
      }

      const t0 = Date.now();
      const buffer: Array<Record<string, number>> = [];
      const lastVals: Record<string, number> = {};
      const keysOrder: string[] = [];
      const keysSeen = new Set<string>();

      const scheduleFlush = () => {
        if (plotFlushRafRef.current != null) return;
        plotFlushRafRef.current = requestAnimationFrame(() => {
          plotFlushRafRef.current = null;
          setChartData([...buffer]);
          setSeriesKeys([...keysOrder]);
        });
      };

      try {
        const messageType = await getTopicTypeViaRosapi(ros, t);
        const roslibType = normalizeRoslibMessageType(messageType);

        const sub = new ROSLIB.Topic({ ros, name: t, messageType: roslibType });
        plotSubRef.current = sub;
        setLive(true);

        sub.subscribe((msg: unknown) => {
          if (pausedRef.current) return;

          const { series, keys } = extractNumericSeries(msg, messageType);
          if (keys.length === 0) return;

          for (const k of keys) {
            const v = series[k];
            if (typeof v === "number" && Number.isFinite(v)) {
              lastVals[k] = v;
              if (!keysSeen.has(k)) {
                keysSeen.add(k);
                keysOrder.push(k);
              }
            }
          }

          const tRel = (Date.now() - t0) / 1000;
          const row: Record<string, number> = { tRel };
          for (const k of keysSeen) {
            if (k in lastVals) row[k] = lastVals[k];
          }
          buffer.push(row);
          if (buffer.length > MAX_POINTS) buffer.shift();
          scheduleFlush();
        });
      } catch (e) {
        setLive(false);
        setError(String(e));
      }
    }

    const valueKeys = seriesKeys.filter((k) => k !== "tRel");

    const { orientation: oriKeys, accel: accelKeys, gyro: gyroKeys, other: otherKeys } = useMemo(
      () => partitionSeriesKeys(valueKeys),
      [valueKeys]
    );

    const chartGroups = useMemo(() => {
      const g: { title: string; keys: string[] }[] = [];
      if (oriKeys.length) g.push({ title: "Orientation (°)", keys: oriKeys });
      if (gyroKeys.length) g.push({ title: "Gyro (rad/s)", keys: gyroKeys });
      if (accelKeys.length) g.push({ title: "Acceleration (m/s²)", keys: accelKeys });
      if (otherKeys.length) g.push({ title: "Other", keys: otherKeys });
      return g;
    }, [oriKeys, accelKeys, gyroKeys, otherKeys]);

    const chartHeight =
      chartGroups.length <= 1 ? CHART_HEIGHT_ONE : CHART_HEIGHT_EACH;

    return (
      <Box
        aria-label={omitTitle ? label : undefined}
        sx={{
          border: 1,
          borderColor: "divider",
          borderRadius: 1,
          py: 2,
          px: { xs: 0.5, sm: 1 },
          display: "flex",
          flexDirection: "column",
          gap: 1,
          bgcolor: "rgba(255,255,255,0.02)",
        }}
      >
        <Box sx={{ display: "flex", gap: 1, alignItems: "center", flexWrap: "wrap" }}>
          <Autocomplete
            size="small"
            sx={{ width: 220, flex: "0 1 220px", minWidth: 140 }}
            options={options}
            value={topic || null}
            onChange={(_e, v) => setTopic(v ?? "")}
            freeSolo
            renderInput={(params) => (
              <TextField {...params} size="small" label="Topic" placeholder="/topic/name" />
            )}
          />
          <Button variant="contained" size="small" onClick={startPlot}>
            Plot
          </Button>
          <Button variant="outlined" size="small" disabled={!live} onClick={togglePause}>
            {paused ? "Resume" : "Pause"}
          </Button>
          <Button variant="outlined" size="small" onClick={stopInternal}>
            Stop
          </Button>
          <Box sx={{ flex: 1, minWidth: 8 }} />
          <Chip
            size="small"
            label={!live ? "Idle" : paused ? "Paused" : "Live"}
            color={!live ? "default" : paused ? "warning" : "success"}
            variant="outlined"
          />
        </Box>

        {error && (
          <Typography variant="body2" color="error">
            {error}
          </Typography>
        )}

        <Box sx={{ width: "100%", minWidth: 0, display: "flex", flexDirection: "column", gap: 1.5 }}>
          {chartData.length > 0 && valueKeys.length > 0 ? (
            chartGroups.map((group, gi) => {
              const domain = computeYDomain(chartData, group.keys);
              const colorOffset = chartGroups.slice(0, gi).reduce((s, g) => s + g.keys.length, 0);
              return (
                <Box key={group.title} sx={{ width: "100%", minWidth: 0 }}>
                  {chartGroups.length > 1 && (
                    <Typography variant="caption" sx={{ opacity: 0.8, display: "block", mb: 0.5 }}>
                      {group.title}
                    </Typography>
                  )}
                  <Box sx={{ width: "100%", height: chartHeight, minHeight: chartHeight }}>
                    <ResponsiveContainer width="100%" height="100%">
                      <LineChart
                        data={chartData}
                        margin={{ top: 4, right: 4, left: 0, bottom: 2 }}
                      >
                        <CartesianGrid strokeDasharray="3 3" stroke="rgba(255,255,255,0.08)" />
                        <XAxis
                          dataKey="tRel"
                          tick={{ fontSize: 11 }}
                          label={
                            gi === chartGroups.length - 1
                              ? { value: "t (s)", position: "insideBottomRight", offset: -2, fontSize: 11 }
                              : undefined
                          }
                        />
                        <YAxis
                          tick={{ fontSize: 11 }}
                          width={44}
                          domain={domain ?? ["auto", "auto"]}
                          tickFormatter={(v) =>
                            typeof v === "number"
                              ? Math.abs(v) >= 100 || (Math.abs(v) < 0.01 && v !== 0)
                                ? v.toExponential(1)
                                : String(Number(v.toFixed(4)))
                              : String(v)
                          }
                        />
                        <Tooltip
                          contentStyle={{ fontSize: 12 }}
                          formatter={(v) =>
                            typeof v === "number" ? Number(v.toPrecision(6)).toString() : String(v ?? "")
                          }
                        />
                        <Legend wrapperStyle={{ fontSize: 11 }} />
                        {group.keys.map((k, i) => (
                          <Line
                            key={k}
                            type="monotone"
                            dataKey={k}
                            stroke={LINE_COLORS[(colorOffset + i) % LINE_COLORS.length]}
                            dot={false}
                            strokeWidth={2}
                            isAnimationActive={false}
                          />
                        ))}
                      </LineChart>
                    </ResponsiveContainer>
                  </Box>
                </Box>
              );
            })
          ) : (
            <Box
              sx={{
                height: CHART_HEIGHT_ONE,
                minHeight: 200,
                borderRadius: 1,
                bgcolor: "rgba(0,0,0,0.2)",
              }}
            />
          )}
        </Box>
      </Box>
    );
  }
);
