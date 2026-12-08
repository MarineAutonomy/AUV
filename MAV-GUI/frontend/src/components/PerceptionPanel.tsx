import { useCallback, useEffect, useMemo, useRef, useState } from "react";
import {
  Alert,
  Box,
  Button,
  Chip,
  FormControl,
  InputLabel,
  MenuItem,
  Select,
  Table,
  TableBody,
  TableCell,
  TableHead,
  TableRow,
  TextField,
  Typography,
} from "@mui/material";
import { topicSet } from "./NavigatePanel";

type Props = {
  apiFetch: (path: string, init?: RequestInit) => Promise<Response>;
  appendLog: (s: string) => void;
  /** Live ROS topic names (with or without leading /). */
  topics: string[];
  onRefreshTopics?: () => Promise<unknown> | void;
};

/** Perception inputs: green when the topic is live (same convention as the Navigation tab). All four are required to start. */
const INPUT_CHIPS: Array<{ id: string; label: string; topic: string }> = [
  { id: "nav", label: "NAV", topic: "/navigation/odometry" },
  { id: "ping360", label: "PING360", topic: "/scan_echo" },
  { id: "frontscan", label: "FS450", topic: "/frontscan450/range" },
  { id: "frontcam", label: "FRONTCAM", topic: "/front/image_raw" },
];

type PerceptionStatus = {
  perceptionRunning: boolean;
  nodes: Record<string, boolean>;
};

type ModelInfo = {
  name: string;
  file: string;
  fileExists: boolean;
  classes: Record<string, number>;
  imgsz: number;
  confThreshold: number;
  notes: string;
};

type ModelsResponse = {
  registryPath: string;
  registryError: string;
  models: ModelInfo[];
  detectorRunning: boolean;
  loaded: string[];
  active: string;
  detectorError?: string;
};

const DETECTORS: Array<{ id: string; label: string; hint: string }> = [
  { id: "hsv", label: "HSV (colour)", hint: "Colour blobs; no model needed." },
  { id: "yolo", label: "YOLO", hint: "Trained models from the registry, on the GPU." },
  { id: "both", label: "HSV + YOLO", hint: "Both publish to /perception/camera_detections_2d." },
  { id: "none", label: "None (sonar only)", hint: "No camera detections." },
];

/** Defaults mirror config/perception_default.yaml until Reload reads the vehicle's file. */
const GEOMETRY_DEFAULTS: Record<string, string> = {
  ping360_dx: "0.25",
  ping360_dy: "0.0",
  ping360_dz: "-0.15",
  ping360_yaw_deg: "180.0",
  frontscan_dx: "0.35",
  frontscan_dy: "0.0",
  frontscan_dz: "0.0",
  frontscan_yaw_deg: "0.0",
  camera_dx: "0.35",
  camera_dy: "0.0",
  camera_dz: "0.05",
  camera_pitch_deg: "0.0",
  camera_yaw_deg: "0.0",
};

/** x y z pitch yaw per sensor; null = not a parameter of that sensor. */
const GEOMETRY_ROWS: Array<{ name: string; keys: Array<string | null> }> = [
  { name: "Ping360", keys: ["ping360_dx", "ping360_dy", "ping360_dz", null, "ping360_yaw_deg"] },
  { name: "FS450", keys: ["frontscan_dx", "frontscan_dy", "frontscan_dz", null, "frontscan_yaw_deg"] },
  { name: "Front cam", keys: ["camera_dx", "camera_dy", "camera_dz", "camera_pitch_deg", "camera_yaw_deg"] },
];

const POLL_STATUS_MS = 3000;
const POLL_MODELS_MS = 6000;

export function PerceptionPanel({ apiFetch, appendLog, topics, onRefreshTopics }: Props) {
  const [status, setStatus] = useState<PerceptionStatus | null>(null);
  const [statusError, setStatusError] = useState<string>("");
  const [models, setModels] = useState<ModelsResponse | null>(null);
  const [modelsError, setModelsError] = useState<string>("");
  const [busy, setBusy] = useState<string | null>(null);
  const [detector, setDetector] = useState("hsv");
  const [startModel, setStartModel] = useState("");
  const [topicsRefreshing, setTopicsRefreshing] = useState(false);
  const [geom, setGeom] = useState<Record<string, string>>(GEOMETRY_DEFAULTS);
  const [geomBusy, setGeomBusy] = useState<"load" | "save" | null>(null);
  const modelsInFlight = useRef(false);

  const usesYolo = detector === "yolo" || detector === "both";

  const availableTopics = useMemo(() => topicSet(topics), [topics]);
  const inputOk = useMemo(() => {
    const ok: Record<string, boolean> = {};
    for (const c of INPUT_CHIPS) ok[c.id] = availableTopics.has(c.topic);
    return ok;
  }, [availableTopics]);
  // Start unlocks only when every input is live.
  const missingInputs = INPUT_CHIPS.filter((c) => !inputOk[c.id]).map((c) => c.label);
  const startBlocker = missingInputs.length > 0 ? `Waiting for: ${missingInputs.join(", ")}.` : "";

  // App passes a new callback every render; keep it in a ref so polling is set up once.
  const refreshTopicsRef = useRef(onRefreshTopics);
  refreshTopicsRef.current = onRefreshTopics;
  useEffect(() => {
    void refreshTopicsRef.current?.();
    const id = window.setInterval(() => void refreshTopicsRef.current?.(), 4000);
    return () => window.clearInterval(id);
  }, []);

  async function refreshTopicList() {
    if (!onRefreshTopics) return;
    setTopicsRefreshing(true);
    try {
      await onRefreshTopics();
    } finally {
      setTopicsRefreshing(false);
    }
  }

  const refreshStatus = useCallback(async () => {
    try {
      const r = await apiFetch("/api/perception/status");
      const j = (await r.json().catch(() => null)) as (PerceptionStatus & { stderr?: string }) | null;
      if (!r.ok || !j) {
        setStatus(null);
        setStatusError(j?.stderr ?? `status ${r.status}`);
        return;
      }
      setStatus(j);
      setStatusError("");
    } catch (e) {
      setStatus(null);
      setStatusError(String(e));
    }
  }, [apiFetch]);

  const refreshModels = useCallback(async () => {
    if (modelsInFlight.current) return;
    modelsInFlight.current = true;
    try {
      const r = await apiFetch("/api/perception/models");
      const j = (await r.json().catch(() => null)) as (ModelsResponse & { stderr?: string }) | null;
      if (!r.ok || !j) {
        setModelsError(j?.stderr ?? `status ${r.status}`);
        return;
      }
      setModels(j);
      setModelsError("");
    } catch (e) {
      setModelsError(String(e));
    } finally {
      modelsInFlight.current = false;
    }
  }, [apiFetch]);

  useEffect(() => {
    void loadGeometry(true);
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, []);

  useEffect(() => {
    void refreshStatus();
    void refreshModels();
    const a = window.setInterval(() => void refreshStatus(), POLL_STATUS_MS);
    const b = window.setInterval(() => void refreshModels(), POLL_MODELS_MS);
    return () => {
      window.clearInterval(a);
      window.clearInterval(b);
    };
  }, [refreshStatus, refreshModels]);

  async function post(path: string, body?: unknown): Promise<{ ok: boolean; detail: string; skipped: boolean }> {
    const r = await apiFetch(path, {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(body ?? {}),
    });
    const raw = await r.text();
    let j: { code?: number; stderr?: string; stdout?: string; skipped?: boolean; error?: string } | null = null;
    try {
      j = JSON.parse(raw);
    } catch {
      j = null;
    }
    const ok = r.ok && (j?.code ?? 0) === 0;
    return { ok, detail: j?.stderr ?? j?.error ?? j?.stdout ?? (raw || String(r.status)), skipped: !!j?.skipped };
  }

  async function loadGeometry(silent: boolean) {
    setGeomBusy("load");
    try {
      const r = await apiFetch("/api/perception/geometry");
      const j = (await r.json().catch(() => null)) as (Record<string, unknown> & { stderr?: string }) | null;
      if (!r.ok || !j) {
        if (!silent) appendLog(`[perception] geometry load failed: ${j?.stderr ?? r.status}\n\n`);
        return;
      }
      setGeom((prev) => {
        const next = { ...prev };
        for (const k of Object.keys(GEOMETRY_DEFAULTS)) {
          const v = j[k];
          if (typeof v === "number" && Number.isFinite(v)) next[k] = String(v);
        }
        return next;
      });
      if (!silent) appendLog("[perception] sensor geometry reloaded from perception_default.yaml\n\n");
    } catch (e) {
      if (!silent) appendLog(`[perception] geometry load error: ${String(e)}\n\n`);
    } finally {
      setGeomBusy(null);
    }
  }

  async function saveGeometry() {
    const body: Record<string, number> = {};
    for (const k of Object.keys(GEOMETRY_DEFAULTS)) body[k] = Number(geom[k]);
    const bad = Object.entries(body).filter(([, v]) => !Number.isFinite(v));
    if (bad.length > 0) {
      appendLog(`[perception] geometry not saved, not a number: ${bad.map(([k]) => k).join(", ")}\n\n`);
      return;
    }
    setGeomBusy("save");
    try {
      const r = await apiFetch("/api/perception/geometry", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(body),
      });
      const j = (await r.json().catch(() => null)) as
        | { code?: number; stderr?: string; error?: string; restartRequired?: boolean }
        | null;
      if (!r.ok || j?.code !== 0) {
        appendLog(`[perception] geometry save failed: ${j?.stderr ?? j?.error ?? r.status}\n\n`);
        return;
      }
      appendLog(
        j.restartRequired
          ? "[perception] geometry saved. Stop and Start perception to apply it.\n\n"
          : "[perception] geometry saved. It applies the next time perception starts.\n\n"
      );
    } catch (e) {
      appendLog(`[perception] geometry save error: ${String(e)}\n\n`);
    } finally {
      setGeomBusy(null);
    }
  }

  async function startPerception() {
    setBusy("start");
    try {
      const res = await post("/api/perception/start", {
        cameraDetector: detector,
        ...(usesYolo && startModel ? { cameraModel: startModel } : {}),
      });
      if (!res.ok) appendLog(`[perception] start failed: ${res.detail}\n\n`);
      else if (res.skipped) appendLog(`[perception] ${res.detail.trim()}\n\n`);
      else appendLog(`[perception] started (detector: ${detector}${usesYolo && startModel ? `, model: ${startModel}` : ""})\n\n`);
    } catch (e) {
      appendLog(`[perception] error: ${String(e)}\n\n`);
    } finally {
      setBusy(null);
      void refreshStatus();
      void refreshModels();
    }
  }

  async function stopPerception() {
    setBusy("stop");
    try {
      const res = await post("/api/perception/stop");
      appendLog(res.ok ? "[perception] stopped\n\n" : `[perception] stop failed: ${res.detail}\n\n`);
    } catch (e) {
      appendLog(`[perception] stop error: ${String(e)}\n\n`);
    } finally {
      setBusy(null);
      void refreshStatus();
      void refreshModels();
    }
  }

  async function setActiveModel(name: string) {
    setBusy(`model:${name}`);
    try {
      const res = await post("/api/perception/model", { name });
      appendLog(
        res.ok
          ? `[perception] active model: ${name || "none"}\n\n`
          : `[perception] could not set model '${name}': ${res.detail}\n\n`
      );
    } catch (e) {
      appendLog(`[perception] model error: ${String(e)}\n\n`);
    } finally {
      setBusy(null);
      void refreshModels();
    }
  }

  const running = !!status?.perceptionRunning;
  const detectorRunning = !!models?.detectorRunning;
  const loaded = new Set(models?.loaded ?? []);
  const registryModels = models?.models ?? [];

  return (
    <Box sx={{ display: "flex", flexDirection: "column", flex: 1, minHeight: 0, overflow: "auto", p: 2, gap: 2 }}>
      <Box sx={{ display: "flex", alignItems: "flex-start", gap: 1 }}>
        <Alert severity="info" sx={{ flex: 1 }}>
          Runs sonar and camera perception and publishes <code>/perception/tracked_objects</code>. Start it once, like
          Navigation; each mission then selects its own camera model when it starts.
        </Alert>
        <Chip
          label={status == null ? "Perception: unknown" : running ? "Perception: running" : "Perception: stopped"}
          color={status == null ? "warning" : running ? "success" : "default"}
          size="small"
          variant="outlined"
          sx={{ mt: 0.5, flexShrink: 0 }}
        />
      </Box>

      {statusError && <Alert severity="warning">{statusError}</Alert>}

      <Box sx={{ display: "flex", gap: 1, alignItems: "center", flexWrap: "wrap" }}>
        {INPUT_CHIPS.map((c) => (
          <Box
            key={c.id}
            title={c.topic}
            sx={{
              px: 1.25,
              py: 0.5,
              borderRadius: 0.75,
              fontSize: 12,
              fontWeight: 700,
              letterSpacing: 0.4,
              color: "#fff",
              bgcolor: inputOk[c.id] ? "success.main" : "error.main",
              minWidth: 56,
              textAlign: "center",
            }}
          >
            {c.label}
          </Box>
        ))}
        <Box sx={{ flex: 1 }} />
        <Button size="small" variant="outlined" disabled={topicsRefreshing} onClick={() => void refreshTopicList()}>
          {topicsRefreshing ? "Refreshing…" : "Refresh topics"}
        </Button>
      </Box>

      <Box
        sx={{
          border: "1px solid",
          borderColor: "divider",
          borderRadius: 1,
          p: 1.5,
          display: "flex",
          flexDirection: "column",
          gap: 1.5,
        }}
      >
        <Box sx={{ display: "flex", gap: 1.5, flexWrap: "wrap", alignItems: "center" }}>
          <FormControl size="small" sx={{ minWidth: 200 }} disabled={running}>
            <InputLabel id="perc-detector-label">Camera detector</InputLabel>
            <Select
              labelId="perc-detector-label"
              label="Camera detector"
              value={detector}
              onChange={(e) => setDetector(String(e.target.value))}
            >
              {DETECTORS.map((d) => (
                <MenuItem key={d.id} value={d.id}>
                  {d.label}
                </MenuItem>
              ))}
            </Select>
          </FormControl>
          <FormControl size="small" sx={{ minWidth: 200 }} disabled={running || !usesYolo}>
            <InputLabel id="perc-model-label">Start-up model (optional)</InputLabel>
            <Select
              labelId="perc-model-label"
              label="Start-up model (optional)"
              value={usesYolo ? startModel : ""}
              onChange={(e) => setStartModel(String(e.target.value))}
            >
              <MenuItem value="">
                <em>None (mission sets it)</em>
              </MenuItem>
              {registryModels.map((m) => (
                <MenuItem key={m.name} value={m.name}>
                  {m.name}
                </MenuItem>
              ))}
            </Select>
          </FormControl>
          <Button
            variant="contained"
            color="success"
            disabled={busy !== null || running || !!startBlocker}
            onClick={() => void startPerception()}
          >
            {busy === "start" ? "Starting…" : "Start"}
          </Button>
          <Button
            variant="outlined"
            color="error"
            disabled={busy !== null || !running}
            onClick={() => void stopPerception()}
          >
            {busy === "stop" ? "Stopping…" : "Stop"}
          </Button>
        </Box>
      </Box>

      <Box
        sx={{
          border: "1px solid",
          borderColor: "divider",
          borderRadius: 1,
          p: 1.5,
          display: "flex",
          flexDirection: "column",
          gap: 1,
        }}
      >
        <Box sx={{ display: "flex", alignItems: "center", gap: 1 }}>
          <Typography variant="subtitle2" sx={{ fontWeight: 700, flex: 1 }}>
            YOLO MODELS
          </Typography>
          {detectorRunning && (
            <Chip
              size="small"
              variant="outlined"
              color={models?.active ? "success" : "default"}
              label={`Active: ${models?.active || "none"}`}
            />
          )}
          <Button size="small" onClick={() => void refreshModels()}>
            Refresh
          </Button>
        </Box>

        {modelsError && <Alert severity="warning">{modelsError}</Alert>}
        {models?.registryError && (
          <Alert severity="error" sx={{ whiteSpace: "pre-wrap" }}>
            {models.registryError}
          </Alert>
        )}
        {models?.detectorError && <Alert severity="warning">{models.detectorError}</Alert>}
        {models && !models.registryError && (
          <Typography variant="caption" color="text.secondary">
            Registry: <code>{models.registryPath}</code>
            {!detectorRunning && " — YOLO node not running; start with YOLO or HSV + YOLO to load the models."}
          </Typography>
        )}

        {registryModels.length > 0 && (
          <Table size="small">
            <TableHead>
              <TableRow>
                <TableCell>Model</TableCell>
                <TableCell>Classes (label → id)</TableCell>
                <TableCell>File</TableCell>
                <TableCell>State</TableCell>
                <TableCell align="right">Test</TableCell>
              </TableRow>
            </TableHead>
            <TableBody>
              {registryModels.map((m) => {
                const isLoaded = loaded.has(m.name);
                const isActive = detectorRunning && models?.active === m.name;
                return (
                  <TableRow key={m.name} selected={isActive}>
                    <TableCell sx={{ fontWeight: 600 }}>{m.name}</TableCell>
                    <TableCell>
                      {Object.entries(m.classes)
                        .map(([label, id]) => `${label} → ${id}`)
                        .join(", ")}
                    </TableCell>
                    <TableCell>
                      <code>{m.file}</code>
                    </TableCell>
                    <TableCell>
                      {!m.fileExists ? (
                        <Chip size="small" color="error" variant="outlined" label="file missing" />
                      ) : !detectorRunning ? (
                        <Chip size="small" variant="outlined" label="not loaded" />
                      ) : isLoaded ? (
                        <Chip size="small" color={isActive ? "success" : "primary"} variant="outlined" label={isActive ? "active" : "loaded"} />
                      ) : (
                        <Chip size="small" color="error" variant="outlined" label="failed to load" />
                      )}
                    </TableCell>
                    <TableCell align="right">
                      <Button
                        size="small"
                        disabled={busy !== null || !isLoaded || isActive}
                        onClick={() => void setActiveModel(m.name)}
                      >
                        Use
                      </Button>
                    </TableCell>
                  </TableRow>
                );
              })}
            </TableBody>
          </Table>
        )}
        <Box sx={{ display: "flex", justifyContent: "space-between", alignItems: "center" }}>
          <Typography variant="caption" color="text.secondary">
            “Use” is for bench testing. A mission sets its own model when it starts and overrides this.
          </Typography>
          <Button
            size="small"
            disabled={busy !== null || !detectorRunning || !models?.active}
            onClick={() => void setActiveModel("")}
          >
            Clear active model
          </Button>
        </Box>
      </Box>

      <Box
        sx={{
          border: "1px solid",
          borderColor: "divider",
          bgcolor: "rgba(255, 235, 59, 0.09)",
          borderRadius: 1,
          p: 1.5,
          display: "flex",
          flexDirection: "column",
          gap: 1.25,
        }}
      >
        <Box
          sx={{
            mx: -1.5,
            mt: -1.5,
            px: 1.5,
            py: 1,
            bgcolor: "rgba(191, 153, 0, 0.85)",
            borderTopLeftRadius: 4,
            borderTopRightRadius: 4,
          }}
        >
          <Typography variant="subtitle2" sx={{ color: "rgba(0,0,0,0.87)", fontWeight: 700 }}>
            SENSOR POSITION AND GEOMETRY
          </Typography>
        </Box>
        <Typography variant="caption" color="text.secondary">
          Mounting relative to the vehicle origin: x forward, y starboard, z down (m); angles in degrees. Applied the next
          time perception starts.
        </Typography>
        <Box sx={{ width: "100%", overflowX: "auto" }}>
          <Table
            size="small"
            sx={{
              minWidth: 560,
              tableLayout: "fixed",
              "& th, & td": { borderColor: "divider", px: 0.75, py: 0.75 },
              "& th": {
                fontWeight: 700,
                fontSize: 12,
                letterSpacing: 0.4,
                color: "text.secondary",
                bgcolor: "rgba(0,0,0,0.18)",
              },
              "& td:first-of-type, & th:first-of-type": {
                width: 100,
                fontWeight: 700,
                fontSize: 13,
                whiteSpace: "nowrap",
              },
            }}
          >
            <TableHead>
              <TableRow>
                <TableCell>Sensor</TableCell>
                {["x", "y", "z", "pitch", "yaw"].map((h) => (
                  <TableCell key={h} align="center">
                    {h}
                  </TableCell>
                ))}
              </TableRow>
            </TableHead>
            <TableBody>
              {GEOMETRY_ROWS.map((row) => (
                <TableRow key={row.name} hover>
                  <TableCell>{row.name}</TableCell>
                  {row.keys.map((k, i) => (
                    <TableCell key={`${row.name}-${i}`} align="center">
                      <TextField
                        size="small"
                        fullWidth
                        disabled={k === null}
                        value={k === null ? "—" : geom[k]}
                        onChange={(e) => {
                          if (k !== null) setGeom((p) => ({ ...p, [k]: e.target.value }));
                        }}
                        inputProps={{
                          style: { textAlign: "center", fontSize: 13, paddingTop: 6, paddingBottom: 6 },
                        }}
                      />
                    </TableCell>
                  ))}
                </TableRow>
              ))}
            </TableBody>
          </Table>
        </Box>
        <Box sx={{ display: "flex", gap: 1 }}>
          <Button variant="contained" disabled={geomBusy !== null} onClick={() => void saveGeometry()}>
            SAVE PARAMS
          </Button>
          <Button variant="outlined" disabled={geomBusy !== null} onClick={() => void loadGeometry(false)}>
            Reload
          </Button>
        </Box>
      </Box>
    </Box>
  );
}
