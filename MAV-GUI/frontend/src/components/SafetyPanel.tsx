import { useCallback, useEffect, useMemo, useState } from "react";
import { Alert, Box, Button, Chip, Typography } from "@mui/material";
import { topicSet } from "./NavigatePanel";

type Props = {
  apiFetch: (path: string, init?: RequestInit) => Promise<Response>;
  appendLog: (s: string) => void;
  topics: string[];
  onRefreshTopics?: () => Promise<unknown> | void;
};

export const SAFETY_INPUT_CHIPS: Array<{ id: string; label: string; topic: string }> = [
  { id: "nav", label: "NAV", topic: "/navigation/odometry" },
  { id: "frontscan", label: "FS450", topic: "/frontscan450/range" },
];

const POLL_MS = 3000;

type SafetyPanelProps = Props & {
  /** When true, parent renders the NAV/FS450 chips above this panel. */
  hideInputChips?: boolean;
};

export function SafetyPanel({ apiFetch, appendLog, topics, onRefreshTopics, hideInputChips }: SafetyPanelProps) {
  const [running, setRunning] = useState<boolean | null>(null);
  const [statusError, setStatusError] = useState("");
  const [busy, setBusy] = useState<string | null>(null);

  const availableTopics = useMemo(() => topicSet(topics), [topics]);
  const inputOk = useMemo(() => {
    const ok: Record<string, boolean> = {};
    for (const c of SAFETY_INPUT_CHIPS) ok[c.id] = availableTopics.has(c.topic);
    return ok;
  }, [availableTopics]);
  const startBlocked = SAFETY_INPUT_CHIPS.some((c) => !inputOk[c.id]);

  const refreshStatus = useCallback(async () => {
    try {
      const r = await apiFetch("/api/safety/status");
      const j = (await r.json().catch(() => null)) as
        | { safetyRunning?: boolean; stderr?: string }
        | null;
      if (!r.ok || !j) {
        setRunning(null);
        setStatusError(j?.stderr ?? `status ${r.status}`);
        return;
      }
      setRunning(!!j.safetyRunning);
      setStatusError("");
    } catch (e) {
      setRunning(null);
      setStatusError(String(e));
    }
  }, [apiFetch]);

  useEffect(() => {
    void refreshStatus();
    const id = window.setInterval(() => void refreshStatus(), POLL_MS);
    return () => window.clearInterval(id);
  }, [refreshStatus]);

  useEffect(() => {
    void onRefreshTopics?.();
  }, [onRefreshTopics]);

  async function post(path: string) {
    const r = await apiFetch(path, { method: "POST", headers: { "Content-Type": "application/json" }, body: "{}" });
    const j = (await r.json().catch(() => null)) as
      | { code?: number; stderr?: string; skipped?: boolean; stdout?: string; detail?: string }
      | null;
    const detail = j?.stderr ?? j?.stdout ?? j?.detail ?? `HTTP ${r.status}`;
    return { ok: r.ok && (j?.code === 0 || j?.code == null), skipped: !!j?.skipped, detail: String(detail) };
  }

  async function startSafety() {
    setBusy("start");
    try {
      const res = await post("/api/safety/start");
      if (!res.ok) appendLog(`[safety] start failed: ${res.detail}\n\n`);
      else if (res.skipped) appendLog(`[safety] ${res.detail.trim()}\n\n`);
      else appendLog("[safety] started (FrontScan keep-out → /guidance/safety_ok)\n\n");
    } catch (e) {
      appendLog(`[safety] error: ${String(e)}\n\n`);
    } finally {
      setBusy(null);
      void refreshStatus();
    }
  }

  async function stopSafety() {
    setBusy("stop");
    try {
      const res = await post("/api/safety/stop");
      appendLog(res.ok ? "[safety] stopped\n\n" : `[safety] stop failed: ${res.detail}\n\n`);
    } catch (e) {
      appendLog(`[safety] stop error: ${String(e)}\n\n`);
    } finally {
      setBusy(null);
      void refreshStatus();
    }
  }

  return (
    <Box
      sx={{
        border: "1px solid",
        borderColor: "divider",
        borderRadius: 1,
        p: 1.5,
        display: "flex",
        flexDirection: "column",
        gap: 1.25,
      }}
    >
      <Box sx={{ display: "flex", alignItems: "center", gap: 1, flexWrap: "wrap" }}>
        <Typography variant="subtitle2" sx={{ fontWeight: 700, flex: 1 }}>
          SAFETY (keep-out)
        </Typography>
        <Chip
          label={running == null ? "Safety: unknown" : running ? "Safety: running" : "Safety: stopped"}
          color={running == null ? "warning" : running ? "success" : "default"}
          size="small"
          variant="outlined"
        />
      </Box>
      {statusError && <Alert severity="warning">{statusError}</Alert>}
      {!hideInputChips && (
        <Box sx={{ display: "flex", gap: 1, alignItems: "center", flexWrap: "wrap" }}>
          {SAFETY_INPUT_CHIPS.map((c) => (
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
        </Box>
      )}
      <Box sx={{ display: "flex", gap: 1, alignItems: "center", flexWrap: "wrap" }}>
        <Button
          variant="contained"
          color="success"
          size="small"
          disabled={busy !== null || !!running || startBlocked}
          onClick={() => void startSafety()}
        >
          {busy === "start" ? "Starting…" : "Start"}
        </Button>
        <Button
          variant="outlined"
          color="error"
          size="small"
          disabled={busy !== null || !running}
          onClick={() => void stopSafety()}
        >
          {busy === "stop" ? "Stopping…" : "Stop"}
        </Button>
      </Box>
    </Box>
  );
}
