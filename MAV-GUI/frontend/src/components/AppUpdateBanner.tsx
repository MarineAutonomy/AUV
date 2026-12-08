import { useCallback, useEffect, useRef, useState } from "react";
import { Box, Button, Typography, keyframes } from "@mui/material";
import SystemUpdateAltIcon from "@mui/icons-material/SystemUpdateAlt";

type UpdateInfo = {
  packaged?: boolean;
  currentVersion?: string | null;
  updateAvailable?: boolean;
  availableVersion?: string | null;
  assetName?: string | null;
  releaseUrl?: string | null;
  message?: string;
  error?: string | null;
  relaunching?: boolean;
};

type Props = {
  apiFetch: (path: string, init?: RequestInit) => Promise<Response>;
};

const DISMISS_KEY = "mav-gui-app-update-dismissed";

const stripeSlide = keyframes`
  from { background-position: 0 0; }
  to { background-position: 28px 0; }
`;

function readDismissed(): string | null {
  try {
    return sessionStorage.getItem(DISMISS_KEY);
  } catch {
    return null;
  }
}

function writeDismissed(version: string) {
  try {
    sessionStorage.setItem(DISMISS_KEY, version);
    localStorage.setItem(DISMISS_KEY, version);
  } catch {
    // ignore
  }
}

function readPersistedDismiss(): string | null {
  try {
    return localStorage.getItem(DISMISS_KEY) || sessionStorage.getItem(DISMISS_KEY);
  } catch {
    return null;
  }
}

/**
 * Packaged-app update strip (AUV GitHub Releases). Separate from the GS Docker checklist.
 */
export function AppUpdateBanner({ apiFetch }: Props) {
  const [info, setInfo] = useState<UpdateInfo | null>(null);
  const [busy, setBusy] = useState<"download" | "install" | null>(null);
  const [note, setNote] = useState<string>("");
  const [progress, setProgress] = useState(0);
  const dismissedRef = useRef<string | null>(readPersistedDismiss() || readDismissed());
  const progressTimerRef = useRef<number | null>(null);

  const clearProgressTimer = useCallback(() => {
    if (progressTimerRef.current != null) {
      window.clearInterval(progressTimerRef.current);
      progressTimerRef.current = null;
    }
  }, []);

  /** Soft progress while download/install runs (backend has no byte stream yet). */
  const startProgressRamp = useCallback(
    (phase: "download" | "install") => {
      clearProgressTimer();
      setProgress((p) => (phase === "download" ? Math.max(p, 4) : Math.max(p, 55)));
      const ceiling = phase === "download" ? 52 : 92;
      progressTimerRef.current = window.setInterval(() => {
        setProgress((p) => {
          if (p >= ceiling) return p;
          const step = phase === "download" ? 1.6 + Math.random() * 2.4 : 0.7 + Math.random() * 1.4;
          return Math.min(ceiling, p + step);
        });
      }, 180);
    },
    [clearProgressTimer]
  );

  useEffect(() => () => clearProgressTimer(), [clearProgressTimer]);

  const refresh = useCallback(async () => {
    try {
      const r = await apiFetch("/api/app/update");
      const j = (await r.json().catch(() => null)) as UpdateInfo | null;
      if (!r.ok || !j) return;
      const avail = j.availableVersion ?? null;
      if (avail && dismissedRef.current === avail) {
        setInfo({ ...j, updateAvailable: false });
        return;
      }
      setInfo(j);
    } catch {
      // ignore — never block the GUI
    }
  }, [apiFetch]);

  useEffect(() => {
    void refresh();
    const t = window.setInterval(() => void refresh(), 30 * 60_000);
    return () => window.clearInterval(t);
  }, [refresh]);

  const dismiss = useCallback(async () => {
    const version = info?.availableVersion ?? undefined;
    if (version) {
      dismissedRef.current = version;
      writeDismissed(version);
    }
    setInfo((prev) => (prev ? { ...prev, updateAvailable: false } : prev));
    try {
      await apiFetch("/api/app/update/dismiss", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ version }),
      });
    } catch {
      // ignore
    }
  }, [apiFetch, info?.availableVersion]);

  const install = useCallback(async () => {
    setBusy("download");
    setNote("Downloading update…");
    startProgressRamp("download");
    try {
      const r = await apiFetch("/api/app/update/install", { method: "POST" });
      const j = (await r.json().catch(() => null)) as UpdateInfo | null;
      if (!r.ok) {
        clearProgressTimer();
        setProgress(0);
        setNote(j?.error ?? `Install failed (${r.status})`);
        setBusy(null);
        return;
      }
      setBusy("install");
      setProgress((p) => Math.max(p, 58));
      startProgressRamp("install");
      setNote(j?.message ?? "Installing update and relaunching…");
      if (j?.relaunching) {
        setProgress(96);
        return;
      }
      clearProgressTimer();
      setProgress(100);
      setBusy(null);
    } catch (e) {
      clearProgressTimer();
      setProgress(0);
      setNote(String(e));
      setBusy(null);
    }
  }, [apiFetch, clearProgressTimer, startProgressRamp]);

  const installing = busy !== null;

  if (!info?.updateAvailable || !info.availableVersion) {
    if (!note) return null;
    return (
      <Box
        sx={{
          position: "fixed",
          left: 16,
          right: 16,
          bottom: 16,
          zIndex: 1400,
          px: 1.5,
          py: 1.25,
          display: "flex",
          alignItems: "center",
          gap: 1.5,
          border: 1,
          borderColor: "divider",
          borderRadius: 1.5,
          bgcolor: "background.paper",
          boxShadow: 4,
        }}
      >
        <Typography variant="body2" sx={{ flex: 1 }}>
          {note}
        </Typography>
        <Button size="small" onClick={() => setNote("")}>
          OK
        </Button>
      </Box>
    );
  }

  return (
    <Box
      sx={{
        position: "fixed",
        left: 16,
        right: 16,
        bottom: 16,
        zIndex: 1400,
        overflow: "hidden",
        borderRadius: 999,
        border: "1.5px solid",
        borderColor: installing ? "#3de7ff" : "primary.main",
        bgcolor: installing ? "#050b16" : "background.paper",
        boxShadow: installing ? "0 0 18px rgba(61, 231, 255, 0.35)" : 6,
        minHeight: 56,
      }}
    >
      {/* Striped progress fill (background of the install block) */}
      {installing ? (
        <Box
          aria-hidden
          sx={{
            position: "absolute",
            inset: 0,
            zIndex: 0,
            pointerEvents: "none",
            overflow: "hidden",
          }}
        >
          <Box
            sx={{
              height: "100%",
              width: `${Math.max(8, Math.min(100, progress))}%`,
              transition: "width 220ms linear",
              backgroundImage: `repeating-linear-gradient(
                -45deg,
                #0a2744 0 10px,
                #14c8f0 10px 20px
              )`,
              backgroundSize: "28px 28px",
              animation: `${stripeSlide} 0.7s linear infinite`,
              boxShadow: "inset 0 0 24px rgba(61, 231, 255, 0.25)",
            }}
          />
          <Box
            sx={{
              position: "absolute",
              inset: 0,
              background:
                "linear-gradient(90deg, rgba(5,11,22,0.15) 0%, rgba(5,11,22,0.05) 40%, rgba(5,11,22,0.55) 100%)",
            }}
          />
        </Box>
      ) : null}

      <Box
        sx={{
          position: "relative",
          zIndex: 1,
          px: 1.5,
          py: 1.25,
          display: "flex",
          alignItems: "center",
          gap: 1.5,
        }}
      >
        <SystemUpdateAltIcon
          fontSize="small"
          sx={{ color: installing ? "#3de7ff" : "primary.main" }}
        />
        <Box sx={{ flex: 1, minWidth: 0 }}>
          <Typography
            variant="body2"
            sx={{
              fontWeight: 600,
              color: installing ? "#e8fbff" : "text.primary",
              letterSpacing: installing ? 0.4 : 0,
            }}
          >
            {installing
              ? busy === "download"
                ? "DOWNLOADING…"
                : "INSTALLING…"
              : "Update available"}
          </Typography>
          <Typography
            variant="caption"
            sx={{ color: installing ? "rgba(180, 235, 255, 0.85)" : "text.secondary" }}
          >
            v{info.currentVersion} → v{info.availableVersion}
            {info.assetName ? `  ·  ${info.assetName}` : ""}
            {note && !installing ? `  ·  ${note}` : ""}
            {installing ? `  ·  ${Math.round(progress)}%` : ""}
          </Typography>
        </Box>
        <Button
          size="small"
          color="inherit"
          disabled={busy !== null}
          onClick={() => void dismiss()}
          sx={installing ? { color: "rgba(200,240,255,0.55)" } : undefined}
        >
          Later
        </Button>
        <Button
          size="small"
          variant="contained"
          disabled={busy !== null}
          onClick={() => void install()}
          sx={
            installing
              ? {
                  bgcolor: "rgba(61,231,255,0.2)",
                  color: "#cfffff",
                  boxShadow: "none",
                  "&.Mui-disabled": {
                    bgcolor: "rgba(61,231,255,0.18)",
                    color: "#cfffff",
                  },
                }
              : undefined
          }
        >
          {busy === "download" ? "Downloading…" : busy === "install" ? "Installing…" : "Install"}
        </Button>
      </Box>
    </Box>
  );
}
