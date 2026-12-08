import { useCallback, useEffect, useRef, useState } from "react";
import { Box, Button, Typography } from "@mui/material";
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
  const dismissedRef = useRef<string | null>(readPersistedDismiss() || readDismissed());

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
    try {
      const r = await apiFetch("/api/app/update/install", { method: "POST" });
      const j = (await r.json().catch(() => null)) as UpdateInfo | null;
      if (!r.ok) {
        setNote(j?.error ?? `Install failed (${r.status})`);
        setBusy(null);
        return;
      }
      setBusy("install");
      setNote(j?.message ?? "Installing update and relaunching…");
      // Backend schedules quit + relaunch; keep busy until the window closes.
      if (j?.relaunching) return;
      setBusy(null);
    } catch (e) {
      setNote(String(e));
      setBusy(null);
    }
  }, [apiFetch]);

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
        px: 1.5,
        py: 1.25,
        display: "flex",
        alignItems: "center",
        gap: 1.5,
        border: 1,
        borderColor: "primary.main",
        borderRadius: 1.5,
        bgcolor: "background.paper",
        boxShadow: 6,
      }}
    >
      <SystemUpdateAltIcon color="primary" fontSize="small" />
      <Box sx={{ flex: 1, minWidth: 0 }}>
        <Typography variant="body2" sx={{ fontWeight: 600 }}>
          Update available
        </Typography>
        <Typography variant="caption" color="text.secondary">
          v{info.currentVersion} → v{info.availableVersion}
          {info.assetName ? `  ·  ${info.assetName}` : ""}
          {note ? `  ·  ${note}` : ""}
        </Typography>
      </Box>
      <Button size="small" color="inherit" disabled={busy !== null} onClick={() => void dismiss()}>
        Later
      </Button>
      <Button
        size="small"
        variant="contained"
        disabled={busy !== null}
        onClick={() => void install()}
      >
        {busy === "download" ? "Downloading…" : busy === "install" ? "Installing…" : "Install"}
      </Button>
    </Box>
  );
}
