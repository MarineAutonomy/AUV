import { useCallback, useRef, useState } from "react";
import { Box, Divider, IconButton, Paper, Typography } from "@mui/material";
import RefreshIcon from "@mui/icons-material/Refresh";
import { TerminalPane } from "./TerminalPane";

type CellId = "tl" | "tr" | "bl" | "br";

type Props = {
  visible: boolean;
  mounted: boolean;
  wsBase: string;
  targetId: string | null;
};

function useHDrag(initial: number) {
  const [pct, setPct] = useState(initial);
  const containerRef = useRef<HTMLDivElement | null>(null);

  const onPointerDown = useCallback(
    (e: React.PointerEvent) => {
      e.preventDefault();
      const container = containerRef.current;
      if (!container) return;
      const startX = e.clientX;
      const startPct = pct;
      const w = container.getBoundingClientRect().width;
      const onMove = (ev: PointerEvent) => {
        setPct(Math.min(80, Math.max(20, startPct + ((ev.clientX - startX) / w) * 100)));
      };
      const onUp = () => {
        document.removeEventListener("pointermove", onMove);
        document.removeEventListener("pointerup", onUp);
        document.body.style.cursor = "";
        document.body.style.userSelect = "";
      };
      document.body.style.cursor = "col-resize";
      document.body.style.userSelect = "none";
      document.addEventListener("pointermove", onMove);
      document.addEventListener("pointerup", onUp);
    },
    [pct],
  );

  return { pct, containerRef, onPointerDown };
}

function useVDrag(initial: number) {
  const [pct, setPct] = useState(initial);
  const containerRef = useRef<HTMLDivElement | null>(null);

  const onPointerDown = useCallback(
    (e: React.PointerEvent) => {
      e.preventDefault();
      const container = containerRef.current;
      if (!container) return;
      const startY = e.clientY;
      const startPct = pct;
      const h = container.getBoundingClientRect().height;
      const onMove = (ev: PointerEvent) => {
        setPct(Math.min(80, Math.max(20, startPct + ((ev.clientY - startY) / h) * 100)));
      };
      const onUp = () => {
        document.removeEventListener("pointermove", onMove);
        document.removeEventListener("pointerup", onUp);
        document.body.style.cursor = "";
        document.body.style.userSelect = "";
      };
      document.body.style.cursor = "row-resize";
      document.body.style.userSelect = "none";
      document.addEventListener("pointermove", onMove);
      document.addEventListener("pointerup", onUp);
    },
    [pct],
  );

  return { pct, containerRef, onPointerDown };
}

const hHandleSx = {
  flex: "0 0 8px",
  cursor: "col-resize",
  display: "flex",
  alignItems: "center",
  justifyContent: "center",
  "&:hover > div, &:active > div": { bgcolor: "primary.main" },
} as const;

const vHandleSx = {
  flex: "0 0 8px",
  cursor: "row-resize",
  display: "flex",
  alignItems: "center",
  justifyContent: "center",
  "&:hover > div, &:active > div": { bgcolor: "primary.main" },
} as const;

const hPillSx = { width: 3, height: 40, borderRadius: 2, bgcolor: "divider", transition: "background-color 0.15s" } as const;
const vPillSx = { height: 3, width: 40, borderRadius: 2, bgcolor: "divider", transition: "background-color 0.15s" } as const;

function TermCell({
  label,
  focused,
  onFocus,
  onRefresh,
  children,
}: {
  label: string;
  focused: boolean;
  onFocus: () => void;
  onRefresh: () => void;
  children: React.ReactNode;
}) {
  return (
    <Paper
      onFocusCapture={onFocus}
      onPointerDown={onFocus}
      sx={{ flex: 1, display: "flex", flexDirection: "column", overflow: "hidden", minWidth: 0, minHeight: 0 }}
    >
      <Box
        sx={{
          px: 1,
          py: 0.25,
          display: "flex",
          alignItems: "center",
          justifyContent: "space-between",
          bgcolor: focused ? "#c0392b" : "action.hover",
          color: focused ? "#fff" : "text.secondary",
          transition: "background-color 0.15s, color 0.15s",
        }}
      >
        <Typography variant="subtitle2" sx={{ px: 1, fontSize: "0.75rem" }}>
          {label}
        </Typography>
        <IconButton
          size="small"
          onClick={(e) => {
            e.stopPropagation();
            onRefresh();
          }}
          sx={{ color: "inherit", p: 0.5 }}
          title="Reconnect terminal"
        >
          <RefreshIcon sx={{ fontSize: 14 }} />
        </IconButton>
      </Box>
      <Divider />
      <Box sx={{ flex: 1, minHeight: 0, display: "flex" }}>{children}</Box>
    </Paper>
  );
}

export function TerminalSplitPane({ visible, mounted, wsBase, targetId }: Props) {
  const hDrag = useHDrag(50);
  const vDrag = useVDrag(50);
  const [focusedCell, setFocusedCell] = useState<CellId>("tl");
  const [refreshSeq, setRefreshSeq] = useState<Record<CellId, number>>({
    tl: 0,
    tr: 0,
    bl: 0,
    br: 0,
  });

  const refreshCell = (id: CellId) => {
    setRefreshSeq((prev) => ({ ...prev, [id]: prev[id] + 1 }));
  };

  return (
    <Box
      ref={(el: HTMLDivElement | null) => {
        hDrag.containerRef.current = el;
        vDrag.containerRef.current = el;
      }}
      sx={{
        flex: 1,
        display: visible ? "flex" : "none",
        flexDirection: "column",
        p: 1,
        gap: 0,
        overflow: "hidden",
      }}
    >
      {/* Top row */}
      <Box sx={{ flex: `0 0 calc(${vDrag.pct}% - 4px)`, display: "flex", overflow: "hidden" }}>
        <Box sx={{ flex: `0 0 calc(${hDrag.pct}% - 4px)`, display: "flex", overflow: "hidden" }}>
          <TermCell
            label="Vehicle"
            focused={focusedCell === "tl"}
            onFocus={() => setFocusedCell("tl")}
            onRefresh={() => refreshCell("tl")}
          >
            {mounted && (
              <TerminalPane
                key={`tl-${refreshSeq.tl}`}
                mode="jetson"
                wsBase={wsBase}
                targetId={targetId}
                visible={visible}
              />
            )}
          </TermCell>
        </Box>
        <Box onPointerDown={hDrag.onPointerDown} sx={hHandleSx}>
          <Box sx={hPillSx} />
        </Box>
        <Box sx={{ flex: 1, display: "flex", overflow: "hidden" }}>
          <TermCell
            label="Docker"
            focused={focusedCell === "tr"}
            onFocus={() => setFocusedCell("tr")}
            onRefresh={() => refreshCell("tr")}
          >
            {mounted && (
              <TerminalPane
                key={`tr-${refreshSeq.tr}`}
                mode="docker"
                wsBase={wsBase}
                targetId={targetId}
                visible={visible}
              />
            )}
          </TermCell>
        </Box>
      </Box>

      {/* Horizontal divider */}
      <Box onPointerDown={vDrag.onPointerDown} sx={vHandleSx}>
        <Box sx={vPillSx} />
      </Box>

      {/* Bottom row */}
      <Box sx={{ flex: 1, display: "flex", overflow: "hidden" }}>
        <Box sx={{ flex: `0 0 calc(${hDrag.pct}% - 4px)`, display: "flex", overflow: "hidden" }}>
          <TermCell
            label="Vehicle"
            focused={focusedCell === "bl"}
            onFocus={() => setFocusedCell("bl")}
            onRefresh={() => refreshCell("bl")}
          >
            {mounted && (
              <TerminalPane
                key={`bl-${refreshSeq.bl}`}
                mode="jetson"
                wsBase={wsBase}
                targetId={targetId}
                visible={visible}
              />
            )}
          </TermCell>
        </Box>
        <Box onPointerDown={hDrag.onPointerDown} sx={hHandleSx}>
          <Box sx={hPillSx} />
        </Box>
        <Box sx={{ flex: 1, display: "flex", overflow: "hidden" }}>
          <TermCell
            label="Docker"
            focused={focusedCell === "br"}
            onFocus={() => setFocusedCell("br")}
            onRefresh={() => refreshCell("br")}
          >
            {mounted && (
              <TerminalPane
                key={`br-${refreshSeq.br}`}
                mode="docker"
                wsBase={wsBase}
                targetId={targetId}
                visible={visible}
              />
            )}
          </TermCell>
        </Box>
      </Box>
    </Box>
  );
}
