import {
  Alert,
  Box,
  Button,
  Chip,
  Divider,
  Stack,
  Table,
  TableBody,
  TableCell,
  TableHead,
  TableRow,
  Typography,
} from "@mui/material";

export type ParsedSbgMagReport = {
  mode: string;
  bandwidth: string;
  quality: string;
  confidence: string;
  usedPoints: string;
  before: string[];
  after: string[];
  accuracy: string[];
  offset: string[];
  matrix: string[][];
  reportFile: string;
  raw: string;
};

function nums(line: string): string[] {
  return line
    .replace(/^\[[^\]]+\]/, "")
    .trim()
    .split(/[\t\s]+/)
    .filter(Boolean);
}

export function parseSbgMagReport(text: string): ParsedSbgMagReport {
  const lines = text.split(/\r?\n/).map((l) => l.trimEnd());
  const get = (re: RegExp) => {
    for (const ln of lines) {
      const m = ln.match(re);
      if (m) return (m[1] ?? "").trim();
    }
    return "";
  };

  let before: string[] = [];
  let after: string[] = [];
  let accuracy: string[] = [];
  let offset: string[] = [];
  const matrix: string[][] = [];
  let matrixMode = false;

  for (const ln of lines) {
    const t = ln.trim();
    if (/^\[Before\]/i.test(t)) before = nums(t);
    else if (/^\[After\]/i.test(t)) after = nums(t);
    else if (/^\[Accuracy\]/i.test(t)) accuracy = nums(t);
    else if (/^\*?\s*Offset/i.test(t)) offset = nums(t.replace(/^\*?\s*Offset/i, ""));
    else if (/^\*?\s*Matrix/i.test(t)) {
      matrixMode = true;
      continue;
    } else if (matrixMode) {
      if (!t || t.startsWith("(") || t.startsWith("=") || t.startsWith("*")) {
        matrixMode = false;
      } else {
        const row = t.split(/[\t\s]+/).filter(Boolean);
        if (row.length >= 3) matrix.push(row.slice(0, 3));
        if (matrix.length >= 3) matrixMode = false;
      }
    }
  }

  return {
    mode: get(/CALIB_MODE\s*=\s*(.+)$/i),
    bandwidth: get(/CALIB_BW\s*=\s*(.+)$/i),
    quality: get(/Quality:\s*(.+)$/i),
    confidence: get(/Confidence:\s*(.+)$/i),
    usedPoints: get(/Used points\s*:\s*(.+)$/i),
    before,
    after,
    accuracy,
    offset,
    matrix,
    reportFile: get(/\(report file:\s*(.+?)\s*\)/i),
    raw: text,
  };
}

function toneForQuality(q: string): "success" | "warning" | "error" | "default" {
  const s = q.toLowerCase();
  if (s.includes("optimal") || s.includes("good")) return "success";
  if (s.includes("poor") || s.includes("medium")) return "warning";
  if (s.includes("invalid") || s.includes("bad")) return "error";
  return "default";
}

function toneForConfidence(c: string): "success" | "warning" | "error" | "default" {
  const s = c.toLowerCase();
  if (s.includes("high")) return "success";
  if (s.includes("medium")) return "warning";
  if (s.includes("low")) return "error";
  return "default";
}

function StatChip({
  label,
  value,
  color,
}: {
  label: string;
  value: string;
  color: "success" | "warning" | "error" | "default";
}) {
  return (
    <Box
      sx={{
        flex: "1 1 140px",
        minWidth: 120,
        p: 1.25,
        borderRadius: 1.5,
        border: "1px solid",
        borderColor: "divider",
        bgcolor: "background.paper",
      }}
    >
      <Typography variant="caption" color="text.secondary" sx={{ letterSpacing: 0.4 }}>
        {label}
      </Typography>
      <Box sx={{ mt: 0.5 }}>
        <Chip
          size="small"
          label={value || "—"}
          color={color === "default" ? "default" : color}
          variant={color === "default" ? "outlined" : "filled"}
          sx={{ fontWeight: 700, textTransform: "capitalize" }}
        />
      </Box>
    </Box>
  );
}

const COMPACT_CELL = {
  border: "1px solid",
  borderColor: "divider",
  py: 0.55,
  px: 0.75,
  height: 28,
  fontSize: 12,
  fontFamily: "ui-monospace, monospace",
  lineHeight: 1.2,
  textAlign: "right" as const,
};

function MetricTable({
  title,
  rows,
}: {
  title: string;
  rows: { label: string; values: string[] }[];
}) {
  const has = rows.some((r) => r.values.length > 0);
  if (!has) return null;
  return (
    <Box sx={{ flex: "1 1 0", minWidth: 200 }}>
      <Typography variant="caption" color="text.secondary" sx={{ fontWeight: 700, letterSpacing: 0.5 }}>
        {title}
      </Typography>
      <Table
        size="small"
        sx={{
          mt: 0.5,
          width: "100%",
          tableLayout: "fixed",
          borderCollapse: "collapse",
          "& th, & td": { ...COMPACT_CELL },
          "& th": { color: "text.secondary", fontWeight: 600 },
          "& td:first-of-type, & th:first-of-type": {
            textAlign: "left",
            fontFamily: "inherit",
            width: "36%",
          },
        }}
      >
        <TableHead>
          <TableRow>
            <TableCell />
            <TableCell align="right">Mean</TableCell>
            <TableCell align="right">Std</TableCell>
            <TableCell align="right">Max</TableCell>
          </TableRow>
        </TableHead>
        <TableBody>
          {rows.map((r) => (
            <TableRow key={r.label}>
              <TableCell>{r.label}</TableCell>
              <TableCell align="right">{r.values[0] ?? "—"}</TableCell>
              <TableCell align="right">{r.values[1] ?? "—"}</TableCell>
              <TableCell align="right">{r.values[2] ?? "—"}</TableCell>
            </TableRow>
          ))}
        </TableBody>
      </Table>
    </Box>
  );
}

type Props = {
  reportText: string;
  busy: boolean;
  saved: boolean;
  canSave: boolean;
  onSave: () => void;
  onDiscard: () => void;
};

export default function SbgMagCalibReport({
  reportText,
  busy,
  saved,
  canSave,
  onSave,
  onDiscard,
}: Props) {
  const r = parseSbgMagReport(reportText);
  const parsedWell = Boolean(r.quality || r.confidence || r.usedPoints);

  return (
    <Box
      sx={{
        display: "flex",
        flexDirection: "column",
        gap: 1.5,
        p: 1.5,
        borderRadius: 2,
        border: "1px solid",
        borderColor: "divider",
        bgcolor: "rgba(255,255,255,0.03)",
      }}
    >
      <Box sx={{ display: "flex", alignItems: "baseline", justifyContent: "space-between", gap: 1, flexWrap: "wrap" }}>
        <Typography variant="subtitle2" sx={{ fontWeight: 700, letterSpacing: 0.3 }}>
          Calibration report
        </Typography>
        <Typography variant="caption" color="text.secondary">
          {[r.mode, r.bandwidth].filter(Boolean).join(" · ") || "SBG magnetometer"}
        </Typography>
      </Box>

      {!parsedWell ? (
        <Box
          component="pre"
          sx={{
            m: 0,
            p: 1.25,
            borderRadius: 1,
            bgcolor: "rgba(0,0,0,0.25)",
            fontFamily: "ui-monospace, SFMono-Regular, Menlo, Monaco, Consolas, monospace",
            fontSize: 12,
            whiteSpace: "pre-wrap",
            maxHeight: 220,
            overflow: "auto",
          }}
        >
          {reportText}
        </Box>
      ) : (
        <>
          <Stack direction="row" spacing={1} useFlexGap flexWrap="wrap">
            <StatChip label="Quality" value={r.quality} color={toneForQuality(r.quality)} />
            <StatChip label="Confidence" value={r.confidence} color={toneForConfidence(r.confidence)} />
            <Box
              sx={{
                flex: "1 1 140px",
                minWidth: 120,
                p: 1.25,
                borderRadius: 1.5,
                border: "1px solid",
                borderColor: "divider",
                bgcolor: "background.paper",
              }}
            >
              <Typography variant="caption" color="text.secondary" sx={{ letterSpacing: 0.4 }}>
                Used points
              </Typography>
              <Typography variant="h6" sx={{ mt: 0.25, fontWeight: 700, fontSize: 18 }}>
                {r.usedPoints || "—"}
              </Typography>
            </Box>
          </Stack>

          <Box
            sx={{
              display: "flex",
              flexWrap: "wrap",
              gap: 2,
              alignItems: "stretch",
            }}
          >
            <MetricTable
              title="Error (mean / std / max)"
              rows={[
                { label: "Before", values: r.before },
                { label: "After", values: r.after },
                { label: "Accuracy (°)", values: r.accuracy },
              ]}
            />

            {r.matrix.length > 0 && (
              <Box sx={{ flex: "1 1 0", minWidth: 200 }}>
                <Typography variant="caption" color="text.secondary" sx={{ fontWeight: 700, letterSpacing: 0.5 }}>
                  Soft-iron matrix
                </Typography>
                <Table
                  size="small"
                  sx={{
                    mt: 0.5,
                    width: "100%",
                    tableLayout: "fixed",
                    borderCollapse: "collapse",
                    "& th, & td": { ...COMPACT_CELL },
                    "& th": { color: "text.secondary", fontWeight: 600 },
                  }}
                >
                  <TableHead>
                    <TableRow>
                      {["X", "Y", "Z"].map((h) => (
                        <TableCell key={h} align="right">
                          {h}
                        </TableCell>
                      ))}
                    </TableRow>
                  </TableHead>
                  <TableBody>
                    {r.matrix.map((row, i) => (
                      <TableRow key={i}>
                        {row.map((v, j) => (
                          <TableCell key={j}>{v}</TableCell>
                        ))}
                      </TableRow>
                    ))}
                  </TableBody>
                </Table>
              </Box>
            )}
          </Box>

          {r.offset.length > 0 && (
            <Box>
              <Typography variant="caption" color="text.secondary" sx={{ fontWeight: 700, letterSpacing: 0.5 }}>
                Offset
              </Typography>
              <Stack direction="row" spacing={0.75} sx={{ mt: 0.75 }} useFlexGap flexWrap="wrap">
                {["X", "Y", "Z"].map((axis, i) => (
                  <Chip
                    key={axis}
                    size="small"
                    variant="outlined"
                    label={`${axis}: ${r.offset[i] ?? "—"}`}
                    sx={{ fontFamily: "ui-monospace, monospace" }}
                  />
                ))}
              </Stack>
            </Box>
          )}

          {r.reportFile && (
            <Typography variant="caption" color="text.secondary" sx={{ wordBreak: "break-all" }}>
              Saved on vehicle: {r.reportFile}
            </Typography>
          )}
        </>
      )}

      <Divider />

      <Box sx={{ display: "flex", gap: 1, flexWrap: "wrap", alignItems: "center" }}>
        <Button
          variant="contained"
          disabled={busy || !canSave || saved}
          onClick={onSave}
          sx={{
            bgcolor: saved ? "#43a047" : "#ffeb3b",
            color: saved ? "#fff" : "rgba(0,0,0,0.87)",
            "&:hover": { bgcolor: saved ? "#388e3c" : "#fdd835" },
          }}
        >
          {busy ? "SAVING…" : saved ? "SAVED" : "SAVE"}
        </Button>
        <Button variant="outlined" disabled={busy || saved} onClick={onDiscard}>
          DON&apos;T SAVE
        </Button>
      </Box>

      {saved && (
        <Alert severity="success" sx={{ py: 0.5 }}>
          This calibration has been saved to the SBG device successfully.
        </Alert>
      )}
    </Box>
  );
}
