import {
  Box,
  Button,
  CircularProgress,
  Dialog,
  DialogActions,
  DialogContent,
  DialogTitle,
  Typography,
} from "@mui/material";
import WarningAmberIcon from "@mui/icons-material/WarningAmber";

export type ExitVehicle = {
  targetId: string;
  label: string;
  host: string;
};

export function VehicleExitDialog(props: {
  open: boolean;
  vehicles: ExitVehicle[];
  checking: boolean;
  onExitGui: () => void;
  onCancel: () => void;
}) {
  const { open, vehicles, checking, onExitGui, onCancel } = props;
  const many = vehicles.length > 1;

  return (
    <Dialog
      open={open}
      onClose={() => {
        if (!checking) onCancel();
      }}
      fullWidth
      maxWidth="sm"
      aria-labelledby="vehicle-exit-title"
      PaperProps={{
        sx: {
          border: "1px solid rgba(244, 67, 54, 0.45)",
          backgroundImage: "none",
        },
      }}
    >
      <DialogTitle id="vehicle-exit-title" sx={{ display: "flex", alignItems: "center", gap: 1.25, pb: 1 }}>
        <WarningAmberIcon color="warning" />
        <Typography variant="h6" sx={{ fontWeight: 800, lineHeight: 1.2 }}>
          Forgot to turn off the vehicles?
        </Typography>
      </DialogTitle>
      <DialogContent>
        {checking ? (
          <Box sx={{ display: "flex", alignItems: "center", gap: 1.5, py: 1 }}>
            <CircularProgress size={20} />
            <Typography variant="body2">Checking which vehicles are still powered on…</Typography>
          </Box>
        ) : (
          <>
            <Typography variant="body1" sx={{ mb: 1.25 }}>
              Please shut them down.
            </Typography>
            <Box
              sx={{
                mb: 1.5,
                px: 1.5,
                py: 1.1,
                borderRadius: 1,
                border: "1px solid rgba(255,255,255,0.12)",
                bgcolor: "rgba(255,255,255,0.04)",
              }}
            >
              {vehicles.map((v) => (
                <Typography
                  key={v.targetId}
                  variant="body2"
                  sx={{ fontFamily: "ui-monospace, SFMono-Regular, Menlo, Monaco, Consolas, monospace" }}
                >
                  {v.label}
                  {v.host ? `  ·  ${v.host}` : ""}
                </Typography>
              ))}
            </Box>
            <Typography variant="body2" sx={{ opacity: 0.8 }}>
              Use the red power button on {many ? "each connected vehicle" : "the connected vehicle"} to stop the
              container and run <Box component="span" sx={{ fontFamily: "ui-monospace, SFMono-Regular, Menlo, Monaco, Consolas, monospace" }}>sudo shutdown now</Box>.
            </Typography>
          </>
        )}
      </DialogContent>
      <DialogActions sx={{ px: 3, pb: 2.25, gap: 1 }}>
        <Button onClick={onCancel} disabled={checking}>
          Stay and shut down
        </Button>
        <Box sx={{ flex: 1 }} />
        <Button variant="contained" onClick={onExitGui} disabled={checking}>
          Exit GUI
        </Button>
      </DialogActions>
    </Dialog>
  );
}
