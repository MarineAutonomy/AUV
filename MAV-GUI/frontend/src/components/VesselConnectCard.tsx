import {
  Alert,
  Autocomplete,
  Box,
  Button,
  Card,
  CardContent,
  Divider,
  TextField,
  Typography,
  IconButton,
  InputAdornment,
  ToggleButton,
  ToggleButtonGroup,
} from "@mui/material";
import Visibility from "@mui/icons-material/Visibility";
import VisibilityOff from "@mui/icons-material/VisibilityOff";
import { useMemo, useState } from "react";
import {
  defaultHostForMode,
  DEFAULT_NETWORK_MODE,
  networkModeLabel,
  networkModeToggleSx,
  type NetworkMode,
} from "../networkMode";
import { loadConnectFieldHistory, rememberConnectFields } from "./connectFieldHistory";

export type VesselKey = "AUV" | "ASV";

export type VesselProfile = {
  user: string;
  host: string;
  port: string;
  password: string;
  auvDir: string;
  networkMode?: NetworkMode;
};

export function VesselConnectCard(props: {
  title: VesselKey;
  value: VesselProfile;
  disabled?: boolean;
  busy?: boolean;
  connectedLabel?: string | null;
  errorText?: string | null;
  onChange: (next: VesselProfile) => void;
  onConnect: () => void;
  onOpenDashboard?: () => void;
  onDisconnect?: () => void;
}) {
  const { title, value, disabled, busy, connectedLabel, errorText, onChange, onConnect, onOpenDashboard, onDisconnect } =
    props;
  const [showPassword, setShowPassword] = useState(false);
  const [historyTick, setHistoryTick] = useState(0);
  const history = useMemo(() => loadConnectFieldHistory(title), [title, historyTick]);
  const fieldsDisabled = disabled || !!busy;

  const handleConnect = () => {
    rememberConnectFields(title, value);
    setHistoryTick((n) => n + 1);
    onConnect();
  };

  return (
    <Card variant="outlined" sx={{ flex: 1, minWidth: 320 }}>
      <CardContent sx={{ display: "flex", flexDirection: "column", gap: 1.5 }}>
        <Typography variant="h6" sx={{ letterSpacing: 0.8, fontWeight: 800 }}>
          {title}
        </Typography>
        <Divider />

        <Box
          component="form"
          onSubmit={(e) => {
            e.preventDefault();
            if (fieldsDisabled) return;
            handleConnect();
          }}
          sx={{ display: "flex", flexDirection: "column", gap: 1.5 }}
        >
          {title === "AUV" && (
            <Box sx={{ display: "flex", flexDirection: "column", gap: 0.5 }}>
              <Typography variant="body2" sx={{ opacity: 0.75 }}>
                Network mode
              </Typography>
              <ToggleButtonGroup
                exclusive
                size="small"
                value={value.networkMode ?? DEFAULT_NETWORK_MODE}
                disabled={fieldsDisabled}
                sx={networkModeToggleSx}
                onChange={(_e, mode: NetworkMode | null) => {
                  if (!mode) return;
                  onChange({ ...value, networkMode: mode, host: defaultHostForMode(mode) });
                }}
              >
                <ToggleButton value="lan">{networkModeLabel("lan")}</ToggleButton>
                <ToggleButton value="wifi">{networkModeLabel("wifi")}</ToggleButton>
              </ToggleButtonGroup>
            </Box>
          )}

          <Box sx={{ display: "grid", gridTemplateColumns: "1fr 1fr 110px", gap: 1 }}>
            <TextField
              size="small"
              label="User"
              value={value.user}
              disabled={fieldsDisabled}
              onChange={(e) => onChange({ ...value, user: e.target.value })}
            />
            <Autocomplete
              freeSolo
              options={history.hosts}
              inputValue={value.host}
              disabled={fieldsDisabled}
              onInputChange={(_e, next, reason) => {
                if (reason === "reset") return;
                onChange({ ...value, host: next });
              }}
              renderInput={(params) => (
                <TextField
                  {...params}
                  size="small"
                  label="IP / Host"
                  placeholder={
                    title === "AUV" ? defaultHostForMode(value.networkMode ?? DEFAULT_NETWORK_MODE) : undefined
                  }
                />
              )}
            />
            <Autocomplete
              freeSolo
              options={history.ports}
              inputValue={value.port}
              disabled={fieldsDisabled}
              onInputChange={(_e, next, reason) => {
                if (reason === "reset") return;
                onChange({ ...value, port: next });
              }}
              renderInput={(params) => <TextField {...params} size="small" label="Port" />}
            />
          </Box>

          <Box sx={{ display: "grid", gridTemplateColumns: "1fr 1fr", gap: 1 }}>
            <TextField
              size="small"
              label="Password"
              type={showPassword ? "text" : "password"}
              value={value.password}
              disabled={fieldsDisabled}
              onChange={(e) => onChange({ ...value, password: e.target.value })}
              InputProps={{
                endAdornment: (
                  <InputAdornment position="end">
                    <IconButton
                      size="small"
                      type="button"
                      onClick={() => setShowPassword((p) => !p)}
                      edge="end"
                      disabled={fieldsDisabled}
                    >
                      {showPassword ? <VisibilityOff fontSize="small" /> : <Visibility fontSize="small" />}
                    </IconButton>
                  </InputAdornment>
                ),
              }}
            />
            <Autocomplete
              freeSolo
              options={history.dirs}
              inputValue={value.auvDir}
              disabled={fieldsDisabled}
              onInputChange={(_e, next, reason) => {
                if (reason === "reset") return;
                onChange({ ...value, auvDir: next });
              }}
              renderInput={(params) => (
                <TextField
                  {...params}
                  size="small"
                  label={title === "ASV" ? "ASV Directory" : "AUV Directory"}
                />
              )}
            />
          </Box>

          <Box sx={{ display: "flex", gap: 1, alignItems: "center", mt: 1, flexWrap: "wrap" }}>
            <Button type="submit" variant="contained" disabled={fieldsDisabled}>
              Connect
            </Button>
            {connectedLabel && onOpenDashboard && (
              <Button type="button" variant="outlined" disabled={fieldsDisabled} onClick={onOpenDashboard}>
                Open Dashboard
              </Button>
            )}
            {connectedLabel && onDisconnect && (
              <Button type="button" variant="outlined" color="error" disabled={fieldsDisabled} onClick={onDisconnect}>
                Disconnect
              </Button>
            )}
            {connectedLabel ? (
              <Alert severity="success" sx={{ py: 0.25 }}>
                Connected: <b>{connectedLabel}</b>
              </Alert>
            ) : (
              <Typography variant="body2" sx={{ opacity: 0.7 }}>
                Enter credentials and press Enter / Connect.
              </Typography>
            )}
          </Box>
        </Box>

        {!!errorText && (
          <Alert severity="error" sx={{ mt: 0.5 }}>
            {errorText}
          </Alert>
        )}
      </CardContent>
    </Card>
  );
}
