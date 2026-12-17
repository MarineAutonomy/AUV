import { forwardRef, useImperativeHandle, useMemo, useRef } from "react";
import { Box, Button, Tab, Tabs } from "@mui/material";
import { SensorPlotPanel, type SensorPlotPanelHandle } from "./SensorPlotPanel";
import { Ping360ScanPanel, type Ping360ScanPanelHandle } from "./Ping360ScanPanel";
import { FrontscanWaterfallPanel, type FrontscanWaterfallPanelHandle } from "./FrontscanWaterfallPanel";

export type SensorPlotsSectionHandle = { stopAll: () => void };

type SectionKind = "timeseries" | "ping360" | "frontscan";

type SectionDef = {
  id: string;
  label: string;
  kind: SectionKind;
  defaultTopic?: string;
  topicSuggestion?: (t: string) => boolean;
};

type Props = {
  topics: string[];
  getRos: () => any | null;
  onMaximizePing360?: () => void;
  /** Persist which plot sub-tab is active across remounts (e.g. maximize). */
  activeTabId?: string;
  onActiveTabIdChange?: (id: string) => void;
};

type AnyPlotHandle = SensorPlotPanelHandle | Ping360ScanPanelHandle | FrontscanWaterfallPanelHandle;

export const SensorPlotsSection = forwardRef<SensorPlotsSectionHandle, Props>(function SensorPlotsSection(
  { topics, getRos, onMaximizePing360, activeTabId, onActiveTabIdChange },
  ref
) {
  const activePanelRef = useRef<AnyPlotHandle | null>(null);

  const navDefaultTopic = useMemo(() => {
    const hit = topics.find(
      (t) => /navigation\/odometry/i.test(t) || /\/odometry$/i.test(t) || t.endsWith("/navigation/odometry")
    );
    return hit ?? "";
  }, [topics]);

  const sections = useMemo((): SectionDef[] => {
    return [
      {
        id: "sbg",
        label: "SBG",
        kind: "timeseries",
        defaultTopic: "/imu/data",
        topicSuggestion: (t) => /(^|\/)(sbg|imu)(\/|$)/i.test(t),
      },
      {
        id: "dvl_vel",
        label: "DVL_VEL",
        kind: "timeseries",
        defaultTopic: "/dvl/data",
        topicSuggestion: (t) => /(^|\/)dvl\//i.test(t) && /data/i.test(t),
      },
      {
        id: "dvl_pos",
        label: "DVL_POS",
        kind: "timeseries",
        defaultTopic: "/dvl/position",
        topicSuggestion: (t) => /dvl/i.test(t) && /position/i.test(t),
      },
      {
        id: "bar30",
        label: "ARDUINO MEGA",
        kind: "timeseries",
        defaultTopic: "/auv/depth",
        topicSuggestion: (t) => /depth|bar30|auv\/depth/i.test(t),
      },
      {
        id: "ping2",
        label: "PING2",
        kind: "timeseries",
        defaultTopic: "/ping1d/range",
        topicSuggestion: (t) => /ping1d|\/ping.*range|altimeter/i.test(t),
      },
      {
        id: "ping360",
        label: "PING360",
        kind: "ping360",
      },
      {
        id: "frontscan",
        label: "FRONTSCAN",
        kind: "frontscan",
      },
      {
        id: "odom",
        label: "ODOM",
        kind: "timeseries",
        defaultTopic: navDefaultTopic || "/navigation/odometry",
        topicSuggestion: (t) => /odometry|odom/i.test(t),
      },
    ];
  }, [navDefaultTopic]);

  // Controlled by App so maximize→minimize remounts on the same tab with no SBG flash.
  const sensorTab = useMemo(() => {
    if (activeTabId) {
      const idx = sections.findIndex((s) => s.id === activeTabId);
      if (idx >= 0) return idx;
    }
    return 0;
  }, [activeTabId, sections]);

  const active = sections[sensorTab] ?? sections[0];

  useImperativeHandle(ref, () => ({
    stopAll: () => {
      activePanelRef.current?.stop();
    },
  }));

  function stopAllPlots() {
    activePanelRef.current?.stop();
  }

  function selectTab(index: number) {
    activePanelRef.current?.stop();
    const id = sections[index]?.id;
    if (id) onActiveTabIdChange?.(id);
  }

  return (
    <Box
      sx={{
        flex: 1,
        minHeight: 0,
        display: "flex",
        flexDirection: "column",
        overflow: "hidden",
      }}
    >
      <Box
        sx={{
          display: "flex",
          alignItems: "center",
          gap: 1,
          borderBottom: 1,
          borderColor: "divider",
          flexShrink: 0,
          pr: 1,
        }}
      >
        <Tabs
          value={sensorTab}
          onChange={(_e, v) => selectTab(v)}
          variant="scrollable"
          scrollButtons="auto"
          textColor="inherit"
          TabIndicatorProps={{ sx: { backgroundColor: "#ffeb3b", height: 2 } }}
          sx={{
            flex: 1,
            minWidth: 0,
            "& .MuiTab-root": {
              minHeight: 40,
              py: 0.5,
              textTransform: "none",
              color: "rgba(255,255,255,0.55)",
            },
            "& .MuiTab-root.Mui-selected": {
              color: "#ffeb3b",
            },
            "& .MuiTabScrollButton-root": {
              color: "rgba(255,255,255,0.6)",
              "&.Mui-disabled": { opacity: 0.3 },
            },
          }}
        >
          {sections.map((s) => (
            <Tab key={s.id} label={s.label} />
          ))}
        </Tabs>
        <Button size="small" variant="outlined" onClick={stopAllPlots} sx={{ flexShrink: 0 }}>
          Stop plot
        </Button>
      </Box>

      <Box
        sx={{
          flex: 1,
          minHeight: 0,
          overflow: "auto",
          px: 1,
          py: 1.5,
        }}
      >
        {active?.kind === "timeseries" && (
          <SensorPlotPanel
            key={active.id}
            ref={activePanelRef as React.MutableRefObject<SensorPlotPanelHandle | null>}
            label={active.label}
            omitTitle
            topics={topics}
            defaultTopic={active.id === "odom" ? navDefaultTopic || active.defaultTopic || "" : active.defaultTopic || ""}
            topicSuggestion={active.topicSuggestion}
            getRos={getRos}
          />
        )}
        {active?.kind === "ping360" && (
          <Ping360ScanPanel
            key="ping360"
            ref={activePanelRef as React.MutableRefObject<Ping360ScanPanelHandle | null>}
            getRos={getRos}
            onMaximize={onMaximizePing360}
          />
        )}
        {active?.kind === "frontscan" && (
          <FrontscanWaterfallPanel
            key="frontscan"
            ref={activePanelRef as React.MutableRefObject<FrontscanWaterfallPanelHandle | null>}
            getRos={getRos}
          />
        )}
      </Box>
    </Box>
  );
});
