#!/usr/bin/env bash
# Service 2: start navigation + perception sensors, including Uno lights (parallel POSTs).
# Records state/nav_sensors and state/perception_sensors separately when each
# subset is ready — DVL reset (03), navigation (04), and safety (06) keep their own gates.
set -euo pipefail
# shellcheck source=../bin/_lib.sh
source "$(cd "$(dirname "${BASH_SOURCE[0]}")/../bin" && pwd)/_lib.sh"

load_config

if [[ "${SVC_NAV_SENSORS}" != "1" && "${SVC_PERC_SENSORS}" != "1" ]]; then
  log "Service sensors: skipped (both groups disabled)"
  clear_state "nav_sensors"
  clear_state "perception_sensors"
  exit 0
fi

log "=== Service: nav + perception sensors (parallel) ==="
start_nav_and_perception_sensors_parallel \
  "${SVC_NAV_SENSORS_IDS}" \
  "${SVC_PERC_SENSORS_IDS}" \
  "${SVC_NAV_SENSORS_TIMEOUT_S}" \
  "${SVC_PERC_SENSORS_TIMEOUT_S}" \
  "${SVC_NAV_SENSORS}" \
  "${SVC_PERC_SENSORS}"

stage_pause
