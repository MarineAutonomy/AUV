#!/usr/bin/env bash
# Run autonomy services in order (fail-closed).
set -euo pipefail
# shellcheck source=./_lib.sh
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/_lib.sh"

require_enabled
load_config

SVC_DIR="${AUTONOMY_ROOT}/services"

log "Starting autonomy services (config=${CONFIG_FILE})"
mkdir -p "${STATE_DIR}"
clear_state "udev"
clear_state "nav_sensors"
clear_state "perception_sensors"
clear_state "navigation"
clear_state "nav_integrity"
clear_state "perception_safety"
clear_state "control3d"

"${AUTONOMY_ROOT}/bin/wait_agent.sh"

run_service() {
  local script="$1"
  log "---- running ${script} ----"
  "${SVC_DIR}/${script}"
}

run_service "01_apply_udev.sh"
# Nav + perception devices start together; states still recorded separately.
run_service "02_sensors.sh"
run_service "03_navigation.sh"
run_service "04_nav_integrity.sh"
run_service "05_perception_safety.sh"
run_service "06_control3d.sh"

log "Done. States: udev=$(read_state udev) nav_sensors=$(read_state nav_sensors) perception_sensors=$(read_state perception_sensors) navigation=$(read_state navigation) nav_integrity=$(read_state nav_integrity) perception_safety=$(read_state perception_safety) control3d=$(read_state control3d)"
