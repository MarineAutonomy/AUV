#!/usr/bin/env bash
# Run autonomy services in order (fail-closed). Containers are step 0. Mission is step 8.
set -euo pipefail
# shellcheck source=./_lib.sh
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/_lib.sh"

require_enabled
load_config

SVC_DIR="${AUTONOMY_ROOT}/services"

log "Starting autonomy services (config=${CONFIG_FILE})"
mkdir -p "${STATE_DIR}"
clear_state "containers"
clear_state "udev"
clear_state "nav_sensors"
clear_state "perception_sensors"
clear_state "dvl_reset"
clear_state "navigation"
clear_state "nav_integrity"
clear_state "perception_safety"
clear_state "control3d"
clear_state "mission"
clear_state "mission_name"

run_service() {
  local script="$1"
  log "---- running ${script} ----"
  "${SVC_DIR}/${script}"
}

run_service "00_containers.sh"
"${AUTONOMY_ROOT}/bin/wait_agent.sh"

run_service "01_apply_udev.sh"
# Nav + perception devices start together; states still recorded separately.
run_service "02_sensors.sh"
run_service "03_dvl_reset.sh"
run_service "04_navigation.sh"
run_service "05_nav_integrity.sh"
run_service "06_perception_safety.sh"
run_service "07_control3d.sh"
run_service "08_mission.sh"

log "Done. States: containers=$(read_state containers) udev=$(read_state udev) nav_sensors=$(read_state nav_sensors) perception_sensors=$(read_state perception_sensors) dvl_reset=$(read_state dvl_reset) navigation=$(read_state navigation) nav_integrity=$(read_state nav_integrity) perception_safety=$(read_state perception_safety) control3d=$(read_state control3d) mission=$(read_state mission) mission_name=$(read_state mission_name)"
