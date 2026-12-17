#!/usr/bin/env bash
# Service 0: start the always-on vehicle containers, then wait for the vehicle agent.
# foxglove_bridge and sim_bridge stay out of this step.
set -euo pipefail
# shellcheck source=../bin/_lib.sh
source "$(cd "$(dirname "${BASH_SOURCE[0]}")/../bin" && pwd)/_lib.sh"

load_config
[[ "${SVC_CONTAINERS}" == "1" ]] || {
  log "Service containers: skipped"
  clear_state "containers"
  record_state "containers" "SKIPPED"
  log "Containers - SKIPPED"
  exit 0
}

clear_state "containers"
log "=== Service: start always-on containers ==="
start_always_on_containers "${SVC_CONTAINERS_TIMEOUT_S}"
record_state "containers" "ON"
log "Containers - ON"
stage_pause
