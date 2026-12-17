#!/usr/bin/env bash
# Service 7: 3D PID controller (auv_3d_pid_control).
# After nav_ok + FrontScan safety. Controller respects /guidance/nav_ok and safety_ok.
set -euo pipefail
# shellcheck source=../bin/_lib.sh
source "$(cd "$(dirname "${BASH_SOURCE[0]}")/../bin" && pwd)/_lib.sh"

load_config
[[ "${SVC_CONTROL3D}" == "1" ]] || {
  log "Service control3d: skipped"
  clear_state "control3d"
  exit 0
}

require_state "navigation" "ACTIVE"
require_state "nav_integrity" "OK"
if [[ "${SVC_PERCEPTION_SAFETY}" == "1" ]]; then
  require_state "perception_safety" "OK"
else
  log "Perception safety disabled — starting control3d without the safety gate"
fi

clear_state "control3d"
log "=== Service: 3D PID controller ==="
agent_post "/control3d/start" "{}" >/dev/null \
  || die "POST /control3d/start failed"
wait_json_true \
  "/control3d/status" \
  "running" \
  "${SVC_CONTROL3D_TIMEOUT_S}" \
  "control3d"
record_state "control3d" "ACTIVE"
log "Control3D - ACTIVE (respects /guidance/nav_ok + /guidance/safety_ok)"
stage_pause
