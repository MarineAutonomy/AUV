#!/usr/bin/env bash
# Service 1: apply host udev USB rules (symlinks for SBG / Ping2 / cams / Arduino).
set -euo pipefail
# shellcheck source=../bin/_lib.sh
source "$(cd "$(dirname "${BASH_SOURCE[0]}")/../bin" && pwd)/_lib.sh"

load_config
[[ "${SVC_UDEV}" == "1" ]] || { log "Service udev: skipped"; exit 0; }

log "=== Service: apply udev rules ==="
resp="$(agent_post "/devices/udev" "{}")" || die "POST /devices/udev failed"
json_true "${resp}" "ok" || die "udev apply returned not ok: ${resp}"
record_state "udev" "APPLIED"
log "udev rules applied"
stage_pause
