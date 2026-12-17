#!/usr/bin/env bash
# Shared helpers for the four autonomy services.
set -euo pipefail

AUTONOMY_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
REPO_ROOT="$(cd "${AUTONOMY_ROOT}/.." && pwd)"
CONFIG_FILE="${AUTONOMY_CONFIG:-${AUTONOMY_ROOT}/config/default.yaml}"
ENABLED_FILE="${AUTONOMY_ROOT}/enabled"
STATE_DIR="${AUTONOMY_ROOT}/state"

log() {
  printf '[autonomy %s] %s\n' "$(date -Is)" "$*"
}

die() {
  log "ERROR: $*"
  exit 1
}

require_enabled() {
  if [[ ! -e "${ENABLED_FILE}" ]]; then
    log "Gate file missing (${ENABLED_FILE}) — boot sequence disabled. Create autonomy/enabled to enable."
    exit 0
  fi
}

load_config() {
  local out
  out="$(python3 "${AUTONOMY_ROOT}/bin/_read_config.py" "${CONFIG_FILE}")" \
    || die "failed to parse ${CONFIG_FILE}"
  # shellcheck disable=SC1090
  eval "${out}"
}

agent_get() {
  local path="$1"
  curl -fsS --max-time 15 "${AGENT_URL}${path}"
}

agent_post() {
  local path="$1"
  local body="${2:-{}}"
  curl -fsS --max-time 180 \
    -H 'Content-Type: application/json' \
    -d "${body}" \
    -X POST \
    "${AGENT_URL}${path}"
}

json_true() {
  local json="$1"
  local field="$2"
  python3 - "$json" "$field" <<'PY'
import json, sys
data = json.loads(sys.argv[1])
field = sys.argv[2]
cur = data
for part in field.split("."):
    if not isinstance(cur, dict) or part not in cur:
        sys.exit(1)
    cur = cur[part]
sys.exit(0 if cur not in (False, None, 0, "") else 1)
PY
}

wait_json_true() {
  local path="$1"
  local field="$2"
  local timeout_s="${3:-60}"
  local label="${4:-${path}}"
  local deadline=$((SECONDS + timeout_s))
  local resp
  while (( SECONDS < deadline )); do
    if resp="$(agent_get "${path}" 2>/dev/null)" && json_true "${resp}" "${field}"; then
      log "Ready: ${label}"
      return 0
    fi
    sleep 2
  done
  die "Timed out waiting for ${label} (${path} → ${field})"
}

# Fail-closed: integrity process up AND /guidance/nav_ok true (filter ready + healthy odom).
wait_nav_ok() {
  local timeout_s="${1:-180}"
  local deadline=$((SECONDS + timeout_s))
  local resp
  local last_reason="?"
  local running="false"
  local down=0
  while (( SECONDS < deadline )); do
    if resp="$(agent_get "/nav_integrity/status" 2>/dev/null)"; then
      last_reason="$(
        python3 - "$resp" <<'PY'
import json, sys
try:
    j = json.loads(sys.argv[1])
except Exception:
    print("?"); raise SystemExit(0)
print(j.get("reason") or "?")
PY
      )"
      running="$(
        python3 - "$resp" <<'PY'
import json, sys
try:
    j = json.loads(sys.argv[1])
except Exception:
    print("false"); raise SystemExit(0)
print("true" if j.get("navIntegrityRunning") else "false")
PY
      )"
      if json_true "${resp}" "navOk"; then
        log "Ready: nav_ok (filter ready + integrity healthy; reason=${last_reason})"
        return 0
      fi
      if [[ "${running}" != "true" ]]; then
        down=$((down + 1))
        if (( down >= 3 )); then
          die "nav integrity process stopped (last reason=${last_reason})"
        fi
      else
        down=0
      fi
      log "Waiting nav_ok: reason=${last_reason} process=${running}"
    else
      log "Waiting nav_ok: status unreachable"
    fi
    sleep 2
  done
  die "Timed out waiting for navOk after ${timeout_s}s (last reason=${last_reason}, process=${running})"
}

record_state() {
  local key="$1"
  local value="$2"
  mkdir -p "${STATE_DIR}"
  printf '%s\n' "${value}" > "${STATE_DIR}/${key}"
  log "STATE ${key}=${value}"
}

clear_state() {
  local key="$1"
  rm -f "${STATE_DIR}/${key}"
}

read_state() {
  local key="$1"
  local f="${STATE_DIR}/${key}"
  [[ -f "${f}" ]] || { echo ""; return 0; }
  tr -d '\n' < "${f}"
}

require_state() {
  local key="$1"
  local expect="$2"
  local got
  got="$(read_state "${key}")"
  [[ "${got}" == "${expect}" ]] || die "Required state ${key}=${expect} (got '${got}')"
}

stage_pause() {
  local s="${STAGE_DELAY_S:-5}"
  if (( s > 0 )); then
    log "Stage delay ${s}s"
    sleep "${s}"
  fi
}

start_sensor_checked() {
  local sid="$1"
  local timeout_s="${2:-90}"
  log "Starting sensor: ${sid}"
  agent_post "/sensors/start/${sid}" "{}" >/dev/null \
    || die "Failed to POST /sensors/start/${sid}"
  wait_json_true "/sensors/status/${sid}" "running" "${timeout_s}" "sensor ${sid}"
}

# Fire all starts, then wait until every sensor reports running (fail-closed).
start_sensor_group() {
  local label="$1"
  local ids_csv="$2"
  local timeout_s="${3:-90}"
  local sid
  local -a ids=()
  local IFS=','
  # shellcheck disable=SC2086
  set -- ${ids_csv}
  [[ "$#" -gt 0 ]] || die "${label}: empty sensor id list"
  for sid in "$@"; do
    sid="$(echo "${sid}" | tr -d '[:space:]')"
    [[ -n "${sid}" ]] || continue
    ids+=("${sid}")
  done
  [[ "${#ids[@]}" -gt 0 ]] || die "${label}: empty sensor id list"
  log "=== ${label}: starting ${#ids[@]} sensor(s) in parallel: ${ids_csv} ==="

  for sid in "${ids[@]}"; do
    log "Starting sensor: ${sid}"
    agent_post "/sensors/start/${sid}" "{}" >/dev/null \
      || die "Failed to POST /sensors/start/${sid}"
  done

  local deadline=$((SECONDS + timeout_s))
  local pending
  local resp
  while (( SECONDS < deadline )); do
    pending=()
    for sid in "${ids[@]}"; do
      if resp="$(agent_get "/sensors/status/${sid}" 2>/dev/null)" && json_true "${resp}" "running"; then
        continue
      fi
      pending+=("${sid}")
    done
    if [[ "${#pending[@]}" -eq 0 ]]; then
      log "=== ${label}: all sensors running ==="
      return 0
    fi
    log "Waiting ${label}: still starting → ${pending[*]}"
    sleep 2
  done
  die "Timed out waiting for ${label} after ${timeout_s}s (not running: ${pending[*]:-unknown})"
}

_parse_id_csv() {
  # stdout: one id per line
  local ids_csv="$1"
  local sid
  local IFS=','
  # shellcheck disable=SC2086
  set -- ${ids_csv}
  for sid in "$@"; do
    sid="$(echo "${sid}" | tr -d '[:space:]')"
    [[ -n "${sid}" ]] || continue
    printf '%s\n' "${sid}"
  done
}

_group_all_running() {
  local ids_csv="$1"
  local sid resp
  local -a ids=()
  mapfile -t ids < <(_parse_id_csv "${ids_csv}")
  [[ "${#ids[@]}" -gt 0 ]] || return 1
  for sid in "${ids[@]}"; do
    if ! resp="$(agent_get "/sensors/status/${sid}" 2>/dev/null)" || ! json_true "${resp}" "running"; then
      return 1
    fi
  done
  return 0
}

_group_pending() {
  local ids_csv="$1"
  local sid resp
  local -a ids=()
  local -a pending=()
  mapfile -t ids < <(_parse_id_csv "${ids_csv}")
  for sid in "${ids[@]}"; do
    if resp="$(agent_get "/sensors/status/${sid}" 2>/dev/null)" && json_true "${resp}" "running"; then
      continue
    fi
    pending+=("${sid}")
  done
  printf '%s' "${pending[*]}"
}

# Start nav + perception sensors together; record each group state separately when ready.
# Navigation (03) still gates on nav_sensors=ON; safety (05) on perception_sensors=ON.
start_nav_and_perception_sensors_parallel() {
  local nav_csv="$1"
  local perc_csv="$2"
  local nav_timeout_s="${3:-90}"
  local perc_timeout_s="${4:-120}"
  local do_nav="${5:-1}"
  local do_perc="${6:-1}"

  local -a all_ids=()
  local sid
  local nav_recorded=0
  local perc_recorded=0

  if [[ "${do_nav}" == "1" ]]; then
    clear_state "nav_sensors"
    clear_state "navigation"
    mapfile -t -O "${#all_ids[@]}" all_ids < <(_parse_id_csv "${nav_csv}")
  else
    clear_state "nav_sensors"
    nav_recorded=1
  fi
  if [[ "${do_perc}" == "1" ]]; then
    clear_state "perception_sensors"
    mapfile -t -O "${#all_ids[@]}" all_ids < <(_parse_id_csv "${perc_csv}")
  else
    clear_state "perception_sensors"
    perc_recorded=1
  fi

  if [[ "${#all_ids[@]}" -eq 0 ]]; then
    log "No sensor groups enabled — skip sensor bring-up"
    return 0
  fi

  log "=== Sensors: starting ${#all_ids[@]} device(s) in parallel (nav + perception) ==="
  for sid in "${all_ids[@]}"; do
    log "Starting sensor: ${sid}"
    agent_post "/sensors/start/${sid}" "{}" >/dev/null \
      || die "Failed to POST /sensors/start/${sid}"
  done

  local nav_deadline=$((SECONDS + nav_timeout_s))
  local perc_deadline=$((SECONDS + perc_timeout_s))
  local pending_nav pending_perc

  while true; do
    if [[ "${do_nav}" == "1" && "${nav_recorded}" -eq 0 ]]; then
      if _group_all_running "${nav_csv}"; then
        record_state "nav_sensors" "ON"
        log "Navigation sensors - ON"
        nav_recorded=1
      elif (( SECONDS >= nav_deadline )); then
        pending_nav="$(_group_pending "${nav_csv}")"
        die "Timed out waiting for navigation sensors after ${nav_timeout_s}s (not running: ${pending_nav:-unknown})"
      fi
    fi

    if [[ "${do_perc}" == "1" && "${perc_recorded}" -eq 0 ]]; then
      if _group_all_running "${perc_csv}"; then
        record_state "perception_sensors" "ON"
        log "Perception Sensors - ON"
        perc_recorded=1
      elif (( SECONDS >= perc_deadline )); then
        pending_perc="$(_group_pending "${perc_csv}")"
        die "Timed out waiting for perception sensors after ${perc_timeout_s}s (not running: ${pending_perc:-unknown})"
      fi
    fi

    if [[ "${nav_recorded}" -eq 1 && "${perc_recorded}" -eq 1 ]]; then
      log "=== Sensors: nav_sensors + perception_sensors both ON ==="
      return 0
    fi

    pending_nav="done"
    pending_perc="done"
    [[ "${nav_recorded}" -eq 1 ]] || pending_nav="$(_group_pending "${nav_csv}")"
    [[ "${perc_recorded}" -eq 1 ]] || pending_perc="$(_group_pending "${perc_csv}")"
    log "Waiting sensors: nav→${pending_nav} | perc→${pending_perc}"
    sleep 2
  done
}

reset_dvl_after_sensors() {
  local ids_csv="$1"
  local sid
  local resp
  while IFS= read -r sid; do
    [[ "${sid}" == "dvl" ]] || continue
    log "Resetting DVL dead reckoning"
    resp="$(agent_post "/dvl/reset" "{}")" || die "DVL reset request failed"
    json_true "${resp}" "ok" || die "DVL reset was not confirmed: ${resp}"
    log "DVL dead reckoning reset confirmed"
    return 0
  done < <(_parse_id_csv "${ids_csv}")
  log "DVL is not in the navigation sensor list — skip DVL reset"
}

container_name_for_service() {
  case "$1" in
    sookshma) echo "auv" ;;
    rosbridge) echo "auv_rosbridge" ;;
    web_video_server) echo "auv_web_video_server" ;;
    vehicle_agent) echo "auv_vehicle_agent" ;;
    foxglove_bridge) echo "auv_foxglove_bridge" ;;
    sim_bridge) echo "auv_sim_bridge" ;;
    *) echo "$1" ;;
  esac
}

container_running() {
  local name="$1"
  local state
  state="$(docker inspect -f '{{.State.Running}}' "${name}" 2>/dev/null || echo false)"
  [[ "${state}" == "true" ]]
}

# Start only the configured always-on compose services. Does not start foxglove or sim_bridge
# unless those service names are added to services.containers.services.
start_always_on_containers() {
  local timeout_s="${1:-180}"
  local compose="${REPO_ROOT}/${COMPOSE_FILE}"
  local services_csv="${SVC_CONTAINERS_SERVICES:-sookshma,rosbridge,web_video_server,vehicle_agent}"
  local svc cname pending
  local -a services=()

  [[ -f "${compose}" ]] || die "Compose file not found (${compose})"
  command -v docker >/dev/null 2>&1 || die "docker is not available"

  local IFS=','
  # shellcheck disable=SC2086
  set -- ${services_csv}
  for svc in "$@"; do
    svc="$(echo "${svc}" | tr -d '[:space:]')"
    [[ -n "${svc}" ]] || continue
    services+=("${svc}")
  done
  [[ "${#services[@]}" -gt 0 ]] || die "containers: empty service list"

  local already=1
  for svc in "${services[@]}"; do
    cname="$(container_name_for_service "${svc}")"
    if ! container_running "${cname}"; then
      already=0
      break
    fi
  done
  if [[ "${already}" == "1" ]] && curl -fsS --max-time 3 "${AGENT_URL}/health" >/dev/null 2>&1; then
    log "Always-on containers already running and agent healthy"
    return 0
  fi

  local workdir="${REPO_ROOT}/${COMPOSE_WORKDIR:-.devcontainer}"
  local compose_file="${REPO_ROOT}/${COMPOSE_FILE}"
  local -a compose_args=(-p "${COMPOSE_PROJECT:-auv}" -f "${compose_file}")
  if [[ -n "${COMPOSE_OVERRIDE:-}" && -f "${REPO_ROOT}/${COMPOSE_OVERRIDE}" ]]; then
    compose_args+=(-f "${REPO_ROOT}/${COMPOSE_OVERRIDE}")
  fi
  [[ -d "${workdir}" ]] || die "Compose workdir not found (${workdir})"

  log "Starting compose project ${COMPOSE_PROJECT:-auv}: ${services[*]}"
  (cd "${workdir}" && docker compose "${compose_args[@]}" up -d --no-recreate "${services[@]}") \
    || die "docker compose up failed"

  local deadline=$((SECONDS + timeout_s))
  while (( SECONDS < deadline )); do
    pending=()
    for svc in "${services[@]}"; do
      cname="$(container_name_for_service "${svc}")"
      if ! container_running "${cname}"; then
        pending+=("${cname}")
      fi
    done
    if [[ "${#pending[@]}" -eq 0 ]] && curl -fsS --max-time 3 "${AGENT_URL}/health" >/dev/null 2>&1; then
      log "Always-on containers running and agent healthy"
      return 0
    fi
    if [[ "${#pending[@]}" -eq 0 ]]; then
      log "Waiting containers: running, agent not healthy yet"
    else
      log "Waiting containers: ${pending[*]}"
    fi
    sleep 2
  done
  die "Timed out waiting for always-on containers after ${timeout_s}s"
}

ensure_compose_up() {
  [[ "${ENSURE_COMPOSE}" == "1" || "${ENSURE_COMPOSE}" == "true" ]] || return 0
  if curl -fsS --max-time 3 "${AGENT_URL}/health" >/dev/null 2>&1; then
    return 0
  fi
  log "Agent down — starting always-on containers"
  start_always_on_containers "${SVC_CONTAINERS_TIMEOUT_S:-180}"
}
