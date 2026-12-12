#!/usr/bin/env bash
# One-click web console (上位机) launcher for the Unitree A2 ONS2 stack.
# Runs on the PC3 host (re-executes itself inside ons2_a2_runtime) or inside the container.
# Stack bring-up/teardown is delegated to scripts/ons2_a2.sh and scripts/ons2_a2_stop.sh.
# Default start launches the hardware Odin1 driver, chassis bridge, PiPER arm bridge,
# web console and Foxglove; the RGB/DTOF stream flags are left as configured.

set -euo pipefail

SCRIPT_NAME="$(basename "${BASH_SOURCE[0]}")"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SESSION="ons2_a2"
CONTAINER="ons2_a2_runtime"
CONTAINER_REPO="/ws/Odin-Nav-Stack2"
WEB_PORT="${A2_WEB_PORT:-18090}"
START_WAIT_SEC="${A2_WEB_WAIT_SEC:-30}"

usage() {
  cat <<EOF
Usage: ${SCRIPT_NAME} [COMMAND] [OPTIONS]

One-click launcher for the ONS2 web console (上位机) of the Unitree A2 stack.
Runs on the PC3 host (jumps into container ${CONTAINER}) or inside the container.

Commands:
  start   (default) Launch hardware Odin1 + chassis bridge + PiPER arm + web console
                     + Foxglove (mapping/teleop mode), wait until :${WEB_PORT} is ready
  status  Show session windows, web console port and log tails
  attach  Attach to tmux session ${SESSION} (Ctrl-b d to detach)
  stop    Stop the stack via scripts/ons2_a2_stop.sh (StopMove + cleanup)

Options (start):
  --mock-odin  Use mock_odin_driver instead of the hardware Odin1 (no camera image)
  --no-arm     Do not launch the PiPER arm bridge (launched by default, stays disabled)
  --no-rgb     Disable Odin1 RGB/DTOF/cloudrender streams (no camera image)
  --with-rgb   Enable them again; with neither flag the camera follows control_command.yaml
  --dry-run    Print the arguments for scripts/ons2_a2.sh and exit; nothing is started
  --arm, --real-odin
               Accepted so older command lines keep working; both are the default now
  -h, --help   Show this help and exit
  Other options are passed through to scripts/ons2_a2.sh
EOF
}

log() { echo "[ons2_a2_web] $*"; }
fail() { echo "[ons2_a2_web][FAIL] $*" >&2; exit 1; }

dry_run=0
for arg in "$@"; do
  case "${arg}" in
    -h|--help)
      usage
      exit 0
      ;;
    --dry-run) dry_run=1 ;;
  esac
done

cmd="start"
if [[ $# -gt 0 && "$1" != -* ]]; then
  cmd="$1"
  shift
fi
case "${cmd}" in
  start|status|attach|stop) ;;
  *)
    usage >&2
    fail "unknown command: ${cmd}"
    ;;
esac

# Arguments for scripts/ons2_a2.sh. RGB/DTOF flags are passed through untouched.
build_start_args() {
  local args=(--mapping --with-web) with_arm=1
  while [[ $# -gt 0 ]]; do
    case "$1" in
      --arm) with_arm=1 ;;  # the default; kept so older command lines keep working
      --no-arm) with_arm=0 ;;
      --real-odin|start|--dry-run) ;;  # the default / already handled
      *) args+=("$1") ;;
    esac
    shift
  done
  if [[ "${with_arm}" -eq 1 ]]; then
    args+=(--with-arm)
  fi
  printf '%s\n' "${args[@]}"
}

# Resolved before the container hop: works on the PC3 host and needs neither docker nor tmux.
if [[ "${dry_run}" -eq 1 ]]; then
  [[ "${cmd}" == "start" ]] || fail "--dry-run is only valid with 'start'"
  mapfile -t dry_args < <(build_start_args "$@")
  echo "bash scripts/ons2_a2.sh ${dry_args[*]}"
  exit 0
fi

# PC3 host: no ROS/tmux here, re-execute inside the runtime container.
if [[ ! -d "${CONTAINER_REPO}" ]]; then
  command -v docker >/dev/null 2>&1 || fail "docker not found: run this script inside container ${CONTAINER}"
  state="$(docker inspect -f '{{.State.Status}}' "${CONTAINER}" 2>/dev/null || true)"
  [[ "${state}" == "running" ]] || fail "container ${CONTAINER} is ${state:-not created or not accessible}; start it first with: docker compose -f docker/a2/docker-compose.a2.yml up -d --no-build"
  tty_args=()
  [[ -t 0 && -t 1 ]] && tty_args=(-i -t)
  exec docker exec "${tty_args[@]}" "${CONTAINER}" bash "${CONTAINER_REPO}/scripts/${SCRIPT_NAME}" "${cmd}" "$@"
fi

REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
LOG_DIR="${A2_LOG_DIR:-${HOME}/a2_logs}"

web_port_open() { (exec 3<>"/dev/tcp/127.0.0.1/${WEB_PORT}") >/dev/null 2>&1; }

print_urls() {
  local ip
  for ip in $(hostname -I 2>/dev/null || true); do
    [[ "${ip}" =~ ^[0-9]+\.[0-9]+\.[0-9]+\.[0-9]+$ ]] || continue
    case "${ip}" in 127.*|172.17.*) continue ;; esac
    echo "  http://${ip}:${WEB_PORT}"
  done
}

show_status() {
  local f
  if tmux has-session -t "${SESSION}" 2>/dev/null; then
    log "tmux session '${SESSION}': running"
    tmux list-windows -t "${SESSION}" -F '  window: #{window_name}'
  else
    log "tmux session '${SESSION}': not running"
  fi
  if web_port_open; then
    log "web console: listening on :${WEB_PORT}"
    print_urls
  else
    log "web console: not listening on :${WEB_PORT}"
  fi
  for f in web_console.log bridge.log; do
    [[ -f "${LOG_DIR}/${f}" ]] || continue
    echo "  --- ${f} (tail) ---"
    tail -n 3 "${LOG_DIR}/${f}" | cut -c1-200 | sed 's/^/  /'
  done
}

cmd_start() {
  if tmux has-session -t "${SESSION}" 2>/dev/null; then
    log "tmux session '${SESSION}' already exists; nothing to start (run 'stop' first to restart)."
    show_status
    return 0
  fi
  local args
  mapfile -t args < <(build_start_args "$@")
  mkdir -p "${LOG_DIR}"
  log "launching: scripts/ons2_a2.sh ${args[*]}"
  bash "${REPO_ROOT}/scripts/ons2_a2.sh" "${args[@]}"
  log "waiting up to ${START_WAIT_SEC}s for the web console on :${WEB_PORT} ..."
  local t0=${SECONDS}
  until web_port_open; do
    if (( SECONDS - t0 >= START_WAIT_SEC )); then
      show_status >&2
      fail "web console did not start within ${START_WAIT_SEC}s"
    fi
    sleep 1
  done
  log "[OK] web console is up. Open:"
  print_urls
  log "SAFETY: starting the stack moves neither the robot (stand_on_start=false) nor the arm (auto_enable=false)."
  log "       Stand the robot up with the physical remote and clear the area before"
  log "       using manual takeover (W/A/S/D/Q/E). The physical remote always has priority."
  log "       Clear the arm's workspace before enabling it from the web console."
}

cmd_attach() {
  tmux has-session -t "${SESSION}" 2>/dev/null || fail "tmux session '${SESSION}' is not running"
  [[ -t 0 && -t 1 ]] || fail "attach needs an interactive terminal"
  exec tmux attach -t "${SESSION}"
}

cmd_stop() {
  bash "${REPO_ROOT}/scripts/ons2_a2_stop.sh"
  if tmux has-session -t "${SESSION}" 2>/dev/null; then
    fail "tmux session '${SESSION}' still exists after stop"
  fi
  log "[OK] stack stopped."
}

case "${cmd}" in
  start) cmd_start "$@" ;;
  status) show_status ;;
  attach) cmd_attach ;;
  stop) cmd_stop ;;
esac
