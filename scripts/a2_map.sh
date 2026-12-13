#!/usr/bin/env bash
# =============================================================================
# Remote ODIN1 Mapping & Data Retrieval One-Click Helper (a2_map.sh)
#
# Runs on a remote engineer's workstation/laptop to orchestrate ODIN1 mapping
# on a Unitree A2 PC3 (`ons2_a2_runtime` container) and pull mapping data back:
#   - mode=olx    (Default, docs/map-tutorial/map-tutorial.zh-CN.md §1B+§2):
#                 Enables `recorddata: 1` + RGB/ODOM/SLAM streams, launches
#                 teleop + Web console (:18090), cleanly flushes `.olx` on SIGINT,
#                 resets `recorddata: 0`, and pulls `recorddata/<ts>/` back for
#                 XAI (https://mindcloudx.ai/) or MindCloud Studio processing.
#   - mode=online (docs/map-tutorial/map-tutorial.zh-CN.md §6 ROS 2):
#                 Launches ODIN1 + pointcloud_saver + teleop + Web console, saves
#                 <name>.pcd, triggers `/odin1/save_map` -> <name>.bin, generates
#                 <name>.{pgm,yaml} via scripts/map_processing/pcd_to_pgm.py,
#                 and pulls all 4 files back to the engineer's workstation.
#   - convert     Offline post-processing after XAI / MindCloud Studio export:
#                 converts <name>.pcd -> <name>.{pgm,yaml} and optionally pushes
#                 the `.bin/.pgm/.yaml` triad to PC3 via scripts/deploy_to_a2.sh.
# =============================================================================

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

DEFAULT_TARGET="unitree@192.168.1.4"
DEFAULT_REMOTE_DIR="~/Odin-Nav-Stack2"
CONTAINER="ons2_a2_runtime"
CONTAINER_REPO="/ws/Odin-Nav-Stack2"
WEB_PORT="${A2_WEB_PORT:-18090}"
PCD_TO_PGM="${REPO_ROOT}/scripts/map_processing/pcd_to_pgm.py"

CMD="run"
CMD_SET=0
TARGET=""
MAP_NAME=""
NAME_EXPLICIT=0
MODE="olx"
MODE_EXPLICIT=0
OUT_DIR=""
OUT_DIR_EXPLICIT=0
REMOTE_DIR="${DEFAULT_REMOTE_DIR}"
REMOTE_SUBDIR=""
DO_SYNC=0
DO_BUILD=0
WITH_ARM=0
NO_WEB=0
NO_RGB=0
NO_PULL=0
ARCHIVE=0
DO_PUSH=0
DRY_RUN=0

PCD_PATH=""
BIN_PATH=""
LIDAR_HEIGHT=""
SLICE_ABOVE=""
SLICE_BELOW=""
RESOLUTION="0.05"

log()  { echo "[a2_map] $*"; }
warn() { echo "[a2_map][WARN] $*" >&2; }
fail() { echo "[a2_map][FAIL] $*" >&2; exit 1; }

usage() {
  cat <<EOF
Usage: $0 [COMMAND] [user@host] [OPTIONS]

Remote ODIN1 mapping & data retrieval helper for Unitree A2 PC3.
Implements both XAI/MindCloud (.olx, recommended) and ROS 2 onboard (online) workflows
from docs/map-tutorial/map-tutorial.zh-CN.md.

Commands:
  run       (default) Configure ODIN1 mapping -> start collection + Web (:18090) ->
                      wait for [Enter] -> gracefully flush/stop -> pull data back
  start     Start remote mapping collection & Web console and return immediately
  finish    Save map (online), gracefully SIGINT ODIN1, reset recorddata=0, and pull data
            (alias: stop)
  pull      Pull latest or named mapping data from PC3 without stopping/starting nodes
  convert   Convert local XAI/MindCloud .pcd (+ optional .bin) to .pgm/.yaml (and --push)
  status    Show remote mapping session, Web port, and existing recorddata/map entries

Options:
  --target user@host     Target A2 PC3 SSH login (default: ${DEFAULT_TARGET})
  --name NAME            Map basename / local bundle folder (default: a2_map_<timestamp>)
  --mode olx|online      Mapping workflow (default: olx)
  --out-dir DIR          Local destination directory (default: ../a2_maps/<NAME>)
  --remote-dir DIR       Remote Odin-Nav-Stack2 directory on PC3 (default: ${DEFAULT_REMOTE_DIR})
  --remote-subdir DIR    [pull] Specific subfolder in odin_ros_driver/recorddata or map
  --sync                 Run deploy_to_a2.sh before starting mapping
  --build                With --sync, incrementally build on PC3 (--build)
  --with-arm             Also launch PiPER arm bridge during mapping (disabled by default)
  --no-web               Do not launch web_console (:18090)
  --no-rgb               [online only] Disable RGB/DTOF streams to reduce USB/CPU load
  --no-pull              [finish] Stop/save remotely without pulling data back
  --archive              Also pack a compressed .tar.gz archive locally after pulling
  --push                 [convert] Push generated .bin/.pgm/.yaml to PC3 via deploy_to_a2.sh
  --pcd PATH             [convert] Input .pcd file exported by XAI or MindCloud Studio
  --bin PATH             [convert] Matching .bin relocalization file (copied/pushed if set)
  --lidar-height M       Z mounting height for pcd_to_pgm.py (convert default: 0.545; online: 0.0)
  --slice-above M        Upper Z slice margin (convert default: 0.30; online: 0.60)
  --slice-below M        Lower Z slice margin (convert default: 0.20; online: 0.30)
  --resolution R         Occupancy grid resolution in m/cell (default: 0.05)
  --dry-run              Print planned actions/commands without SSH, rsync, or file writes
  -h, --help             Show this help message and exit
EOF
}

require_arg_value() {
  if [[ $# -lt 2 || -z "$2" ]]; then
    fail "Option $1 requires a value"
  fi
}

validate_number() {
  local label="$1" val="$2"
  [[ "${val}" =~ ^[0-9]+([.][0-9]+)?$ ]] || fail "${label} must be a non-negative number (got '${val}')"
}

validate_safe_name() {
  local label="$1" val="$2"
  [[ -n "${val}" ]] || fail "${label} cannot be empty"
  [[ "${val}" != *"/"* && "${val}" != *".."* && "${val}" =~ ^[A-Za-z0-9._-]+$ ]] \
    || fail "${label} may only contain [A-Za-z0-9._-] without slashes or '..' (got '${val}')"
}

if [[ $# -gt 0 ]]; then
  case "$1" in
    run|start|finish|stop|pull|convert|status)
      CMD="$1"
      [[ "${CMD}" == "stop" ]] && CMD="finish"
      CMD_SET=1
      shift
      ;;
  esac
fi

POSITIONAL=()
while [[ $# -gt 0 ]]; do
  case "$1" in
    --target)
      require_arg_value "$@"
      TARGET="$2"
      shift 2
      ;;
    --name)
      require_arg_value "$@"
      MAP_NAME="$2"
      NAME_EXPLICIT=1
      shift 2
      ;;
    --mode)
      require_arg_value "$@"
      MODE="$2"
      MODE_EXPLICIT=1
      shift 2
      ;;
    --out-dir)
      require_arg_value "$@"
      OUT_DIR="$2"
      OUT_DIR_EXPLICIT=1
      shift 2
      ;;
    --remote-dir)
      require_arg_value "$@"
      REMOTE_DIR="$2"
      shift 2
      ;;
    --remote-subdir)
      require_arg_value "$@"
      REMOTE_SUBDIR="$2"
      shift 2
      ;;
    --sync)
      DO_SYNC=1
      shift
      ;;
    --build)
      DO_SYNC=1
      DO_BUILD=1
      shift
      ;;
    --with-arm)
      WITH_ARM=1
      shift
      ;;
    --no-web)
      NO_WEB=1
      shift
      ;;
    --no-rgb)
      NO_RGB=1
      shift
      ;;
    --no-pull)
      NO_PULL=1
      shift
      ;;
    --archive)
      ARCHIVE=1
      shift
      ;;
    --push)
      DO_PUSH=1
      shift
      ;;
    --pcd)
      require_arg_value "$@"
      PCD_PATH="$2"
      shift 2
      ;;
    --bin)
      require_arg_value "$@"
      BIN_PATH="$2"
      shift 2
      ;;
    --lidar-height)
      require_arg_value "$@"
      LIDAR_HEIGHT="$2"
      shift 2
      ;;
    --slice-above)
      require_arg_value "$@"
      SLICE_ABOVE="$2"
      shift 2
      ;;
    --slice-below)
      require_arg_value "$@"
      SLICE_BELOW="$2"
      shift 2
      ;;
    --resolution)
      require_arg_value "$@"
      RESOLUTION="$2"
      shift 2
      ;;
    --dry-run)
      DRY_RUN=1
      shift
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    --*)
      fail "Unknown option: $1 (see --help)"
      ;;
    *)
      POSITIONAL+=("$1")
      shift
      ;;
  esac
done

for pos in "${POSITIONAL[@]}"; do
  if [[ -z "${TARGET}" && ( "${pos}" == *"@"* || "${pos}" =~ ^[0-9]+\.[0-9]+\.[0-9]+\.[0-9]+$ ) ]]; then
    TARGET="${pos}"
  elif [[ "${NAME_EXPLICIT}" -eq 0 && -z "${MAP_NAME}" ]]; then
    MAP_NAME="${pos}"
    NAME_EXPLICIT=1
  elif [[ -z "${TARGET}" ]]; then
    TARGET="${pos}"
  else
    fail "Unexpected positional argument: ${pos}"
  fi
done

TARGET="${TARGET:-${DEFAULT_TARGET}}"
case "${MODE}" in
  olx|online) ;;
  *) fail "Invalid --mode='${MODE}' (expected 'olx' or 'online')" ;;
esac

if [[ "${MODE}" == "olx" && "${NO_RGB}" -eq 1 && "${CMD}" != "convert" ]]; then
  fail "--no-rgb cannot be used with --mode olx (.olx offline capture requires RGB + ODOM + SLAM streams). Use --mode online --no-rgb instead."
fi

if [[ "${NAME_EXPLICIT}" -eq 1 ]]; then
  validate_safe_name "--name" "${MAP_NAME}"
fi
if [[ -n "${REMOTE_SUBDIR}" ]]; then
  validate_safe_name "--remote-subdir" "${REMOTE_SUBDIR}"
fi
validate_number "--resolution" "${RESOLUTION}"
[[ -z "${LIDAR_HEIGHT}" ]] || validate_number "--lidar-height" "${LIDAR_HEIGHT}"
[[ -z "${SLICE_ABOVE}" ]] || validate_number "--slice-above" "${SLICE_ABOVE}"
[[ -z "${SLICE_BELOW}" ]] || validate_number "--slice-below" "${SLICE_BELOW}"

if [[ "${CMD}" == "convert" ]]; then
  EFF_LIDAR_HEIGHT="${LIDAR_HEIGHT:-0.545}"
  EFF_SLICE_ABOVE="${SLICE_ABOVE:-0.30}"
  EFF_SLICE_BELOW="${SLICE_BELOW:-0.20}"
  if [[ "${NAME_EXPLICIT}" -eq 0 ]]; then
    if [[ -n "${PCD_PATH}" ]]; then
      MAP_NAME="$(basename "${PCD_PATH}")"
      MAP_NAME="${MAP_NAME%.*}"
      validate_safe_name "derived map name" "${MAP_NAME}"
    else
      MAP_NAME="a2_map_$(date '+%Y%m%d_%H%M%S')"
    fi
  fi
else
  EFF_LIDAR_HEIGHT="${LIDAR_HEIGHT:-0.0}"
  EFF_SLICE_ABOVE="${SLICE_ABOVE:-0.60}"
  EFF_SLICE_BELOW="${SLICE_BELOW:-0.30}"
  if [[ -z "${MAP_NAME}" ]]; then
    MAP_NAME="a2_map_$(date '+%Y%m%d_%H%M%S')"
  fi
fi

if [[ -z "${OUT_DIR}" ]]; then
  OUT_DIR="$(dirname "${REPO_ROOT}")/a2_maps/${MAP_NAME}"
fi

case "${REMOTE_DIR}" in
  "~") REMOTE_EXPR="\$HOME" ;;
  "~/"*) REMOTE_EXPR="\$HOME/${REMOTE_DIR#\~/}" ;;
  *) REMOTE_EXPR="${REMOTE_DIR}" ;;
esac

if [[ "${TARGET}" == *"@"* ]]; then
  TARGET_HOST="${TARGET#*@}"
else
  TARGET_HOST="${TARGET}"
fi

build_ons2_mapping_args() {
  local args=(--mapping)
  [[ "${NO_WEB}" -eq 0 ]] && args+=(--with-web)
  [[ "${WITH_ARM}" -eq 1 ]] && args+=(--with-arm)
  if [[ "${MODE}" == "online" && "${NO_RGB}" -eq 1 ]]; then
    args+=(--no-rgb)
  else
    args+=(--with-rgb)
  fi
  printf '%s' "${args[*]}"
}

print_dry_run_plan() {
  local mapping_args
  mapping_args="$(build_ons2_mapping_args)"
  echo "[a2_map][DRY-RUN] command       : ${CMD}"
  echo "[a2_map][DRY-RUN] target        : ${TARGET} (${REMOTE_DIR})"
  echo "[a2_map][DRY-RUN] mode          : ${MODE}"
  echo "[a2_map][DRY-RUN] map_name      : ${MAP_NAME}"
  echo "[a2_map][DRY-RUN] local_out_dir : ${OUT_DIR}"
  case "${CMD}" in
    run|start)
      if [[ "${DO_SYNC}" -eq 1 ]]; then
        local sync_flags=""
        [[ "${DO_BUILD}" -eq 1 ]] && sync_flags=" --build"
        echo "[a2_map][DRY-RUN] sync          : bash scripts/deploy_to_a2.sh ${TARGET} ${REMOTE_DIR}${sync_flags}"
      fi
      if [[ "${MODE}" == "olx" ]]; then
        echo "[a2_map][DRY-RUN] odin_config   : custom_map_mode=1 use_host_ros_time=1 recorddata=1 sendrgb=1 sendrgbcompressed=1 senddtof=1 sendodom=1 sendcloudslam=1"
        echo "[a2_map][DRY-RUN] remote_launch : bash scripts/ons2_a2.sh ${mapping_args}"
        echo "[a2_map][DRY-RUN] pull_source   : ${TARGET}:${REMOTE_DIR}/ros2_ws/src/odin_ros_driver/recorddata/<new_dir>/"
      else
        echo "[a2_map][DRY-RUN] odin_config   : custom_map_mode=1 use_host_ros_time=1 recorddata=0 sendodom=1 sendcloudslam=1"
        echo "[a2_map][DRY-RUN] remote_launch : bash scripts/ons2_a2.sh ${mapping_args} + ros2 launch pointcloud_saver pointcloud_saver.launch.py"
        echo "[a2_map][DRY-RUN] pcd_to_pgm    : -r ${RESOLUTION} --lidar-height ${EFF_LIDAR_HEIGHT} --slice-above ${EFF_SLICE_ABOVE} --slice-below ${EFF_SLICE_BELOW}"
        echo "[a2_map][DRY-RUN] pull_source   : ${TARGET}:${REMOTE_DIR}/{customer_file/${MAP_NAME}.bin,ros2_ws/src/map_planner/maps/${MAP_NAME}.{pcd,pgm,yaml}}"
      fi
      ;;
    finish)
      echo "[a2_map][DRY-RUN] remote_stop   : flush/save (${MODE}) -> SIGINT host_sdk_sample -> scripts/ons2_a2_stop.sh -> recorddata=0"
      if [[ "${NO_PULL}" -eq 0 ]]; then
        echo "[a2_map][DRY-RUN] pull_dest     : ${OUT_DIR}"
      fi
      ;;
    pull)
      echo "[a2_map][DRY-RUN] pull_dest     : ${OUT_DIR} (subdir=${REMOTE_SUBDIR:-auto})"
      ;;
    convert)
      echo "[a2_map][DRY-RUN] pcd_input     : ${PCD_PATH:-<required>}"
      echo "[a2_map][DRY-RUN] bin_input     : ${BIN_PATH:-<none>}"
      echo "[a2_map][DRY-RUN] pcd_to_pgm    : -r ${RESOLUTION} --lidar-height ${EFF_LIDAR_HEIGHT} --slice-above ${EFF_SLICE_ABOVE} --slice-below ${EFF_SLICE_BELOW}"
      echo "[a2_map][DRY-RUN] outputs       : ${OUT_DIR}/${MAP_NAME}.{pgm,yaml}"
      if [[ "${DO_PUSH}" -eq 1 ]]; then
        echo "[a2_map][DRY-RUN] push_cmd      : bash scripts/deploy_to_a2.sh ${TARGET} ${REMOTE_DIR} --skip-code --push-map ${OUT_DIR}/${MAP_NAME} --map-name ${MAP_NAME}"
      fi
      ;;
    status)
      echo "[a2_map][DRY-RUN] remote_check  : inspect tmux session ons2_a2, web :${WEB_PORT}, recorddata/, map/, logs/.a2_map_state.env"
      ;;
  esac
}

if [[ "${DRY_RUN}" -eq 1 ]]; then
  if [[ "${CMD}" == "convert" && -z "${PCD_PATH}" ]]; then
    fail "convert requires --pcd <path.pcd>"
  fi
  print_dry_run_plan
  exit 0
fi

REMOTE_DOCKER_PREFIX=""
resolve_remote_docker() {
  if [[ -n "${REMOTE_DOCKER_PREFIX}" ]]; then
    return 0
  fi
  local status
  status="$(ssh "${TARGET}" "
    if ! command -v docker >/dev/null 2>&1 || ! docker compose version >/dev/null 2>&1; then
      echo 'MISSING'
    elif docker info >/dev/null 2>&1; then
      echo 'DIRECT'
    elif sg docker -c 'docker info' >/dev/null 2>&1; then
      echo 'SG'
    else
      echo 'DENIED'
    fi
  ")"
  case "${status}" in
    DIRECT) REMOTE_DOCKER_PREFIX="" ;;
    SG) REMOTE_DOCKER_PREFIX="sg docker -c" ;;
    MISSING) fail "Docker / Compose v2 not found on ${TARGET}. Run deploy_to_a2.sh --setup-host first." ;;
    *) fail "Cannot access Docker daemon on ${TARGET}. Check docker group permissions." ;;
  esac
}

run_remote_docker_cmd() {
  local inner_cmd="$1"
  resolve_remote_docker
  if [[ -n "${REMOTE_DOCKER_PREFIX}" ]]; then
    local escaped
    printf -v escaped '%q' "${inner_cmd}"
    ssh "${TARGET}" "sg docker -c ${escaped}"
  else
    ssh "${TARGET}" "${inner_cmd}"
  fi
}

ensure_remote_container_up() {
  local state arch_env
  state="$(run_remote_docker_cmd "docker inspect -f '{{.State.Status}}' ${CONTAINER} 2>/dev/null || true")"
  if [[ "${state}" == "running" ]]; then
    return 0
  fi
  arch_env="A2_IMAGE_ARCH=$(ssh "${TARGET}" "uname -m | sed -e 's/^aarch64$/arm64/' -e 's/^x86_64$/amd64/'")"
  log "Starting container ${CONTAINER} on ${TARGET} (${arch_env})..."
  run_remote_docker_cmd "cd \"${REMOTE_EXPR}\" && ${arch_env} docker compose -f docker/a2/docker-compose.a2.yml up -d --no-build"
}

run_remote_in_container() {
  local script="$1"
  local escaped
  printf -v escaped '%q' "${script}"
  run_remote_docker_cmd "docker exec ${CONTAINER} bash -lc ${escaped}"
}

load_remote_state_if_needed() {
  local state_raw
  state_raw="$(ssh "${TARGET}" "cat \"${REMOTE_EXPR}/logs/.a2_map_state.env\" 2>/dev/null || true")"
  [[ -n "${state_raw}" ]] || return 0

  local k v
  while IFS='=' read -r k v; do
    case "${k}" in
      STATE_MAP_NAME)
        if [[ "${NAME_EXPLICIT}" -eq 0 && -n "${v}" ]]; then
          validate_safe_name "remote STATE_MAP_NAME" "${v}"
          MAP_NAME="${v}"
          if [[ "${OUT_DIR_EXPLICIT}" -eq 0 ]]; then
            OUT_DIR="$(dirname "${REPO_ROOT}")/a2_maps/${MAP_NAME}"
          fi
        fi
        ;;
      STATE_MODE)
        if [[ "${MODE_EXPLICIT}" -eq 0 && ( "${v}" == "olx" || "${v}" == "online" ) ]]; then
          MODE="${v}"
        fi
        ;;
      STATE_OLX_DIR)
        if [[ -z "${REMOTE_SUBDIR}" && "${MODE}" == "olx" && -n "${v}" ]]; then
          validate_safe_name "remote STATE_OLX_DIR" "${v}"
          REMOTE_SUBDIR="${v}"
        fi
        ;;
    esac
  done <<< "${state_raw}"
}

set_remote_odin_config() {
  local rec_val="$1" rgb_val="$2"
  local script
  script="$(cat <<EOF
set -euo pipefail
src_cfg="${CONTAINER_REPO}/ros2_ws/src/odin_ros_driver/config/control_command.yaml"
inst_cfg="${CONTAINER_REPO}/ros2_ws/install/odin_ros_driver/share/odin_ros_driver/config/control_command.yaml"
[[ -f "\${src_cfg}" ]] || { echo "Missing \${src_cfg}" >&2; exit 1; }
[[ -f "\${src_cfg}.orig" ]] || cp "\${src_cfg}" "\${src_cfg}.orig"

set_kv() {
  local file="\$1" key="\$2" val="\$3"
  if grep -Eq "^[[:space:]]*\${key}:" "\${file}"; then
    sed -i -E "s|^([[:space:]]*\${key}:)[[:space:]]*[^#[:space:]]+(.*)|\1 \${val}\2|" "\${file}"
  else
    sed -i -E "/^register_keys:/a\\  \${key}: \${val}" "\${file}"
  fi
}

for target in "\${src_cfg}" "\${inst_cfg}"; do
  if [[ -e "\${target}" && ! -L "\${target}" ]]; then
    set_kv "\${target}" custom_map_mode 1
    set_kv "\${target}" use_host_ros_time 1
    set_kv "\${target}" recorddata "${rec_val}"
    set_kv "\${target}" sendodom 1
    set_kv "\${target}" sendcloudslam 1
    set_kv "\${target}" sendimu 1
    set_kv "\${target}" send_odom_baselink_tf 1
    set_kv "\${target}" sendrgbcompressed "${rgb_val}"
    set_kv "\${target}" sendrgb "${rgb_val}"
    set_kv "\${target}" senddtof "${rgb_val}"
  fi
done
EOF
)"
  run_remote_in_container "${script}"
}

reset_remote_recorddata_flag() {
  local script
  script="$(cat <<EOF
set -euo pipefail
src_cfg="${CONTAINER_REPO}/ros2_ws/src/odin_ros_driver/config/control_command.yaml"
inst_cfg="${CONTAINER_REPO}/ros2_ws/install/odin_ros_driver/share/odin_ros_driver/config/control_command.yaml"
for target in "\${src_cfg}" "\${inst_cfg}"; do
  if [[ -e "\${target}" && ! -L "\${target}" ]] && grep -Eq '^[[:space:]]*recorddata:' "\${target}"; then
    sed -i -E 's|^([[:space:]]*recorddata:)[[:space:]]*[^#[:space:]]+(.*)|\1 0\2|' "\${target}"
  fi
done
EOF
)"
  run_remote_in_container "${script}"
}

cmd_start() {
  if [[ "${DO_SYNC}" -eq 1 ]]; then
    local sync_args=("${TARGET}" "${REMOTE_DIR}")
    [[ "${DO_BUILD}" -eq 1 ]] && sync_args+=(--build)
    log "Syncing Odin-Nav-Stack2 to ${TARGET} before mapping..."
    bash "${SCRIPT_DIR}/deploy_to_a2.sh" "${sync_args[@]}"
  fi

  ensure_remote_container_up

  local existing
  existing="$(run_remote_in_container "tmux has-session -t ons2_a2 2>/dev/null && echo YES || echo NO")"
  if [[ "${existing}" == "YES" ]]; then
    fail "tmux session 'ons2_a2' is already running on ${TARGET}. Run '$0 finish ${TARGET}' first (or stop it via scripts/ons2_a2_stop.sh)."
  fi

  if [[ "${MODE}" == "online" ]]; then
    log "Checking pointcloud_saver package inside ${CONTAINER}..."
    run_remote_in_container "
      set -eo pipefail
      source /opt/ros/jazzy/setup.bash
      source ${CONTAINER_REPO}/ros2_ws/install/setup.bash
      if ! ros2 pkg prefix pointcloud_saver >/dev/null 2>&1; then
        echo '[a2_map] Building pointcloud_saver once in ${CONTAINER}...'
        cd ${CONTAINER_REPO}/ros2_ws
        colcon build --symlink-install --packages-select pointcloud_saver --cmake-args -DBUILD_SYSTEM=ROS2
      fi
    "
  fi

  local rec_val=1 rgb_val=1
  if [[ "${MODE}" == "online" ]]; then
    rec_val=0
    [[ "${NO_RGB}" -eq 1 ]] && rgb_val=0
  fi

  log "Configuring ODIN1 control_command.yaml (mode=${MODE}, recorddata=${rec_val}, rgb=${rgb_val})..."
  set_remote_odin_config "${rec_val}" "${rgb_val}"

  # Snapshot existing recorddata / map folders and write state file under shared logs/
  ssh "${TARGET}" "
    set -euo pipefail
    mkdir -p \"${REMOTE_EXPR}/logs\" \"${REMOTE_EXPR}/customer_file\" \
             \"${REMOTE_EXPR}/ros2_ws/src/map_planner/maps\" \
             \"${REMOTE_EXPR}/ros2_ws/src/odin_ros_driver/recorddata\" \
             \"${REMOTE_EXPR}/ros2_ws/src/odin_ros_driver/map\"
    before_rec=\$(ls -1 \"${REMOTE_EXPR}/ros2_ws/src/odin_ros_driver/recorddata\" 2>/dev/null | paste -sd ',' - || true)
    before_map=\$(ls -1 \"${REMOTE_EXPR}/ros2_ws/src/odin_ros_driver/map\" 2>/dev/null | paste -sd ',' - || true)
    cat > \"${REMOTE_EXPR}/logs/.a2_map_state.env\" <<STATE
STATE_MAP_NAME=${MAP_NAME}
STATE_MODE=${MODE}
STATE_STARTED_AT=$(date '+%Y-%m-%dT%H:%M:%S')
STATE_BEFORE_RECORDDATA=\${before_rec}
STATE_BEFORE_MAPS=\${before_map}
STATE_OLX_DIR=
STATE_FINISHED=0
STATE
  "

  local mapping_args
  mapping_args="$(build_ons2_mapping_args)"
  log "Launching ODIN1 mapping stack in ${CONTAINER} (scripts/ons2_a2.sh ${mapping_args})..."
  run_remote_in_container "
    set -eo pipefail
    cd ${CONTAINER_REPO}
    bash scripts/ons2_a2.sh ${mapping_args}
  "

  log "Waiting up to 45s for ODIN1 driver readiness in ${CONTAINER}..."
  local ready_out
  if ! ready_out="$(run_remote_in_container "
    set -euo pipefail
    for _ in \$(seq 1 45); do
      if ! pgrep -f '[h]ost_sdk_sample|[o]din_ros_driver' >/dev/null 2>&1; then
        echo 'ODIN_EXITED'
        exit 2
      fi
      pane=\$(tmux capture-pane -t ons2_a2:odin -p -S - 2>/dev/null || true)
      if echo \"\${pane}\" | grep -Eq 'Device ready|streams activated'; then
        echo 'ODIN_READY'
        exit 0
      fi
      sleep 1
    done
    echo 'ODIN_TIMEOUT'
    exit 3
  ")"; then
    warn "ODIN1 readiness check returned: ${ready_out:-failed}"
    run_remote_in_container "tail -n 25 \"\${HOME}/a2_logs/odin.log\" 2>/dev/null || tmux capture-pane -t ons2_a2:odin -p -S -25 2>/dev/null || true" >&2 || true
    graceful_stop_odin_and_stack || true
    fail "ODIN1 failed to become ready. Check USB 3.0 connection (lsusb / lsusb -t) on ${TARGET}."
  fi

  if [[ "${MODE}" == "olx" ]]; then
    local new_olx=""
    new_olx="$(ssh "${TARGET}" "
      before_csv=''
      if [[ -f \"${REMOTE_EXPR}/logs/.a2_map_state.env\" ]]; then
        before_csv=\$(grep '^STATE_BEFORE_RECORDDATA=' \"${REMOTE_EXPR}/logs/.a2_map_state.env\" | cut -d= -f2- || true)
      fi
      for _ in \$(seq 1 15); do
        for d in \$(ls -1t \"${REMOTE_EXPR}/ros2_ws/src/odin_ros_driver/recorddata\" 2>/dev/null || true); do
          case \",\${before_csv},\" in
            *\",\${d},\"*) ;;
            *) echo \"\${d}\"; exit 0 ;;
          esac
        done
        sleep 1
      done
    ")"
    if [[ -n "${new_olx}" ]]; then
      ssh "${TARGET}" "sed -i 's|^STATE_OLX_DIR=.*|STATE_OLX_DIR=${new_olx}|' \"${REMOTE_EXPR}/logs/.a2_map_state.env\""
      log "[OK] ODIN1 .olx offline recording started -> ros2_ws/src/odin_ros_driver/recorddata/${new_olx}/"
    else
      warn "ODIN1 is ready, but no new recorddata/<timestamp> directory was detected within 15s (verify recorddata=1 in odin.log)."
    fi
  else
    log "Launching pointcloud_saver in tmux window 'pcd_saver' and starting point-cloud accumulation..."
    run_remote_in_container "
      set -eo pipefail
      source /opt/ros/jazzy/setup.bash
      source ${CONTAINER_REPO}/ros2_ws/install/setup.bash
      export ROS_DOMAIN_ID=\${ROS_DOMAIN_ID:-98} RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
      unset CYCLONEDDS_URI || true
      export PYTHONPATH=${CONTAINER_REPO}/scripts/lib:${CONTAINER_REPO}/NeuPAN:${CONTAINER_REPO}:\${PYTHONPATH:-}
      mkdir -p \"\${HOME}/a2_logs\"
      tmux new-window -t ons2_a2 -n pcd_saver 'bash --norc'
      tmux send-keys -t ons2_a2:pcd_saver \"source /opt/ros/jazzy/setup.bash && source ${CONTAINER_REPO}/ros2_ws/install/setup.bash && export ROS_DOMAIN_ID=\${ROS_DOMAIN_ID:-98} RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST && unset CYCLONEDDS_URI && ros2 launch pointcloud_saver pointcloud_saver.launch.py save_dir:=${CONTAINER_REPO}/ros2_ws/src/map_planner/maps 2>&1 | tee \${HOME}/a2_logs/pcd_saver.log\" C-m
      for _ in \$(seq 1 25); do
        if ros2 service list 2>/dev/null | grep -qx '/pointcloud_saver/start_recording'; then
          break
        fi
        sleep 1
      done
      ros2 service list 2>/dev/null | grep -qx '/pointcloud_saver/start_recording' || { echo 'pointcloud_saver service timeout' >&2; exit 1; }
      timeout 20s ros2 service call /pointcloud_saver/start_recording std_srvs/srv/Trigger '{}'
    "
    log "[OK] Online pointcloud_saver recording started."
  fi

  if [[ "${NO_WEB}" -eq 0 ]]; then
    run_remote_in_container "
      for _ in \$(seq 1 20); do
        if (exec 3<>\"/dev/tcp/127.0.0.1/${WEB_PORT}\") >/dev/null 2>&1; then
          exit 0
        fi
        sleep 1
      done
      echo '[a2_map][WARN] Web console did not bind :${WEB_PORT} within 20s' >&2
    " || true
    log "[OK] Web console ready: http://${TARGET_HOST}:${WEB_PORT}"
    log "     (stand_on_start=false: use the physical remote to stand the dog up before W/A/S/D/Q/E teleop)"
  fi
}

graceful_stop_odin_and_stack() {
  log "Gracefully stopping ODIN1 (SIGINT so .olx & cam_in_ex.txt flush cleanly)..."
  run_remote_in_container "
    set -euo pipefail
    pkill -INT -f '[p]ointcloud_saver_node' 2>/dev/null || true
    pkill -INT -f '[h]ost_sdk_sample' 2>/dev/null || true
    for _ in \$(seq 1 15); do
      if ! pgrep -f '[h]ost_sdk_sample' >/dev/null 2>&1; then
        break
      fi
      sleep 1
    done
    cd ${CONTAINER_REPO}
    bash scripts/ons2_a2_stop.sh
  "
  log "Resetting recorddata: 0 in control_command.yaml..."
  reset_remote_recorddata_flag
}

save_online_artifacts_before_stop() {
  log "Stopping pointcloud_saver accumulation & exporting ${MAP_NAME}.pcd..."
  run_remote_in_container "
    set -eo pipefail
    source /opt/ros/jazzy/setup.bash
    source ${CONTAINER_REPO}/ros2_ws/install/setup.bash
    export ROS_DOMAIN_ID=\${ROS_DOMAIN_ID:-98} RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
    unset CYCLONEDDS_URI || true
    timeout 20s ros2 service call /pointcloud_saver/stop_recording std_srvs/srv/Trigger '{}'
    timeout 120s ros2 service call /pointcloud_saver/save_map pointcloud_saver/srv/SaveMap \"{filename: '${MAP_NAME}', voxel_size: 0.05, apply_statistical_filter: true}\"
    pcd_file=\"${CONTAINER_REPO}/ros2_ws/src/map_planner/maps/${MAP_NAME}.pcd\"
    test -s \"\${pcd_file}\" || { echo \"Saved PCD missing/empty: \${pcd_file}\" >&2; exit 1; }
    echo \"[a2_map] Saved PCD: \${pcd_file}\"
  "

  log "Triggering ODIN1 relocalization map export (/odin1/save_map -> .bin, waiting up to 130s)..."
  run_remote_in_container "
    set -eo pipefail
    source /opt/ros/jazzy/setup.bash
    source ${CONTAINER_REPO}/ros2_ws/install/setup.bash
    export ROS_DOMAIN_ID=\${ROS_DOMAIN_ID:-98} RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
    unset CYCLONEDDS_URI || true
    odin_log=\"\${HOME}/a2_logs/odin.log\"
    start_line=0
    [[ -f \"\${odin_log}\" ]] && start_line=\$(wc -l < \"\${odin_log}\")
    timeout 20s ros2 service call /odin1/save_map odin_ros_driver/srv/SaveMap '{value: 1}'
    bin_path=''
    for _ in \$(seq 1 130); do
      tail_out=\$(tail -n +\$((start_line + 1)) \"\${odin_log}\" 2>/dev/null || true)
      if echo \"\${tail_out}\" | grep -q 'Map transfer completed: '; then
        bin_path=\$(echo \"\${tail_out}\" | sed -n 's/.*Map transfer completed:[[:space:]]*//p' | tail -n1 | tr -d '\\r')
        break
      fi
      if echo \"\${tail_out}\" | grep -Eq 'Map transfer (failed|skipped)'; then
        echo \"\${tail_out}\" | grep -E 'Map transfer (failed|skipped)' >&2
        exit 1
      fi
      sleep 1
    done
    if [[ -z \"\${bin_path}\" || ! -s \"\${bin_path}\" ]]; then
      echo 'Timed out waiting for ODIN1 .bin map transfer completion' >&2
      exit 1
    fi
    mkdir -p ${CONTAINER_REPO}/customer_file
    cp -f \"\${bin_path}\" \"${CONTAINER_REPO}/customer_file/${MAP_NAME}.bin\"
    echo \"[a2_map] Relocalization .bin ready: ${CONTAINER_REPO}/customer_file/${MAP_NAME}.bin (from \${bin_path})\"
  "

  log "Converting ${MAP_NAME}.pcd -> ${MAP_NAME}.{pgm,yaml} on PC3 (lidar-height=${EFF_LIDAR_HEIGHT}, slice=[-${EFF_SLICE_BELOW}, +${EFF_SLICE_ABOVE}])..."
  run_remote_in_container "
    set -euo pipefail
    cd ${CONTAINER_REPO}
    python3 scripts/map_processing/pcd_to_pgm.py \
      \"ros2_ws/src/map_planner/maps/${MAP_NAME}.pcd\" \
      -o \"ros2_ws/src/map_planner/maps/${MAP_NAME}\" \
      -r ${RESOLUTION} \
      --lidar-height ${EFF_LIDAR_HEIGHT} \
      --slice-above ${EFF_SLICE_ABOVE} \
      --slice-below ${EFF_SLICE_BELOW}
  "
}

cmd_pull() {
  load_remote_state_if_needed
  if [[ "${MODE}" == "olx" ]]; then
    local target_subdir="${REMOTE_SUBDIR}"
    if [[ -z "${target_subdir}" ]]; then
      target_subdir="$(ssh "${TARGET}" "ls -1t \"${REMOTE_EXPR}/ros2_ws/src/odin_ros_driver/recorddata\" 2>/dev/null | head -n1 || true")"
    fi
    [[ -n "${target_subdir}" ]] || fail "No recorddata/<timestamp> directory found on ${TARGET}."
    validate_safe_name "recorddata subdir" "${target_subdir}"

    mkdir -p "${OUT_DIR}/recorddata"
    log "Pulling .olx mapping project ${TARGET}:${REMOTE_DIR}/ros2_ws/src/odin_ros_driver/recorddata/${target_subdir}/ -> ${OUT_DIR}/recorddata/${target_subdir}/"
    rsync -avz --partial --progress \
      "${TARGET}:${REMOTE_DIR}/ros2_ws/src/odin_ros_driver/recorddata/${target_subdir}/" \
      "${OUT_DIR}/recorddata/${target_subdir}/"

    local file_count dir_size
    file_count="$(find "${OUT_DIR}/recorddata/${target_subdir}" -type f | wc -l | tr -d ' ')"
    dir_size="$(du -sh "${OUT_DIR}/recorddata/${target_subdir}" | awk '{print $1}')"
    [[ "${file_count}" -gt 0 ]] || fail "Pulled directory is empty: ${OUT_DIR}/recorddata/${target_subdir}"
    log "[OK] Pulled ${file_count} files (${dir_size}) -> ${OUT_DIR}/recorddata/${target_subdir}"

    if [[ "${ARCHIVE}" -eq 1 ]]; then
      local tgz="${OUT_DIR}/${MAP_NAME}_olx_${target_subdir}.tar.gz"
      tar -C "${OUT_DIR}/recorddata" -czf "${tgz}" "${target_subdir}"
      log "[OK] Packed archive: ${tgz}"
    fi

    echo ""
    echo "[a2_map] === 下一步（XAI / MindCloud Studio 离线建图）==="
    echo "  1. 将目录 ${OUT_DIR}/recorddata/${target_subdir}/ 拖入 XAI 平台（https://mindcloudx.ai/）或 MindCloud Studio 生成并下载 <地图名>.pcd 与 <地图名>.bin；"
    echo "  2. 下载完成后执行一键转栅格并回传机器狗："
    echo "     ./scripts/a2_map.sh convert --pcd <下载的.pcd路径> --bin <下载的.bin路径> --name ${MAP_NAME} --target ${TARGET} --push"
  else
    mkdir -p "${OUT_DIR}"
    local pulled=0
    local rel_files=(
      "customer_file/${MAP_NAME}.bin"
      "ros2_ws/src/map_planner/maps/${MAP_NAME}.pcd"
      "ros2_ws/src/map_planner/maps/${MAP_NAME}.pgm"
      "ros2_ws/src/map_planner/maps/${MAP_NAME}.yaml"
    )
    local rel_rf base_rf local_dest
    for rel_rf in "${rel_files[@]}"; do
      base_rf="$(basename "${rel_rf}")"
      if ssh "${TARGET}" "test -s \"${REMOTE_EXPR}/${rel_rf}\""; then
        local_dest="${OUT_DIR}/${base_rf}"
        log "Pulling ${TARGET}:${REMOTE_DIR}/${rel_rf} -> ${local_dest}"
        rsync -avz --partial --progress "${TARGET}:${REMOTE_DIR}/${rel_rf}" "${local_dest}"
        pulled=$((pulled + 1))
      else
        warn "Remote file missing or empty (skipped): ${REMOTE_DIR}/${rel_rf}"
      fi
    done
    [[ "${pulled}" -gt 0 ]] || fail "No online map artifacts found on ${TARGET} for name '${MAP_NAME}'."
    log "[OK] Pulled ${pulled} online map artifact(s) into ${OUT_DIR}/"

    if [[ "${ARCHIVE}" -eq 1 ]]; then
      local bundle="${OUT_DIR}/${MAP_NAME}_online_maps.tar.gz"
      local bundle_files=() ext
      for ext in bin pcd pgm yaml; do
        [[ -f "${OUT_DIR}/${MAP_NAME}.${ext}" ]] && bundle_files+=("${MAP_NAME}.${ext}")
      done
      tar -C "${OUT_DIR}" -czf "${bundle}" "${bundle_files[@]}"
      log "[OK] Packed archive: ${bundle}"
    fi

    echo ""
    echo "[a2_map] === 下一步 ==="
    echo "  - 如需用 GIMP 清理噪声：gimp ${OUT_DIR}/${MAP_NAME}.pgm（修好后用 ./scripts/deploy_to_a2.sh ${TARGET} --skip-code --push-map ${OUT_DIR}/${MAP_NAME} 覆写）"
    echo "  - 已同步在 ${TARGET} 落位三件套，可直接启动自主巡检："
    echo "    ssh ${TARGET} 'docker exec -d ${CONTAINER} bash -lc \"cd ${CONTAINER_REPO} && bash scripts/ons2_a2.sh --map=${MAP_NAME} --no-rgb --with-web\"'"
  fi
}

cmd_finish() {
  load_remote_state_if_needed
  ensure_remote_container_up

  local running_odin
  running_odin="$(run_remote_in_container "pgrep -f '[h]ost_sdk_sample|[o]din_ros_driver' >/dev/null 2>&1 && echo YES || echo NO")"
  if [[ "${MODE}" == "online" ]]; then
    if [[ "${running_odin}" == "YES" ]]; then
      save_online_artifacts_before_stop
    else
      warn "ODIN1 is no longer running on ${TARGET}; skipping online service save and attempting stack cleanup + pull."
    fi
  fi

  graceful_stop_odin_and_stack
  ssh "${TARGET}" "
    if [[ -f \"${REMOTE_EXPR}/logs/.a2_map_state.env\" ]]; then
      sed -i 's|^STATE_FINISHED=.*|STATE_FINISHED=1|' \"${REMOTE_EXPR}/logs/.a2_map_state.env\"
    fi
  "
  if [[ "${NO_PULL}" -eq 0 ]]; then
    cmd_pull
  else
    log "[OK] Remote mapping stopped cleanly (--no-pull)."
  fi
}

cmd_convert() {
  [[ -n "${PCD_PATH}" ]] || fail "convert requires --pcd <path.pcd>"
  [[ -f "${PCD_PATH}" ]] || fail "PCD file not found: ${PCD_PATH}"
  [[ -f "${PCD_TO_PGM}" ]] || fail "pcd_to_pgm.py not found: ${PCD_TO_PGM}"

  mkdir -p "${OUT_DIR}"
  log "Converting ${PCD_PATH} -> ${OUT_DIR}/${MAP_NAME}.{pgm,yaml} (lidar-height=${EFF_LIDAR_HEIGHT}, slice=[-${EFF_SLICE_BELOW}, +${EFF_SLICE_ABOVE}], res=${RESOLUTION})..."
  python3 "${PCD_TO_PGM}" "${PCD_PATH}" \
    -o "${OUT_DIR}/${MAP_NAME}" \
    -r "${RESOLUTION}" \
    --lidar-height "${EFF_LIDAR_HEIGHT}" \
    --slice-above "${EFF_SLICE_ABOVE}" \
    --slice-below "${EFF_SLICE_BELOW}"

  if [[ -n "${BIN_PATH}" ]]; then
    [[ -f "${BIN_PATH}" ]] || fail "BIN relocalization map not found: ${BIN_PATH}"
    local dest_bin="${OUT_DIR}/${MAP_NAME}.bin"
    local src_abs dst_abs
    src_abs="$(cd "$(dirname "${BIN_PATH}")" && pwd)/$(basename "${BIN_PATH}")"
    dst_abs="$(cd "${OUT_DIR}" && pwd)/${MAP_NAME}.bin"
    if [[ "${src_abs}" != "${dst_abs}" ]]; then
      cp -f "${BIN_PATH}" "${dest_bin}"
      log "[OK] Copied relocalization map -> ${dest_bin}"
    fi
  fi

  log "[OK] Map artifacts ready under ${OUT_DIR}/"
  if [[ "${DO_PUSH}" -eq 1 ]]; then
    if [[ ! -f "${OUT_DIR}/${MAP_NAME}.bin" ]]; then
      fail "--push requires ${OUT_DIR}/${MAP_NAME}.bin (pass --bin <path.bin> or place it next to .pgm/.yaml)."
    fi
    log "Pushing map triad ${OUT_DIR}/${MAP_NAME}.{bin,yaml,pgm} -> ${TARGET}..."
    bash "${SCRIPT_DIR}/deploy_to_a2.sh" "${TARGET}" "${REMOTE_DIR}" \
      --skip-code --push-map "${OUT_DIR}/${MAP_NAME}" --map-name "${MAP_NAME}"
  fi
}

cmd_status() {
  echo "[a2_map] Target: ${TARGET} (${REMOTE_DIR})"
  ssh "${TARGET}" "
    echo '--- Mapping State (.a2_map_state.env) ---'
    cat \"${REMOTE_EXPR}/logs/.a2_map_state.env\" 2>/dev/null || echo '(none)'
    echo '--- ODIN1 recorddata/ (newest first) ---'
    ls -lht \"${REMOTE_EXPR}/ros2_ws/src/odin_ros_driver/recorddata\" 2>/dev/null | head -n 10 || echo '(none)'
    echo '--- customer_file/*.bin ---'
    ls -lht \"${REMOTE_EXPR}/customer_file\"/*.bin 2>/dev/null | head -n 10 || echo '(none)'
    echo '--- map_planner/maps/ ---'
    ls -lht \"${REMOTE_EXPR}/ros2_ws/src/map_planner/maps\" 2>/dev/null | head -n 12 || echo '(none)'
  "
  echo '--- Container tmux & ports ---'
  local cstate
  cstate="$(run_remote_docker_cmd "docker inspect -f '{{.State.Status}}' ${CONTAINER} 2>/dev/null || echo 'not_found'" 2>/dev/null || echo 'unreachable')"
  if [[ "${cstate}" != "running" ]]; then
    echo "  container ${CONTAINER}: ${cstate}"
    return 0
  fi
  run_remote_in_container "
    if tmux has-session -t ons2_a2 2>/dev/null; then
      tmux list-windows -t ons2_a2 -F '  window: #{window_name}'
    else
      echo '  tmux session ons2_a2: not running'
    fi
    if (exec 3<>\"/dev/tcp/127.0.0.1/${WEB_PORT}\") >/dev/null 2>&1; then
      echo '  web_console :${WEB_PORT}: listening'
    else
      echo '  web_console :${WEB_PORT}: not listening'
    fi
  " || true
}

cmd_run() {
  cmd_start
  trap 'echo ""; warn "本地交互已中断，远端采集仍在后台运行。请稍后执行: $0 finish ${TARGET} --name ${MAP_NAME} --mode ${MODE}"; exit 130' INT TERM
  echo ""
  echo "=================================================================="
  echo "  ODIN1 建图采集中（mode=${MODE}, name=${MAP_NAME}）"
  if [[ "${NO_WEB}" -eq 0 ]]; then
    echo "  Web 控制台：http://${TARGET_HOST}:${WEB_PORT}"
  fi
  echo "  请先用物理遥控器让机器狗站立，遥控走完待建图区域并尽量闭环。"
  echo "  走完停稳后，回到此处按 [Enter] 自动保存、停机并回传数据..."
  echo "=================================================================="
  read -r _ || true
  trap - INT TERM
  cmd_finish
}

case "${CMD}" in
  run) cmd_run ;;
  start) cmd_start ;;
  finish) cmd_finish ;;
  pull) cmd_pull ;;
  convert) cmd_convert ;;
  status) cmd_status ;;
esac
