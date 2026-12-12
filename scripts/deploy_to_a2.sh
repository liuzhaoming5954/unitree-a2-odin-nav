#!/usr/bin/env bash
# Sync Odin-Nav-Stack2 from the local dev host to Unitree A2 PC3 via rsync.
# Protects PC3-exclusive calibration, maps, rosbags, and build artifacts.

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

DEFAULT_TARGET="unitree@192.168.1.4"
DEFAULT_REMOTE_DIR="~/Odin-Nav-Stack2"
SDK_REPO="$(cd "${REPO_ROOT}/.." && pwd)/unitree_sdk2"
DRY_RUN=0
TRIGGER_BUILD=0
BUILD_ALL=0
SETUP_HOST=0
SETUP_CAN=0
BOOTSTRAP=0
INIT_CALIB=0
SKIP_CODE=0
SKIP_VERIFY=0
SIM_MODE="OFF"
SYNC_SDK=1
BASE_IMAGE=""
PUSH_MAP_PREFIX=""
PUSH_MAP_NAME=""

usage() {
  cat <<EOF
Usage: $0 [user@host] [remote_dir] [options]

Deploy Odin-Nav-Stack2 (and sibling ../unitree_sdk2) to a Unitree A2 PC3 host
without overwriting field calibration, maps, rosbags, or build artifacts.

Defaults:
  user@host  : unitree@192.168.1.4
  remote_dir : ~/Odin-Nav-Stack2

Options:
  --dry-run             Preview rsync transfers without writing to PC3
  --setup-host          Provision host Docker, Compose v2, and Odin USB udev/power rules (uses ssh -t)
  --with-can            Also install/reload PiPER gs_usb CAN driver & 99-piper-can.rules on host (uses ssh -t)
  --bootstrap           First-time setup: init dirs/calib, build/start ons2_a2_runtime, full build & verify
  --base-image IMAGE    Override A2_BASE_IMAGE during --bootstrap container build
  --init-calib          Create robots/a2/robot_calibration.yaml from .example if absent (never overwrites)
  --build               Incrementally build nav_interfaces, a2_cmd_vel_bridge, inspection_hook, piper_msgs, piper, a2_arm_bridge
  --build-all           Build the full ROS 2 workspace (excluding sw01_ros_control) with -DBUILD_SYSTEM=ROS2
  --push-map PREFIX     Push map set PREFIX.{bin,yaml,pgm} to customer_file/ and map_planner/maps/
  --map-name NAME       Destination map basename for --push-map (default: basename of PREFIX)
  --sim                 Build with -DSIMULATION_MODE=ON when building in PC3 container
  --no-sync-sdk         Skip syncing sibling ../unitree_sdk2 source tree to PC3
  --skip-code           Skip code rsync (useful with --push-map or --bootstrap)
  --skip-verify         Skip post-build self-check inside ons2_a2_runtime
  -h, --help            Show this help message and exit
EOF
}

require_arg_value() {
  if [[ $# -lt 2 || -z "$2" ]]; then
    echo "Option $1 requires a value" >&2
    exit 1
  fi
}

POSITIONAL=()
while [[ $# -gt 0 ]]; do
  case "$1" in
    --dry-run)
      DRY_RUN=1
      shift
      ;;
    --setup-host)
      SETUP_HOST=1
      shift
      ;;
    --with-can)
      SETUP_CAN=1
      shift
      ;;
    --bootstrap)
      BOOTSTRAP=1
      INIT_CALIB=1
      TRIGGER_BUILD=1
      BUILD_ALL=1
      shift
      ;;
    --base-image)
      require_arg_value "$@"
      BASE_IMAGE="$2"
      shift 2
      ;;
    --init-calib)
      INIT_CALIB=1
      shift
      ;;
    --build)
      TRIGGER_BUILD=1
      shift
      ;;
    --build-all)
      TRIGGER_BUILD=1
      BUILD_ALL=1
      shift
      ;;
    --push-map)
      require_arg_value "$@"
      PUSH_MAP_PREFIX="$2"
      shift 2
      ;;
    --map-name)
      require_arg_value "$@"
      PUSH_MAP_NAME="$2"
      shift 2
      ;;
    --sim)
      SIM_MODE="ON"
      shift
      ;;
    --no-sync-sdk)
      SYNC_SDK=0
      shift
      ;;
    --skip-code)
      SKIP_CODE=1
      shift
      ;;
    --skip-verify)
      SKIP_VERIFY=1
      shift
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    --*)
      echo "Unknown option: $1" >&2
      usage
      exit 1
      ;;
    *)
      POSITIONAL+=("$1")
      shift
      ;;
  esac
done

TARGET="${POSITIONAL[0]:-${DEFAULT_TARGET}}"
REMOTE_DIR="${POSITIONAL[1]:-${DEFAULT_REMOTE_DIR}}"

case "${REMOTE_DIR}" in
  "~")
    REMOTE_EXPR="\$HOME"
    ;;
  "~/"*)
    REMOTE_EXPR="\$HOME/${REMOTE_DIR#\~/}"
    ;;
  *)
    REMOTE_EXPR="${REMOTE_DIR}"
    ;;
esac

RSYNC_ARGS=(
  -avz
  --delete
  --exclude='.git/'
  --exclude='__pycache__/'
  --exclude='*.pyc'
  --exclude='.pytest_cache/'
  --exclude='ros2_ws/build/'
  --exclude='ros2_ws/install/'
  --exclude='ros2_ws/log/'
  --exclude='ros_ws/build/'
  --exclude='ros_ws/devel/'
  --exclude='robots/a2/robot_calibration.yaml'
  --exclude='robots/a2/.robot_effective.yaml'
  --exclude='robots/a2/arm_presets.yaml'
  --exclude='robots/a2/.arm_presets.*.tmp'
  --exclude='*.bag'
  --exclude='*.mcap'
  --exclude='*.bin'
  --exclude='*.pgm'
  --exclude='*.pcd'
  --exclude='customer_file/'
  --exclude='maps/'
  --exclude='bags/'
  --exclude='logs/'
  --exclude='go2_logs/'
  --exclude='a2_logs/'
  --exclude='ros2_ws/src/odin_ros_driver/log/'
  --exclude='ros2_ws/src/odin_ros_driver/map/'
  --exclude='ros2_ws/src/odin_ros_driver/recorddata/'
  --exclude='ros2_ws/src/odin_ros_driver/config/calib.yaml'
  --exclude='ros2_ws/src/odin_ros_driver/config/control_command.yaml.orig'
  --exclude='ros2_ws/src/map_planner/maps/*.pgm'
  --exclude='ros2_ws/src/map_planner/maps/*.yaml'
)

if [[ "${DRY_RUN}" -eq 1 ]]; then
  RSYNC_ARGS+=(--dry-run)
fi

if [[ "${SKIP_CODE}" -eq 0 ]]; then
  if [[ "${DRY_RUN}" -eq 0 ]]; then
    ssh "${TARGET}" "mkdir -p \"${REMOTE_EXPR}\""
  fi
  echo "[deploy_to_a2] Syncing ${REPO_ROOT}/ -> ${TARGET}:${REMOTE_DIR}/"
  rsync "${RSYNC_ARGS[@]}" "${REPO_ROOT}/" "${TARGET}:${REMOTE_DIR}/"

  if [[ "${SYNC_SDK}" -eq 1 && -d "${SDK_REPO}" ]]; then
    SDK_REMOTE_DIR="$(dirname "${REMOTE_DIR}")/unitree_sdk2"
    SDK_RSYNC_ARGS=(-avz --delete --exclude='.git/' --exclude='build/')
    if [[ "${DRY_RUN}" -eq 1 ]]; then
      SDK_RSYNC_ARGS+=(--dry-run)
    fi
    echo "[deploy_to_a2] Syncing ${SDK_REPO}/ -> ${TARGET}:${SDK_REMOTE_DIR}/"
    rsync "${SDK_RSYNC_ARGS[@]}" "${SDK_REPO}/" "${TARGET}:${SDK_REMOTE_DIR}/"
  elif [[ "${SYNC_SDK}" -eq 1 ]]; then
    echo "[deploy_to_a2][WARN] Sibling unitree_sdk2 not found at ${SDK_REPO}; skipping SDK sync."
  fi
fi

TMP_MAP_DIR=""
cleanup_tmp_map() {
  if [[ -n "${TMP_MAP_DIR}" && -d "${TMP_MAP_DIR}" ]]; then
    rm -rf "${TMP_MAP_DIR}"
  fi
}
trap cleanup_tmp_map EXIT

if [[ -n "${PUSH_MAP_PREFIX}" ]]; then
  CLEAN_PREFIX="${PUSH_MAP_PREFIX}"
  case "${CLEAN_PREFIX}" in
    *.bin|*.yaml|*.pgm) CLEAN_PREFIX="${CLEAN_PREFIX%.*}" ;;
  esac
  SRC_BIN="${CLEAN_PREFIX}.bin"
  SRC_YAML="${CLEAN_PREFIX}.yaml"
  SRC_PGM="${CLEAN_PREFIX}.pgm"
  if [[ ! -f "${SRC_BIN}" && ! -f "${SRC_YAML}" && ! -f "${SRC_PGM}" ]]; then
    echo "[deploy_to_a2][FAIL] No map files found matching prefix: ${CLEAN_PREFIX}.{bin,yaml,pgm}" >&2
    exit 1
  fi
  SRC_BASE="$(basename "${CLEAN_PREFIX}")"
  DEST_MAP_NAME="${PUSH_MAP_NAME:-${SRC_BASE}}"
  MAP_RSYNC_ARGS=(-avz)
  if [[ "${DRY_RUN}" -eq 1 ]]; then
    MAP_RSYNC_ARGS+=(--dry-run)
  else
    ssh "${TARGET}" "mkdir -p \"${REMOTE_EXPR}/customer_file\" \"${REMOTE_EXPR}/ros2_ws/src/map_planner/maps\""
  fi
  if [[ -f "${SRC_BIN}" ]]; then
    echo "[deploy_to_a2] Pushing reloc map ${SRC_BIN} -> ${TARGET}:${REMOTE_DIR}/customer_file/${DEST_MAP_NAME}.bin"
    rsync "${MAP_RSYNC_ARGS[@]}" "${SRC_BIN}" "${TARGET}:${REMOTE_DIR}/customer_file/${DEST_MAP_NAME}.bin"
  fi
  if [[ -f "${SRC_PGM}" ]]; then
    echo "[deploy_to_a2] Pushing grid image ${SRC_PGM} -> ${TARGET}:${REMOTE_DIR}/ros2_ws/src/map_planner/maps/${DEST_MAP_NAME}.pgm"
    rsync "${MAP_RSYNC_ARGS[@]}" "${SRC_PGM}" "${TARGET}:${REMOTE_DIR}/ros2_ws/src/map_planner/maps/${DEST_MAP_NAME}.pgm"
  fi
  if [[ -f "${SRC_YAML}" ]]; then
    YAML_TO_SEND="${SRC_YAML}"
    if [[ "${DEST_MAP_NAME}" != "${SRC_BASE}" ]]; then
      TMP_MAP_DIR="$(mktemp -d)"
      YAML_TO_SEND="${TMP_MAP_DIR}/${DEST_MAP_NAME}.yaml"
      sed -E "s|^([[:space:]]*image:[[:space:]]*).*|\1${DEST_MAP_NAME}.pgm|" "${SRC_YAML}" > "${YAML_TO_SEND}"
    fi
    echo "[deploy_to_a2] Pushing grid metadata ${SRC_YAML} -> ${TARGET}:${REMOTE_DIR}/ros2_ws/src/map_planner/maps/${DEST_MAP_NAME}.yaml"
    rsync "${MAP_RSYNC_ARGS[@]}" "${YAML_TO_SEND}" "${TARGET}:${REMOTE_DIR}/ros2_ws/src/map_planner/maps/${DEST_MAP_NAME}.yaml"
  fi
fi

if [[ "${DRY_RUN}" -eq 1 ]]; then
  echo "[deploy_to_a2] Dry-run complete."
  exit 0
fi

# Ensure runtime directories exist and optionally seed calibration overrides without overwriting field files.
ssh "${TARGET}" "
  set -e
  mkdir -p \"${REMOTE_EXPR}/customer_file\" \"${REMOTE_EXPR}/ros2_ws/src/map_planner/maps\"
  CALIB_FILE=\"${REMOTE_EXPR}/robots/a2/robot_calibration.yaml\"
  CALIB_EXAMPLE=\"${REMOTE_EXPR}/robots/a2/robot_calibration.yaml.example\"
  if [[ ! -f \"\${CALIB_FILE}\" ]]; then
    if [[ ${INIT_CALIB} -eq 1 && -f \"\${CALIB_EXAMPLE}\" ]]; then
      cp \"\${CALIB_EXAMPLE}\" \"\${CALIB_FILE}\"
      echo \"[deploy_to_a2] Initialized \${CALIB_FILE} from .example (update extrinsics/interface as needed).\"
    else
      echo '[deploy_to_a2][WARN] Remote robots/a2/robot_calibration.yaml not found; defaults in robot.yaml will be used.'
    fi
  fi
"

if [[ "${SETUP_HOST}" -eq 1 ]]; then
  echo "[deploy_to_a2] Provisioning host Docker & Odin1 USB rules on ${TARGET} (sudo password may be prompted)..."
  SETUP_SCRIPT='
    set -eo pipefail
    case "${ONS2_REMOTE_DIR}" in
      "~") REMOTE_PATH="${HOME}" ;;
      "~/"*) REMOTE_PATH="${HOME}/${ONS2_REMOTE_DIR#\~/}" ;;
      *) REMOTE_PATH="${ONS2_REMOTE_DIR}" ;;
    esac
    if ! command -v docker >/dev/null 2>&1; then
      sudo apt-get update
      sudo apt-get install -y docker.io docker-compose-v2 || sudo apt-get install -y docker.io docker-compose-plugin
    elif ! docker compose version >/dev/null 2>&1; then
      sudo apt-get update
      sudo apt-get install -y docker-compose-v2 || sudo apt-get install -y docker-compose-plugin
    fi
    if [[ ! -f /etc/docker/daemon.json ]]; then
      echo "[deploy_to_a2] Writing default /etc/docker/daemon.json registry mirrors..."
      sudo mkdir -p /etc/docker
      sudo tee /etc/docker/daemon.json >/dev/null <<JSON
{
  "registry-mirrors": [
    "https://docker.m.daocloud.io",
    "https://docker.1ms.run"
  ]
}
JSON
      sudo systemctl enable --now docker
      sudo systemctl restart docker
    else
      sudo systemctl enable --now docker
    fi
    if ! id -nG "${USER}" | grep -qw docker; then
      sudo usermod -aG docker "${USER}"
    fi
    sudo bash "${REMOTE_PATH}/scripts/install_odin_udev.sh"
  '
  printf -v ESCAPED_SETUP '%q' "${SETUP_SCRIPT}"
  ssh -t "${TARGET}" "ONS2_REMOTE_DIR=$(printf '%q' "${REMOTE_DIR}") bash -lc ${ESCAPED_SETUP}"
fi

if [[ "${SETUP_CAN}" -eq 1 ]]; then
  echo "[deploy_to_a2] Provisioning PiPER USB-CAN driver & udev rule on ${TARGET} (sudo password may be prompted)..."
  CAN_SETUP_SCRIPT='
    set -eo pipefail
    case "${ONS2_REMOTE_DIR}" in
      "~") REMOTE_PATH="${HOME}" ;;
      "~/"*) REMOTE_PATH="${HOME}/${ONS2_REMOTE_DIR#\~/}" ;;
      *) REMOTE_PATH="${ONS2_REMOTE_DIR}" ;;
    esac
    sudo bash "${REMOTE_PATH}/scripts/install_piper_can.sh"
  '
  printf -v ESCAPED_CAN_SETUP '%q' "${CAN_SETUP_SCRIPT}"
  ssh -t "${TARGET}" "ONS2_REMOTE_DIR=$(printf '%q' "${REMOTE_DIR}") bash -lc ${ESCAPED_CAN_SETUP}"
fi

REMOTE_DOCKER_PREFIX=""
if [[ "${BOOTSTRAP}" -eq 1 || "${TRIGGER_BUILD}" -eq 1 ]]; then
  REMOTE_DOCKER_OK=$(ssh "${TARGET}" "
    if ! command -v docker >/dev/null 2>&1 || ! docker compose version >/dev/null 2>&1; then
      echo 'MISSING'
    elif docker info >/dev/null 2>&1; then
      echo 'DIRECT'
    elif sg docker -c 'docker info' >/dev/null 2>&1; then
      echo 'SG'
    else
      echo 'DENIED'
    fi
  ")
  case "${REMOTE_DOCKER_OK}" in
    DIRECT) REMOTE_DOCKER_PREFIX="" ;;
    SG) REMOTE_DOCKER_PREFIX="sg docker -c" ;;
    MISSING)
      echo "[deploy_to_a2][FAIL] Docker / Docker Compose v2 missing on ${TARGET}. Re-run with --setup-host." >&2
      exit 1
      ;;
    *)
      echo "[deploy_to_a2][FAIL] Cannot access Docker daemon on ${TARGET}. Re-run with --setup-host or check docker group." >&2
      exit 1
      ;;
  esac
fi

run_remote_docker_cmd() {
  local inner_cmd="$1"
  if [[ -n "${REMOTE_DOCKER_PREFIX}" ]]; then
    local escaped
    printf -v escaped '%q' "${inner_cmd}"
    ssh "${TARGET}" "sg docker -c ${escaped}"
  else
    ssh "${TARGET}" "${inner_cmd}"
  fi
}

ARCH_ENV=""
if [[ "${BOOTSTRAP}" -eq 1 || "${TRIGGER_BUILD}" -eq 1 ]]; then
  ARCH_ENV="A2_IMAGE_ARCH=$(ssh "${TARGET}" "uname -m | sed -e 's/^aarch64$/arm64/' -e 's/^x86_64$/amd64/'")"
fi

if [[ "${BOOTSTRAP}" -eq 1 ]]; then
  BUILD_ENV="${ARCH_ENV}"
  if [[ -n "${BASE_IMAGE}" ]]; then
    BUILD_ENV="${BUILD_ENV} A2_BASE_IMAGE=$(printf '%q' "${BASE_IMAGE}")"
  fi
  echo "[deploy_to_a2] Bootstrapping container ons2_a2_runtime (${BUILD_ENV}) on ${TARGET}..."
  run_remote_docker_cmd "cd \"${REMOTE_EXPR}\" && ${BUILD_ENV} docker compose -f docker/a2/docker-compose.a2.yml build && ${BUILD_ENV} docker compose -f docker/a2/docker-compose.a2.yml up -d"
elif [[ "${TRIGGER_BUILD}" -eq 1 ]]; then
  run_remote_docker_cmd "cd \"${REMOTE_EXPR}\" && ${ARCH_ENV} docker compose -f docker/a2/docker-compose.a2.yml up -d --no-build"
fi

if [[ "${TRIGGER_BUILD}" -eq 1 ]]; then
  if [[ "${BUILD_ALL}" -eq 1 ]]; then
    BUILD_CMD="colcon build --symlink-install --packages-skip sw01_ros_control --cmake-args -DBUILD_SYSTEM=ROS2 -DSIMULATION_MODE=${SIM_MODE}"
  else
    BUILD_CMD="colcon build --symlink-install --packages-select nav_interfaces a2_cmd_vel_bridge inspection_hook piper_msgs piper a2_arm_bridge --cmake-args -DSIMULATION_MODE=${SIM_MODE}"
  fi
  BUILD_SCRIPT="set -eo pipefail; source /opt/ros/jazzy/setup.bash; set -u; cd /ws/Odin-Nav-Stack2/ros2_ws; ${BUILD_CMD}"
  printf -v ESCAPED_BUILD '%q' "${BUILD_SCRIPT}"
  echo "[deploy_to_a2] Triggering build in PC3 container ons2_a2_runtime (${BUILD_CMD})..."
  run_remote_docker_cmd "docker exec ons2_a2_runtime bash -lc ${ESCAPED_BUILD}"

  if [[ "${SKIP_VERIFY}" -eq 0 ]]; then
    echo "[deploy_to_a2] Running runtime self-check in ons2_a2_runtime..."
    VERIFY_SCRIPT='set -eo pipefail; source /opt/ros/jazzy/setup.bash; source /ws/Odin-Nav-Stack2/ros2_ws/install/setup.bash; for pkg in a2_cmd_vel_bridge inspection_hook piper_msgs piper a2_arm_bridge odin_ros_driver map_planner neupan_ros ons2_bringup mission_manager; do ros2 pkg prefix "${pkg}" >/dev/null || { echo "Missing ROS2 package: ${pkg}" >&2; exit 1; }; done; for bin in /ws/Odin-Nav-Stack2/ros2_ws/install/a2_cmd_vel_bridge/lib/a2_cmd_vel_bridge/a2_cmd_vel_bridge /ws/Odin-Nav-Stack2/ros2_ws/install/odin_ros_driver/lib/odin_ros_driver/host_sdk_sample; do if [[ -x "${bin}" ]] && ldd "${bin}" | grep -q "not found"; then ldd "${bin}" | grep "not found" >&2; exit 1; fi; done; python3 -c "import yaml, numpy, scipy, torch, cv2, neupan, robot_profile, can, piper_sdk"; cd /ws/Odin-Nav-Stack2/ros2_ws; colcon test --packages-select a2_cmd_vel_bridge inspection_hook a2_arm_bridge; colcon test-result --verbose'
    printf -v ESCAPED_VERIFY '%q' "${VERIFY_SCRIPT}"
    run_remote_docker_cmd "docker exec ons2_a2_runtime bash -lc ${ESCAPED_VERIFY}"
  fi
fi

echo "[deploy_to_a2] Done."
