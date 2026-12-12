#!/usr/bin/env bash
# Unified launcher for the Unitree A2 ROS 2 navigation and inspection stack.
# Supports autonomous navigation (default) and mapping/teleop mode (--mapping).

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
ONS2_ROBOT="a2"
SESSION="ons2_a2"
LOG_DIR="${A2_LOG_DIR:-${HOME}/a2_logs}"

BASE_PROFILE="${REPO_ROOT}/robots/a2/robot.yaml"
CALIB_OVERRIDE="${REPO_ROOT}/robots/a2/robot_calibration.yaml"
EFFECTIVE_PROFILE="${REPO_ROOT}/robots/a2/.robot_effective.yaml"

usage() {
  cat <<EOF
Usage: $0 [OPTIONS]

Launch the Unitree A2 ROS 2 autonomous navigation, inspection, or mapping stack.

Mode & Stream Options:
  --mapping                    Launch Odin1 SLAM mapping + A2 bridge + Foxglove only
  --with-web                   Also launch web_console (:18090); rosbridge too in navigation mode
  --with-arm                   Also launch AgileX PiPER arm bridge (a2_arm_bridge)
  --can-port=<iface>           PiPER SocketCAN interface name (default: can_piper)
  --sim-arm                    Run a2_arm_bridge in simulation_mode:=true
  --no-rgb                     Disable Odin1 RGB/DTOF/cloudrender streams in control_command.yaml
  --with-rgb                   Enable Odin1 RGB/DTOF/cloudrender streams in control_command.yaml
  -h, --help                   Show this help message and exit

Common ONS2 Options:
  --map=<name>                 Map name in customer_file/<name>.bin and map_planner/maps/<name>.{yaml,pgm}
  --navigation-mode=<mode>     escape | replan_periodic | neupan_only (default: replan_periodic)
  --periodic-replan-sec=<sec>  Periodic replan interval in seconds (default: 2.0)
  --local-planner=<name>       Local planner override (default from robot profile)
  --global-planner=<name>      Global planner override (default from robot profile)
  --neupan-config=<path>       Override NeuPAN config YAML path
  --mock-odin                  Use mock_odin_driver instead of hardware Odin1
  --skip-reloc                 Skip waiting for Odin1 relocalization convergence
EOF
}

MAPPING_MODE=0
WITH_WEB_CONSOLE=0
WITH_ARM=0
ARM_CAN_PORT=""
ARM_SIM=""
ODIN_RGB_MODE=""
COMMON_ARGS=()

for arg in "$@"; do
  case "$arg" in
    --mapping) MAPPING_MODE=1 ;;
    --with-web) WITH_WEB_CONSOLE=1 ;;
    --with-arm) WITH_ARM=1 ;;
    --can-port=*) ARM_CAN_PORT="${arg#*=}" ;;
    --sim-arm) ARM_SIM="true" ;;
    --no-rgb) ODIN_RGB_MODE="0" ;;
    --with-rgb) ODIN_RGB_MODE="1" ;;
    -h|--help)
      usage
      exit 0
      ;;
    *) COMMON_ARGS+=("$arg") ;;
  esac
done

mkdir -p "${LOG_DIR}"

# Merge optional field calibration overrides (sensor_mount, bridge.native.network_interface, etc.)
# into robots/a2/.robot_effective.yaml so relative NeuPAN paths stay under robots/a2/.
if [[ -f "${CALIB_OVERRIDE}" ]]; then
  python3 - "${BASE_PROFILE}" "${CALIB_OVERRIDE}" "${EFFECTIVE_PROFILE}" <<'PY'
import sys
import yaml

def deep_merge(dst, src):
    for key, val in (src or {}).items():
        if isinstance(val, dict) and isinstance(dst.get(key), dict):
            deep_merge(dst[key], val)
        else:
            dst[key] = val
    return dst

base_path, calib_path, out_path = sys.argv[1:4]
with open(base_path, "r", encoding="utf-8") as fh:
    base_data = yaml.safe_load(fh) or {}
with open(calib_path, "r", encoding="utf-8") as fh:
    calib_data = yaml.safe_load(fh) or {}
merged = deep_merge(base_data, calib_data)
with open(out_path, "w", encoding="utf-8") as fh:
    yaml.safe_dump(merged, fh, sort_keys=False, allow_unicode=True)
PY
  ROBOT_PROFILE="${EFFECTIVE_PROFILE}"
else
  rm -f "${EFFECTIVE_PROFILE}"
  ROBOT_PROFILE="${BASE_PROFILE}"
fi

NEUPAN_CONFIG="$(python3 "${REPO_ROOT}/scripts/lib/robot_profile.py" --neupan-config "${ROBOT_PROFILE}")"
read -r PROFILE_CAN_PORT PROFILE_ARM_GRIPPER PROFILE_ARM_SIM <<< "$(python3 - "${ROBOT_PROFILE}" <<'PY'
import sys, yaml
with open(sys.argv[1], "r", encoding="utf-8") as fh:
    data = yaml.safe_load(fh) or {}
arm = data.get("arm") or {}
can_port = str(arm.get("can_port", "can_piper") or "can_piper")
gripper = "true" if arm.get("gripper_exist", True) else "false"
sim = "true" if arm.get("simulation_mode", False) else "false"
print(can_port, gripper, sim)
PY
)"
ARM_CAN_PORT="${ARM_CAN_PORT:-${PROFILE_CAN_PORT:-can_piper}}"
ARM_GRIPPER_EXIST="${PROFILE_ARM_GRIPPER:-true}"
ARM_SIM="${ARM_SIM:-${PROFILE_ARM_SIM:-false}}"
# Robot-local store for preset postures taught from the web console (excluded from deploy_to_a2.sh);
# skipped in simulation so simulated feedback is never recorded as a real posture.
ARM_PRESETS_FILE_ARG=""
if [[ "${ARM_SIM}" != "true" ]]; then
  ARM_PRESETS_FILE_ARG=" presets_file:=${REPO_ROOT}/robots/a2/arm_presets.yaml"
fi
ARM_LAUNCH_CMD="ros2 launch a2_arm_bridge a2_arm.launch.py can_port:=${ARM_CAN_PORT} gripper_exist:=${ARM_GRIPPER_EXIST} simulation_mode:=${ARM_SIM}${ARM_PRESETS_FILE_ARG}"
start_arm_window_if_enabled() {
  [[ "${WITH_ARM}" -eq 1 ]] || return 0
  if [[ "${ARM_SIM}" != "true" ]] && ! ip link show "${ARM_CAN_PORT}" >/dev/null 2>&1; then
    ons2_log "[WARN] SocketCAN interface '${ARM_CAN_PORT}' not found on host; PiPER driver will stay waiting. Run scripts/install_piper_can.sh on PC3 if needed."
  fi
  ons2_start_window "${SESSION}" arm "${ENV_PREFIX} && ${ARM_LAUNCH_CMD} 2>&1 | tee ${LOG_DIR}/arm.log"
}
start_web_window_if_enabled() {
  [[ "${WITH_WEB_CONSOLE}" -eq 1 ]] || return 0
  ons2_start_window "${SESSION}" web "${ENV_PREFIX} && cd ${REPO_ROOT} && python3 -m web_console.run --port 18090 2>&1 | tee ${LOG_DIR}/web_console.log"
}
source "${SCRIPT_DIR}/lib/ons2_lib.sh"
if [[ ${#COMMON_ARGS[@]} -gt 0 ]]; then
  ons2_parse_common_args "${COMMON_ARGS[@]}"
else
  ons2_parse_common_args
fi
ons2_validate_common
ons2_source_ros2

# Keep ROS 2 FastDDS isolated on localhost while unitree_sdk2 uses CycloneDDS Domain 0 on br0 (192.168.123.x)
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}"
unset CYCLONEDDS_URI || true

ODIN_WAIT_SEC="${ODIN_WAIT_SEC:-180}"
RELOC_WAIT_SEC="${RELOC_WAIT_SEC:-180}"
MAP_FILE_NAME="${MAP_NAME:-map_opt}"
MAP_YAML="${REPO_ROOT}/ros2_ws/src/map_planner/maps/${MAP_FILE_NAME}.yaml"
MAP_PGM="${REPO_ROOT}/ros2_ws/src/map_planner/maps/${MAP_FILE_NAME}.pgm"
ODIN_CONTROL_CONFIG="${REPO_ROOT}/ros2_ws/src/odin_ros_driver/config/control_command.yaml"
RELOC_MAP_DIR="${REPO_ROOT}/customer_file"

ENV_PREFIX="source /opt/ros/jazzy/setup.bash && source ${REPO_ROOT}/ros2_ws/install/setup.bash && export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-98} && export RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION} && export ROS_AUTOMATIC_DISCOVERY_RANGE=${ROS_AUTOMATIC_DISCOVERY_RANGE} && unset CYCLONEDDS_URI && export PYTHONPATH=${REPO_ROOT}/scripts/lib:${REPO_ROOT}/NeuPAN:${REPO_ROOT}:${PYTHONPATH:-}"

ODIN_LAUNCH="${REPO_ROOT}/ros2_ws/src/odin_ros_driver/launch_ROS2/odin1_ros2.launch.py"
if ros2 pkg prefix rviz2 >/dev/null 2>&1 && [[ -n "${DISPLAY:-}" ]]; then
  [[ -f "${ODIN_LAUNCH}" ]] || ons2_fail "Odin launch not found: ${ODIN_LAUNCH}"
  ODIN_START_CMD="ros2 launch ${ODIN_LAUNCH}"
else
  ODIN_START_CMD="ros2 run odin_ros_driver host_sdk_sample"
fi

apply_odin_rgb_mode() {
  local cfg="$1" mode="$2"
  [[ "${MOCK_ODIN}" -eq 1 || -z "${mode}" ]] && return 0
  [[ -f "${cfg}" ]] || ons2_fail "Driver config not found: ${cfg}"
  local install_cfg="${REPO_ROOT}/ros2_ws/install/odin_ros_driver/share/odin_ros_driver/config/control_command.yaml"
  local target key
  for target in "${cfg}" "${install_cfg}"; do
    if [[ -e "${target}" && ! -L "${target}" ]]; then
      for key in sendrgbcompressed sendrgb senddtof sendcloudrender; do
        sed -i -E "s|^([[:space:]]*${key}:)[[:space:]]*[01](.*)|\1 ${mode}\2|" "${target}"
      done
    fi
  done
  ons2_log "Set Odin camera/DTOF stream flags (sendrgbcompressed/sendrgb/senddtof/sendcloudrender) -> ${mode}"
}

if [[ "${MAPPING_MODE}" -eq 1 ]]; then
  ons2_prepare_odin_reloc_config "${ODIN_CONTROL_CONFIG}" "" 1
  apply_odin_rgb_mode "${ODIN_CONTROL_CONFIG}" "${ODIN_RGB_MODE}"
  ons2_require_tmux
  ons2_new_session "${SESSION}" odin

  if [[ "${MOCK_ODIN}" -eq 1 ]]; then
    tmux send-keys -t "${SESSION}:odin" \
      "${ENV_PREFIX} && python3 ${REPO_ROOT}/ros2_ws/scripts/mock_odin_driver.py --motion static 2>&1 | tee ${LOG_DIR}/mock_odin.log" C-m
  else
    tmux send-keys -t "${SESSION}:odin" \
      "${ENV_PREFIX} && ${ODIN_START_CMD} 2>&1 | tee ${LOG_DIR}/odin.log" C-m
  fi

  BRIDGE_LAUNCH_ARGS="$(python3 - "${ROBOT_PROFILE}" <<'PY'
import sys
from robot_profile import bridge_launch_arguments, load_profile
kv = bridge_launch_arguments(load_profile(sys.argv[1]), "ros2")
print(" ".join(f"{k}:={v}" for k, v in kv.items()))
PY
)"
  ons2_start_window "${SESSION}" bridge \
    "${ENV_PREFIX} && ros2 launch a2_cmd_vel_bridge a2_control.launch.py ${BRIDGE_LAUNCH_ARGS} 2>&1 | tee ${LOG_DIR}/bridge.log"
  ons2_start_window "${SESSION}" foxglove \
    "${ENV_PREFIX} && ros2 run foxglove_bridge foxglove_bridge --ros-args -p port:=8765 -p send_buffer_limit:=200000000 2>&1 | tee ${LOG_DIR}/foxglove.log"
  start_web_window_if_enabled
  start_arm_window_if_enabled

  ons2_log "A2 mapping & teleop session started (tmux attach -t ${SESSION})"
  exit 0
fi

RELOC_MAP_SWITCHED=0
if [[ -n "${MAP_NAME}" ]]; then
  [[ -f "${MAP_YAML}" ]] || ons2_fail "--map=${MAP_NAME} missing navigation map: ${MAP_YAML}"
  [[ -f "${MAP_PGM}" ]] || ons2_fail "--map=${MAP_NAME} missing map image: ${MAP_PGM}"
else
  [[ -f "${MAP_YAML}" ]] || ons2_log "WARN: map file not found: ${MAP_YAML}"
fi
ons2_prepare_odin_reloc_config "${ODIN_CONTROL_CONFIG}" "${RELOC_MAP_DIR}/${MAP_FILE_NAME}.bin"
apply_odin_rgb_mode "${ODIN_CONTROL_CONFIG}" "${ODIN_RGB_MODE}"

ons2_require_tmux
ons2_new_session "${SESSION}" odin

if [[ "${MOCK_ODIN}" -eq 1 ]]; then
  ODIN_PROC_PATTERN="mock_odin_driver"
  tmux send-keys -t "${SESSION}:odin" \
    "${ENV_PREFIX} && python3 ${REPO_ROOT}/ros2_ws/scripts/mock_odin_driver.py --motion static 2>&1 | tee ${LOG_DIR}/mock_odin.log" C-m
  ons2_log "w1 --mock-odin: starting mock Odin node"
  sleep 3
  pgrep -f "${ODIN_PROC_PATTERN}" >/dev/null || ons2_fail "mock odin failed to start"
else
  ODIN_PROC_PATTERN="odin_ros_driver|host_sdk_sample"
  tmux send-keys -t "${SESSION}:odin" \
    "${ENV_PREFIX} && ${ODIN_START_CMD} 2>&1 | tee ${LOG_DIR}/odin.log" C-m
  ons2_log "w1 starting odin driver..."
  sleep 8
  pgrep -f "${ODIN_PROC_PATTERN}" >/dev/null || ons2_fail "odin driver process not found"
fi

if (( RELOC_MAP_SWITCHED )); then
  ons2_wait_window "${SESSION}" odin "Device ready and streams activated" "" "Gate 1: Odin driver ready (map switched, no timeout)" "${ODIN_PROC_PATTERN}"
else
  ons2_wait_window "${SESSION}" odin "Device ready and streams activated" "${ODIN_WAIT_SEC}" "Gate 1: Odin driver ready" "${ODIN_PROC_PATTERN}"
fi
if [[ "${SKIP_RELOC}" -eq 1 ]]; then
  ons2_log "  --skip-reloc: skipping Gate 2"
else
  ons2_wait_window "${SESSION}" odin "relocalization success" "${RELOC_WAIT_SEC}" "Gate 2: Relocalization succeeded" "${ODIN_PROC_PATTERN}"
fi

tmux new-window -t "${SESSION}" -n map_server 'bash --norc'
tmux send-keys -t "${SESSION}:map_server" \
  "${ENV_PREFIX} && ros2 run nav2_map_server map_server --ros-args -p yaml_filename:=${MAP_YAML} -p topic_name:=map -p frame_id:=map & sleep 3; until ros2 lifecycle set /map_server configure && ros2 lifecycle set /map_server activate; do echo 'Waiting for map_server lifecycle service...'; sleep 2; done; wait" C-m
ons2_log "w2 starting map_server..."

tmux new-window -t "${SESSION}" -n a2 'bash --norc'
tmux send-keys -t "${SESSION}:a2" \
  "${ENV_PREFIX} && ros2 launch ons2_bringup bringup.launch.py profile:=${ROBOT_PROFILE} global_planner:=${GLOBAL_PLANNER} local_planner:=${LOCAL_PLANNER} neupan_config:=${NEUPAN_CONFIG} navigation_mode:=${NAVIGATION_MODE} periodic_replan_sec:=${PERIODIC_REPLAN_SEC} 2>&1 | tee ${LOG_DIR}/a2.log" C-m
ons2_log "w3 starting A2 navigation stack (global_planner=${GLOBAL_PLANNER}, local_planner=${LOCAL_PLANNER}, mode=${LOCAL_PLANNER_MODE})..."
sleep 15
ons2_wait_for "ros2 topic list" '/odin1/cloud_filtered$' 30 "cloud_filter"
ons2_wait_for "ros2 topic list" '/scan$' 30 "pc_to_scan"
ons2_wait_for "ros2 topic list" '/scan_360$' 30 "sliding_map"
ons2_wait_for "ros2 node list" '/a2_cmd_vel_bridge$' 30 "a2 bridge"

if [[ "${LOCAL_PLANNER}" = "neupan" ]]; then
  MISSION_WAIT="until ros2 action list 2>/dev/null | grep -qx '/neupan/nav_path'; do sleep 1; done; "
else
  MISSION_WAIT=""
fi
tmux new-window -t "${SESSION}" -n mission 'bash --norc'
tmux send-keys -t "${SESSION}:mission" \
  "${ENV_PREFIX} && ${MISSION_WAIT}ros2 launch mission_manager mission_manager.launch.py navigation_mode:=${NAVIGATION_MODE} periodic_replan_sec:=${PERIODIC_REPLAN_SEC} local_planner:=${LOCAL_PLANNER} local_planner_mode:=${LOCAL_PLANNER_MODE} ${MISSION_IFACE_ARGS} 2>&1 | tee ${LOG_DIR}/mission.log" C-m
ons2_log "w4 starting mission_manager..."

ons2_start_window "${SESSION}" atomic "${ENV_PREFIX} && ros2 launch atomic_move atomic_move.launch.py 2>&1 | tee ${LOG_DIR}/atomic.log"
ons2_start_window "${SESSION}" waypoint "${ENV_PREFIX} && python3 ${REPO_ROOT}/ros2_ws/scripts/waypoint_goal_bridge.py 2>&1 | tee ${LOG_DIR}/waypoint.log"
ons2_start_window "${SESSION}" inspection "${ENV_PREFIX} && ros2 run inspection_hook mock_inspection_node 2>&1 | tee ${LOG_DIR}/inspection.log"
ons2_start_window "${SESSION}" rosbridge "${ENV_PREFIX} && ros2 run rosbridge_server rosbridge_websocket --ros-args -p port:=9090 -p max_message_size:=100000000 2>&1 | tee ${LOG_DIR}/rosbridge.log"
ons2_start_window "${SESSION}" foxglove "${ENV_PREFIX} && ros2 run foxglove_bridge foxglove_bridge --ros-args -p port:=8765 -p send_buffer_limit:=200000000 2>&1 | tee ${LOG_DIR}/foxglove.log"
ons2_start_window "${SESSION}" health "${ENV_PREFIX} && python3 ${REPO_ROOT}/ros2_ws/scripts/node_health_monitor.py 2>&1 | tee ${LOG_DIR}/health.log"

start_web_window_if_enabled
start_arm_window_if_enabled

ons2_log "=================================================="
ons2_log "Unitree A2 stack started"
ons2_log "  Profile       : ${ROBOT_PROFILE}"
ons2_log "  Local planner : ${LOCAL_PLANNER}"
ons2_log "  Navigation    : ${NAVIGATION_MODE}"
ons2_log "  Map           : ${MAP_FILE_NAME}"
ons2_log "  Attach        : tmux attach -t ${SESSION}"
ons2_log "  Stop          : bash ${SCRIPT_DIR}/ons2_a2_stop.sh"
ons2_log "=================================================="
