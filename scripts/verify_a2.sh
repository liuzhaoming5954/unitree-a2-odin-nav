#!/usr/bin/env bash
# =============================================================================
# Unitree A2 Harness Verification Runner (verify_a2.sh)
#
# Runs automated pre-commit / pre-deploy gates defined in AGENTS.md:
#   1) Git branch, read-only zone, submodule, and artifact boundary checks
#   2) Static redline scans (no host path hardcoding, FastDDS isolation, stand_on_start)
#   3) Shell syntax, YAML validity, and robot_profile.py schema checks
#   4) Dual-mode colcon builds & tests (-DSIMULATION_MODE=OFF and ON + ldd + smoke)
#   5) ons2_bringup/launch/bringup.launch.py profile resolution contract check
# =============================================================================

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
ROS2_WS="${REPO_ROOT}/ros2_ws"
ROS_DISTRO_NAME="${ROS_DISTRO:-jazzy}"
ROS_SETUP="/opt/ros/${ROS_DISTRO_NAME}/setup.bash"

SKIP_BUILD=0
SIM_ONLY=0
ALLOW_ANY_BRANCH=0
PASS_COUNT=0

usage() {
  cat <<EOF
Usage: $0 [--quick | --skip-build] [--sim-only] [--allow-any-branch] [-h|--help]

Options:
  --quick, --skip-build  Skip colcon build/test (run Git/static/YAML/launch checks only)
  --sim-only             Build and test SIMULATION_MODE=ON only (skip unitree_sdk2 OFF check)
  --allow-any-branch     Do not fail if current branch is not feat/unitree-a2
  -h, --help             Show this help message
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --quick|--skip-build)
      SKIP_BUILD=1
      shift
      ;;
    --sim-only)
      SIM_ONLY=1
      shift
      ;;
    --allow-any-branch)
      ALLOW_ANY_BRANCH=1
      shift
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      echo "[verify_a2][FAIL] Unknown option: $1" >&2
      usage
      exit 1
      ;;
  esac
done

log() { echo "[verify_a2] $*"; }
pass() { PASS_COUNT=$((PASS_COUNT + 1)); echo "[verify_a2][PASS] $*"; }
fail() { echo "[verify_a2][FAIL] $*" >&2; exit 1; }

source_ros2_env() {
  local include_ws="${1:-0}"
  [[ -f "${ROS_SETUP}" ]] || fail "ROS 2 setup not found: ${ROS_SETUP}"
  set +u
  # shellcheck disable=SC1090
  source "${ROS_SETUP}"
  if [[ "${include_ws}" -eq 1 ]]; then
    local ws_setup="${ROS2_WS}/install/setup.bash"
    [[ -f "${ws_setup}" ]] || fail "Workspace install setup not found: ${ws_setup}"
    # shellcheck disable=SC1090
    source "${ws_setup}"
  fi
  set -u
  export PYTHONPATH="${REPO_ROOT}/scripts/lib:${REPO_ROOT}/NeuPAN:${REPO_ROOT}:${PYTHONPATH:-}"
}

check_git_boundaries() {
  log "=== [1/5] Checking Git branch, read-only zones & artifact hygiene ==="
  command -v git >/dev/null 2>&1 || fail "git is required"

  local branch
  branch="$(git -C "${REPO_ROOT}" branch --show-current 2>/dev/null || true)"
  if [[ "${ALLOW_ANY_BRANCH}" -eq 0 && "${branch}" != "feat/unitree-a2" ]]; then
    fail "Expected branch 'feat/unitree-a2' per AGENTS.md (current: '${branch:-detached}'). Pass --allow-any-branch to override."
  fi

  local parent_dir sdk_dir
  parent_dir="$(cd "${REPO_ROOT}/.." && pwd)"
  sdk_dir="${parent_dir}/unitree_sdk2"
  if [[ -d "${sdk_dir}/.git" ]]; then
    local sdk_dirty
    sdk_dirty="$(git -C "${sdk_dir}" status --porcelain)"
    [[ -z "${sdk_dirty}" ]] || fail "Read-only unitree_sdk2 repo has uncommitted changes:\n${sdk_dirty}"
  fi

  if [[ -d "${REPO_ROOT}/ros2_ws/src/odin_ros_driver/.git" ]] || [[ -f "${REPO_ROOT}/ros2_ws/src/odin_ros_driver/.git" ]]; then
    local odin_dirty
    odin_dirty="$(git -C "${REPO_ROOT}/ros2_ws/src/odin_ros_driver" status --porcelain)"
    [[ -z "${odin_dirty}" ]] || fail "Read-only submodule odin_ros_driver has modifications:\n${odin_dirty}"
  fi

  python3 - "${REPO_ROOT}" <<'PY'
import re
import subprocess
import sys

repo_root = sys.argv[1]

ALLOWED_PREFIXES = (
    "docker/a2/",
    "robots/a2/",
    "ros2_ws/src/a2_cmd_vel_bridge/",
    "ros2_ws/src/a2_arm_bridge/",
    "ros2_ws/src/piper_msgs/",
    "ros2_ws/src/piper/",
    "ros2_ws/src/inspection_hook/",
    "web_console/",
)
ALLOWED_EXACT = {
    "scripts/ons2_a2.sh",
    "scripts/ons2_a2_stop.sh",
    "scripts/ons2_a2_web.sh",
    "scripts/a2_map.sh",
    "scripts/deploy_to_a2.sh",
    "scripts/install_odin_udev.sh",
    "scripts/install_piper_can.sh",
    "scripts/verify_a2.sh",
}
FORBIDDEN_ARTIFACT_RE = re.compile(
    r"(^|/)(build|install|log)/|\.(bag|mcap|bin|pgm|pcd)$",
    re.IGNORECASE,
)

def git_lines(*args):
    out = subprocess.check_output(["git", "-C", repo_root, *args], text=True)
    return [line for line in out.splitlines() if line.strip()]

def expand_untracked(path):
    if path.endswith("/"):
        listed = git_lines("ls-files", "--others", "--exclude-standard", "--", path)
        return listed if listed else [path]
    return [path]

changed_paths = []
for line in git_lines("status", "--porcelain"):
    entry = line[3:]
    if " -> " in entry:
        entry = entry.split(" -> ", 1)[1]
    entry = entry.strip('"')
    changed_paths.extend(expand_untracked(entry))

has_main = subprocess.run(
    ["git", "-C", repo_root, "rev-parse", "--verify", "main"],
    stdout=subprocess.DEVNULL,
    stderr=subprocess.DEVNULL,
).returncode == 0
if has_main:
    changed_paths.extend(git_lines("diff", "--name-only", "main...HEAD"))
    mirror_commits = git_lines("log", "main..HEAD", "--grep=Gitee mirrors", "--oneline")
    if mirror_commits:
        print(
            "Detected Gitee mirror adapter commit inside feat/unitree-a2; "
            "keep GitHub/local branch pure and use ../sync_a2_remotes.sh:\n  "
            + "\n  ".join(mirror_commits),
            file=sys.stderr,
        )
        sys.exit(1)

violations = []
artifact_hits = []
for path in sorted(set(changed_paths)):
    in_a2_scope = path in ALLOWED_EXACT or path.startswith(ALLOWED_PREFIXES)
    if not in_a2_scope:
        violations.append(path)
    if FORBIDDEN_ARTIFACT_RE.search(path):
        artifact_hits.append(path)

# Also check tracked files under A2 scope for binary/build artifacts
for path in git_lines("ls-files", "--", *ALLOWED_PREFIXES, *sorted(ALLOWED_EXACT)):
    if FORBIDDEN_ARTIFACT_RE.search(path):
        artifact_hits.append(f"tracked:{path}")

if violations:
    print("Disallowed paths outside AGENTS.md A2 whitelist:", file=sys.stderr)
    for item in violations:
        print(f"  - {item}", file=sys.stderr)
    sys.exit(1)

if artifact_hits:
    print("Forbidden build/map/bag artifacts found in Git status or index:", file=sys.stderr)
    for item in sorted(set(artifact_hits)):
        print(f"  - {item}", file=sys.stderr)
    sys.exit(1)
PY
  pass "Git branch ('${branch:-detached}'), whitelist & read-only zone clean"
}

check_static_redlines() {
  log "=== [2/5] Scanning A2 files for AGENTS.md redlines ==="
  python3 - "${REPO_ROOT}" <<'PY'
from pathlib import Path
import ast
import re
import sys
import yaml

repo_root = Path(sys.argv[1])
scan_roots = [
    repo_root / "docker" / "a2",
    repo_root / "robots" / "a2",
    repo_root / "ros2_ws" / "src" / "a2_cmd_vel_bridge",
    repo_root / "ros2_ws" / "src" / "a2_arm_bridge",
    repo_root / "ros2_ws" / "src" / "piper_msgs",
    repo_root / "ros2_ws" / "src" / "piper",
    repo_root / "ros2_ws" / "src" / "inspection_hook",
    repo_root / "web_console",
]
scan_files = [
    repo_root / "scripts" / "ons2_a2.sh",
    repo_root / "scripts" / "ons2_a2_stop.sh",
    repo_root / "scripts" / "ons2_a2_web.sh",
    repo_root / "scripts" / "a2_map.sh",
    repo_root / "scripts" / "deploy_to_a2.sh",
    repo_root / "scripts" / "install_odin_udev.sh",
    repo_root / "scripts" / "install_piper_can.sh",
]

SKIP_DIRS = {"__pycache__", ".pytest_cache", "build", "install", "log"}
TEXT_SUFFIXES = {
    ".cpp", ".hpp", ".h", ".c", ".cc", ".py", ".sh", ".yaml", ".yml",
    ".example", ".xml", ".txt", ".cfg", "",
}

targets = list(scan_files)
for root in scan_roots:
    if not root.exists():
        print(f"Missing required A2 directory: {root}", file=sys.stderr)
        sys.exit(1)
    for path in sorted(root.rglob("*")):
        if not path.is_file():
            continue
        if any(part in SKIP_DIRS for part in path.parts):
            continue
        if path.suffix in TEXT_SUFFIXES or path.name.startswith("Dockerfile"):
            targets.append(path)

host_path_re = re.compile(r"(/(?:home|Users)/[A-Za-z0-9._-]+)")
errors = []

for path in targets:
    rel = path.relative_to(repo_root)
    raw = path.read_text(encoding="utf-8", errors="ignore")
    for lineno, line in enumerate(raw.splitlines(), start=1):
        stripped = line.strip()
        if host_path_re.search(line):
            errors.append(f"{rel}:{lineno}: hardcoded host path found: {stripped}")

        is_comment = stripped.startswith("#") or stripped.startswith("//")
        if not is_comment and "rmw_cyclonedds_cpp" in line:
            errors.append(f"{rel}:{lineno}: forbidden rmw_cyclonedds_cpp reference: {stripped}")
        if not is_comment and "CYCLONEDDS_URI" in line:
            if not re.search(r"\bunset\s+CYCLONEDDS_URI\b", line):
                errors.append(f"{rel}:{lineno}: global CYCLONEDDS_URI must not be set: {stripped}")

# Verify docker-compose.a2.yml FastDDS isolation env and init process reaping
compose_path = repo_root / "docker" / "a2" / "docker-compose.a2.yml"
compose_data = yaml.safe_load(compose_path.read_text(encoding="utf-8")) or {}
ons2_service = compose_data.get("services", {}).get("ons2_a2", {})
if ons2_service.get("init") is not True:
    errors.append(f"docker/a2/docker-compose.a2.yml: services.ons2_a2.init must be true (got {ons2_service.get('init')!r})")
env_list = ons2_service.get("environment", [])
env_map = {}
for item in env_list:
    if isinstance(item, str) and "=" in item:
        k, v = item.split("=", 1)
        env_map[k.strip()] = v.strip()
for req_k, req_v in [
    ("ROS_DOMAIN_ID", "98"),
    ("RMW_IMPLEMENTATION", "rmw_fastrtps_cpp"),
    ("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST"),
]:
    if env_map.get(req_k) != req_v:
        errors.append(f"docker/a2/docker-compose.a2.yml: expected {req_k}={req_v}, got {env_map.get(req_k)!r}")
if "CYCLONEDDS_URI" in env_map:
    errors.append("docker/a2/docker-compose.a2.yml: CYCLONEDDS_URI must not be present in environment")

# Verify safety defaults in robot.yaml, bridge_params.yaml, and a2_control.launch.py
robot_cfg = yaml.safe_load((repo_root / "robots" / "a2" / "robot.yaml").read_text(encoding="utf-8")) or {}
native_cfg = robot_cfg.get("bridge", {}).get("native", {})
common_cfg = robot_cfg.get("bridge", {}).get("common", {})
if native_cfg.get("stand_on_start") is not False:
    errors.append(f"robots/a2/robot.yaml: bridge.native.stand_on_start must be false (got {native_cfg.get('stand_on_start')!r})")
if native_cfg.get("simulation_mode") is not False:
    errors.append(f"robots/a2/robot.yaml: bridge.native.simulation_mode must be false (got {native_cfg.get('simulation_mode')!r})")
if float(native_cfg.get("deadzone", -1)) != 0.02:
    errors.append(f"robots/a2/robot.yaml: bridge.native.deadzone expected 0.02 (got {native_cfg.get('deadzone')!r})")
if float(common_cfg.get("cmd_vel_timeout", -1)) != 0.40:
    errors.append(f"robots/a2/robot.yaml: bridge.common.cmd_vel_timeout expected 0.40 (got {common_cfg.get('cmd_vel_timeout')!r})")

bridge_params = yaml.safe_load(
    (repo_root / "ros2_ws" / "src" / "a2_cmd_vel_bridge" / "config" / "bridge_params.yaml").read_text(encoding="utf-8")
) or {}
ros_params = bridge_params.get("a2_cmd_vel_bridge", {}).get("ros__parameters", {})
if ros_params.get("stand_on_start") is not False:
    errors.append(f"a2_cmd_vel_bridge/config/bridge_params.yaml: stand_on_start must be false")

launch_text = (repo_root / "ros2_ws" / "src" / "a2_cmd_vel_bridge" / "launch" / "a2_control.launch.py").read_text(encoding="utf-8")
if "'stand_on_start': (bool, False)" not in launch_text:
    errors.append("a2_cmd_vel_bridge/launch/a2_control.launch.py: 'stand_on_start' default must be (bool, False)")

# Verify clean branch Dockerfile.a2 does not leak Gitee mirror URLs and preserves PiPER + NumPy<2 pins
dockerfile_text = (repo_root / "docker" / "a2" / "Dockerfile.a2").read_text(encoding="utf-8")
if "gitee.com" in dockerfile_text:
    errors.append("docker/a2/Dockerfile.a2: gitee.com URL leaked into clean branch (keep upstream GitHub URL here)")
for req_pkg in ("can-utils", "ethtool", "python-can", "piper_sdk", "numpy<2", "scipy<1.13"):
    if req_pkg not in dockerfile_text:
        errors.append(f"docker/a2/Dockerfile.a2: missing required dependency/pin '{req_pkg}'")

# Verify ons2_a2_stop.sh freezes and cleans up both chassis and PiPER arm nodes
stop_text = (repo_root / "scripts" / "ons2_a2_stop.sh").read_text(encoding="utf-8")
for req_stop in ("a2_cmd_vel_bridge", "a2_arm_bridge", "piper_single_ctrl"):
    if req_stop not in stop_text:
        errors.append(f"scripts/ons2_a2_stop.sh: missing cleanup target '{req_stop}'")

# Verify the web console launcher delegates bring-up/teardown to the shared start/stop scripts
# and launches the PiPER arm by default (hardware Odin1 by default is covered by the
# --dry-run contract in stage 3)
web_text = (repo_root / "scripts" / "ons2_a2_web.sh").read_text(encoding="utf-8")
for req_web in ('"${REPO_ROOT}/scripts/ons2_a2.sh"', '"${REPO_ROOT}/scripts/ons2_a2_stop.sh"', "--with-web", "--with-arm"):
    if req_web not in web_text:
        errors.append(f"scripts/ons2_a2_web.sh: missing required delegation '{req_web}'")

# Verify the arm preset teach path: launch argument, robot-local store wired by ons2_a2.sh and
# the "设为当前姿态" control in web_console (persistence itself is covered by test_arm_presets.py)
arm_launch_text = (repo_root / "ros2_ws" / "src" / "a2_arm_bridge" / "launch" / "a2_arm.launch.py").read_text(encoding="utf-8")
if "'presets_file'" not in arm_launch_text:
    errors.append("ros2_ws/src/a2_arm_bridge/launch/a2_arm.launch.py: missing 'presets_file' launch argument")
ons2_a2_text = (repo_root / "scripts" / "ons2_a2.sh").read_text(encoding="utf-8")
if "presets_file:=${REPO_ROOT}/robots/a2/arm_presets.yaml" not in ons2_a2_text:
    errors.append("scripts/ons2_a2.sh: must pass presets_file:=${REPO_ROOT}/robots/a2/arm_presets.yaml to a2_arm.launch.py")
arm_web_text = (repo_root / "web_console" / "arm.py").read_text(encoding="utf-8")
if '"save_preset"' not in arm_web_text:
    errors.append("web_console/arm.py: missing 'save_preset' arm command")
arm_html_text = (repo_root / "web_console" / "static" / "index.html").read_text(encoding="utf-8")
for req_marker in ("设为当前姿态", "save_preset"):
    if req_marker not in arm_html_text:
        errors.append(f"web_console/static/index.html: missing arm preset teach control '{req_marker}'")

# Verify the press-and-hold jog path (joint and end-pose XYZ): bridge actions with their dead-man
# timeout and the web console keepalive controls (the behaviour itself is covered by
# test_arm_jog_hold.py and test_arm_xyz_hold.py)
arm_logic_text = (repo_root / "ros2_ws" / "src" / "a2_arm_bridge" / "a2_arm_bridge" / "arm_logic.py").read_text(encoding="utf-8")
arm_params_text = (repo_root / "ros2_ws" / "src" / "a2_arm_bridge" / "config" / "arm_params.yaml").read_text(encoding="utf-8")
for req_action in ("jog_joint_hold", "jog_xyz_hold"):
    if f'"{req_action}"' not in arm_logic_text:
        errors.append(f"ros2_ws/src/a2_arm_bridge/a2_arm_bridge/arm_logic.py: missing '{req_action}' arm action")
    if f'"{req_action}"' not in arm_web_text:
        errors.append(f"web_console/arm.py: missing '{req_action}' arm command")
for req_hold_param in ("jog_hold_timeout_sec", "jog_hold_max_tracking_error_rad", "jog_hold_max_tracking_error_m"):
    if req_hold_param not in arm_logic_text or req_hold_param not in arm_params_text:
        errors.append(f"a2_arm_bridge: missing {req_hold_param} (press-and-hold jog safeguard)")
if "jog_joint_hold" not in arm_html_text or "jog_xyz_hold" not in arm_html_text or "按住持续运动" not in arm_html_text:
    errors.append("web_console/static/index.html: missing press-and-hold jog control")

# The PiPER driver receives one command per 50 Hz control step, so its per-command callbacks must not
# log at INFO or above: that used to write ~17 lines per step (about 2.7 MB/min into arm.log while the
# arm moved). Per-command details stay available through debug().
piper_node_path = repo_root / "ros2_ws" / "src" / "piper" / "piper" / "piper_ctrl_single_node.py"
for func in ast.walk(ast.parse(piper_node_path.read_text(encoding="utf-8"))):
    if not isinstance(func, ast.FunctionDef) or func.name not in ("pos_callback", "joint_callback"):
        continue
    for node in ast.walk(func):
        if (
            isinstance(node, ast.Call)
            and isinstance(node.func, ast.Attribute)
            and node.func.attr in ("info", "warn", "warning", "error", "fatal", "exception")
            and isinstance(node.func.value, ast.Call)
            and isinstance(node.func.value.func, ast.Attribute)
            and node.func.value.func.attr == "get_logger"
        ):
            errors.append(
                f"ros2_ws/src/piper/piper/piper_ctrl_single_node.py:{node.lineno}: "
                f"{func.name}() logs at {node.func.attr} for every command (use debug)"
            )

# Verify deploy_to_a2.sh keeps mandatory field-asset rsync exclusions
deploy_text = (repo_root / "scripts" / "deploy_to_a2.sh").read_text(encoding="utf-8")
for req_excl in (
    "robots/a2/robot_calibration.yaml",
    "robots/a2/arm_presets.yaml",
    "robots/a2/.arm_presets.*.tmp",
    "customer_file/",
    "ros2_ws/src/map_planner/maps/*.pgm",
    "ros2_ws/src/map_planner/maps/*.yaml",
    "ros2_ws/src/odin_ros_driver/config/calib.yaml",
    "ros2_ws/src/odin_ros_driver/config/control_command.yaml.orig",
):
    if f"--exclude='{req_excl}'" not in deploy_text:
        errors.append(f"scripts/deploy_to_a2.sh: missing required rsync exclude --exclude='{req_excl}'")

# Verify install_odin_udev.sh & install_piper_can.sh persistent targets
udev_text = (repo_root / "scripts" / "install_odin_udev.sh").read_text(encoding="utf-8")
for req_udev in ("/etc/udev/rules.d/99-odin-usb.rules", "/etc/tmpfiles.d/odin-usb.conf", "usbfs_memory_mb"):
    if req_udev not in udev_text:
        errors.append(f"scripts/install_odin_udev.sh: missing required persistent target '{req_udev}'")

can_udev_text = (repo_root / "scripts" / "install_piper_can.sh").read_text(encoding="utf-8")
for req_can in ("/etc/udev/rules.d/99-piper-can.rules", "/etc/modules-load.d/gs_usb.conf", "can_piper"):
    if req_can not in can_udev_text:
        errors.append(f"scripts/install_piper_can.sh: missing required target '{req_can}'")

# Verify PiPER arm launch safety defaults (never auto-enable, wait gracefully on CAN loss)
arm_launch_text = (repo_root / "ros2_ws" / "src" / "a2_arm_bridge" / "launch" / "a2_arm.launch.py").read_text(encoding="utf-8")
for req_arm in ("'auto_enable': False", "'exit_on_can_loss': False"):
    if req_arm not in arm_launch_text:
        errors.append(f"a2_arm_bridge/launch/a2_arm.launch.py: missing safety default {req_arm}")

# Check sibling workspace dual-sync script for hardcoded host paths when present
sync_script = repo_root.parent / "sync_a2_remotes.sh"
if sync_script.is_file():
    for lineno, line in enumerate(sync_script.read_text(encoding="utf-8", errors="ignore").splitlines(), start=1):
        if host_path_re.search(line):
            errors.append(f"../sync_a2_remotes.sh:{lineno}: hardcoded host path found: {line.strip()}")

if errors:
    print("Static redline check failures:", file=sys.stderr)
    for err in errors:
        print(f"  - {err}", file=sys.stderr)
    sys.exit(1)
PY
  pass "Static redline scan clean (no hardcoded paths, FastDDS isolated, stand_on_start=false)"
}

check_scripts_and_yaml() {
  log "=== [3/5] Checking shell syntax, YAML validity & robot_profile.py schema ==="
  local scripts=(
    "${REPO_ROOT}/scripts/ons2_a2.sh"
    "${REPO_ROOT}/scripts/ons2_a2_stop.sh"
    "${REPO_ROOT}/scripts/ons2_a2_web.sh"
    "${REPO_ROOT}/scripts/a2_map.sh"
    "${REPO_ROOT}/scripts/deploy_to_a2.sh"
    "${REPO_ROOT}/scripts/install_odin_udev.sh"
    "${REPO_ROOT}/scripts/install_piper_can.sh"
    "${REPO_ROOT}/scripts/verify_a2.sh"
  )
  for script in "${scripts[@]}"; do
    [[ -f "${script}" ]] || fail "Missing script: ${script}"
    [[ -x "${script}" ]] || fail "Script is not executable (+x): ${script}"
    bash -n "${script}" || fail "bash -n syntax error in ${script}"
  done

  "${REPO_ROOT}/scripts/deploy_to_a2.sh" --help >/dev/null || fail "deploy_to_a2.sh --help failed"
  "${REPO_ROOT}/scripts/install_odin_udev.sh" --help >/dev/null || fail "install_odin_udev.sh --help failed"
  "${REPO_ROOT}/scripts/install_piper_can.sh" --help >/dev/null || fail "install_piper_can.sh --help failed"

  local tmp_help_dir
  tmp_help_dir="$(mktemp -d)"
  rmdir "${tmp_help_dir}"
  A2_LOG_DIR="${tmp_help_dir}" "${REPO_ROOT}/scripts/ons2_a2.sh" --help >/dev/null || fail "ons2_a2.sh --help failed"
  if [[ -e "${tmp_help_dir}" ]]; then
    rm -rf "${tmp_help_dir}"
    fail "ons2_a2.sh --help must not create A2_LOG_DIR"
  fi

  A2_LOG_DIR="${tmp_help_dir}" "${REPO_ROOT}/scripts/ons2_a2_web.sh" --help >/dev/null || fail "ons2_a2_web.sh --help failed"
  if [[ -e "${tmp_help_dir}" ]]; then
    rm -rf "${tmp_help_dir}"
    fail "ons2_a2_web.sh --help must not create A2_LOG_DIR"
  fi

  # Default start must bring up the hardware Odin1 + PiPER arm + web console, and RGB flags
  # must reach scripts/ons2_a2.sh untouched. docker/tmux are stubbed to prove --dry-run is side-effect free.
  local tmp_stub_dir web_dry
  tmp_stub_dir="$(mktemp -d)"
  for stub in docker tmux; do
    printf '#!/bin/sh\necho "%s must not be called by ons2_a2_web.sh --dry-run" >&2\nexit 99\n' "${stub}" > "${tmp_stub_dir}/${stub}"
    chmod +x "${tmp_stub_dir}/${stub}"
  done
  web_dry_run() { PATH="${tmp_stub_dir}:${PATH}" A2_LOG_DIR="${tmp_help_dir}" "${REPO_ROOT}/scripts/ons2_a2_web.sh" "$@"; }
  web_dry="$(web_dry_run start --dry-run)" || fail "ons2_a2_web.sh start --dry-run failed"
  [[ "${web_dry}" == "bash scripts/ons2_a2.sh --mapping --with-web --with-arm" ]] \
    || fail "ons2_a2_web.sh default must launch hardware Odin1 + arm + web console, got: ${web_dry}"
  web_dry="$(web_dry_run start --mock-odin --no-arm --dry-run)" \
    && [[ "${web_dry}" == "bash scripts/ons2_a2.sh --mapping --with-web --mock-odin" ]] \
    || fail "ons2_a2_web.sh --mock-odin/--no-arm not passed through as expected, got: ${web_dry}"
  web_dry="$(web_dry_run start --no-rgb --dry-run)" \
    && [[ "${web_dry}" == "bash scripts/ons2_a2.sh --mapping --with-web --no-rgb --with-arm" ]] \
    || fail "ons2_a2_web.sh must pass RGB flags through unchanged, got: ${web_dry}"
  if [[ -e "${tmp_help_dir}" ]]; then
    rm -rf "${tmp_help_dir}" "${tmp_stub_dir}"
    fail "ons2_a2_web.sh --dry-run must not create A2_LOG_DIR"
  fi
  rm -rf "${tmp_stub_dir}"

  # Verify a2_map.sh --help, --dry-run contracts (no ssh/rsync/docker), invalid flag guard, and offline convert smoke
  local map_stub_dir map_out_dir map_dry
  map_stub_dir="$(mktemp -d)"
  map_out_dir="$(mktemp -d)"
  rmdir "${map_out_dir}"
  for stub in ssh rsync docker; do
    printf '#!/bin/sh\necho "%s must not be called by a2_map.sh --dry-run" >&2\nexit 99\n' "${stub}" > "${map_stub_dir}/${stub}"
    chmod +x "${map_stub_dir}/${stub}"
  done
  a2_map_run() { PATH="${map_stub_dir}:${PATH}" "${REPO_ROOT}/scripts/a2_map.sh" "$@"; }

  a2_map_run --help >/dev/null || fail "a2_map.sh --help failed"
  map_dry="$(a2_map_run run unitree@192.168.1.4 --name smoke_olx --out-dir "${map_out_dir}" --dry-run)" \
    || fail "a2_map.sh run --dry-run failed"
  grep -q "mode          : olx" <<< "${map_dry}" || fail "a2_map.sh default mode must be olx"
  grep -q "recorddata=1" <<< "${map_dry}" || fail "a2_map.sh olx dry-run missing recorddata=1"
  grep -q -- "--mapping --with-web --with-rgb" <<< "${map_dry}" || fail "a2_map.sh olx dry-run missing launch flags"

  map_dry="$(a2_map_run start unitree@192.168.1.4 --mode online --no-rgb --name smoke_online --out-dir "${map_out_dir}" --dry-run)" \
    || fail "a2_map.sh start --mode online --dry-run failed"
  grep -q "mode          : online" <<< "${map_dry}" || fail "a2_map.sh online dry-run missing mode"
  grep -q "pointcloud_saver" <<< "${map_dry}" || fail "a2_map.sh online dry-run missing pointcloud_saver"
  grep -q -- "--lidar-height 0.0" <<< "${map_dry}" || fail "a2_map.sh online dry-run must default lidar-height=0.0"

  if a2_map_run start unitree@192.168.1.4 --mode olx --no-rgb --dry-run >/dev/null 2>&1; then
    rm -rf "${map_stub_dir}"
    fail "a2_map.sh must reject --no-rgb with --mode olx"
  fi
  for subcmd in finish pull status; do
    a2_map_run "${subcmd}" unitree@192.168.1.4 --name smoke_sub --out-dir "${map_out_dir}" --dry-run >/dev/null \
      || fail "a2_map.sh ${subcmd} --dry-run failed"
  done
  if [[ -e "${map_out_dir}" ]]; then
    rm -rf "${map_out_dir}" "${map_stub_dir}"
    fail "a2_map.sh --dry-run must not create --out-dir"
  fi

  local map_conv_dir
  map_conv_dir="$(mktemp -d)"
  cat > "${map_conv_dir}/sample.pcd" <<'PCD'
# .PCD v0.7
VERSION 0.7
FIELDS x y z
SIZE 4 4 4
TYPE F F F
COUNT 1 1 1
WIDTH 4
HEIGHT 1
VIEWPOINT 0 0 0 1 0 0 0
POINTS 4
DATA ascii
0.0 0.0 0.55
1.0 0.0 0.55
1.0 1.0 0.55
0.0 1.0 0.05
PCD
  printf 'BINMOCK' > "${map_conv_dir}/sample.bin"
  a2_map_run convert --pcd "${map_conv_dir}/sample.pcd" --bin "${map_conv_dir}/sample.bin" \
    --name demo_conv --out-dir "${map_conv_dir}/out" >/dev/null \
    || fail "a2_map.sh convert offline smoke failed"
  [[ -s "${map_conv_dir}/out/demo_conv.pgm" && -s "${map_conv_dir}/out/demo_conv.yaml" && -s "${map_conv_dir}/out/demo_conv.bin" ]] \
    || fail "a2_map.sh convert did not produce expected demo_conv.{pgm,yaml,bin}"
  rm -rf "${map_stub_dir}" "${map_conv_dir}"

  local ons2_help deploy_help
  ons2_help="$("${REPO_ROOT}/scripts/ons2_a2.sh" --help)"
  for flag in --no-rgb --with-rgb --with-arm --can-port --sim-arm; do
    grep -q -- "${flag}" <<< "${ons2_help}" || fail "ons2_a2.sh --help missing ${flag}"
  done
  deploy_help="$("${REPO_ROOT}/scripts/deploy_to_a2.sh" --help)"
  for flag in --setup-host --with-can --bootstrap --push-map --init-calib; do
    grep -q -- "${flag}" <<< "${deploy_help}" || fail "deploy_to_a2.sh --help missing ${flag}"
  done

  local sync_script="${REPO_ROOT}/../sync_a2_remotes.sh"
  if [[ -f "${sync_script}" ]]; then
    [[ -x "${sync_script}" ]] || fail "Workspace sync script is not executable (+x): ${sync_script}"
    bash -n "${sync_script}" || fail "bash -n syntax error in ${sync_script}"
    "${sync_script}" --help >/dev/null || fail "sync_a2_remotes.sh --help failed"
  fi

  python3 - "${REPO_ROOT}" <<'PY'
from pathlib import Path
import sys
import yaml

repo_root = Path(sys.argv[1])
sys.path.insert(0, str(repo_root / "scripts" / "lib"))
import robot_profile as rp  # noqa: E402

yaml_files = (
    list((repo_root / "docker" / "a2").glob("*.yml"))
    + list((repo_root / "robots" / "a2").rglob("*.yaml"))
    + list((repo_root / "robots" / "a2").glob("*.yaml.example"))
    + list((repo_root / "ros2_ws" / "src" / "a2_cmd_vel_bridge" / "config").glob("*.yaml"))
    + list((repo_root / "ros2_ws" / "src" / "a2_arm_bridge" / "config").glob("*.yaml"))
)
for yf in sorted(yaml_files):
    yaml.safe_load(yf.read_text(encoding="utf-8"))

profile_path = repo_root / "robots" / "a2" / "robot.yaml"
profile = rp.load_profile(profile_path)
assert profile.get("schema_version") == 1, f"Unexpected schema_version: {profile.get('schema_version')}"
assert profile.get("name") == "a2", f"Unexpected profile name: {profile.get('name')}"

sensor_mount = profile.get("geometry", {}).get("sensor_mount", {})
unsupported_rot = set(sensor_mount.keys()) & {"roll", "pitch"}
assert not unsupported_rot, f"sensor_mount contains unsupported keys in robot_profile.py: {unsupported_rot}"

mount_cfg = rp.sensor_mount_config(profile)
assert len(mount_cfg) >= 4
footprint = rp.footprint_parameters(profile)
assert footprint.get("footprint_length_m") == 0.82
assert footprint.get("footprint_width_m") == 0.44

neupan_cfg = rp.neupan_config_path(profile)
assert Path(neupan_cfg).is_file(), f"Missing NeuPAN config: {neupan_cfg}"
neupan_data = yaml.safe_load(Path(neupan_cfg).read_text(encoding="utf-8")) or {}
planner_rel = neupan_data.get("planner_config_file")
planner_path = Path(neupan_cfg).parent / str(planner_rel)
assert planner_path.is_file(), f"Missing NeuPAN planner config: {planner_path}"

bridge_args = rp.bridge_launch_arguments(profile, "ros2")
assert bridge_args.get("stand_on_start") == "false"
assert bridge_args.get("climb_gait_id") == "5"
assert bridge_args.get("default_gait_id") == "3"
assert rp.local_planner_backend(profile) == "neupan"
assert rp.global_planner_backend(profile) == "map_planner"
assert rp.bridge_launch_file(profile) is not None

arm_params_path = repo_root / "ros2_ws" / "src" / "a2_arm_bridge" / "config" / "arm_params.yaml"
arm_params = (yaml.safe_load(arm_params_path.read_text(encoding="utf-8")) or {}).get("a2_arm_bridge", {}).get("ros__parameters", {})
for req_arm_key in ("can_port", "joint_limits_min_rad", "joint_limits_max_rad", "workspace_min_xyz_m", "workspace_max_xyz_m"):
    assert req_arm_key in arm_params, f"Missing '{req_arm_key}' in arm_params.yaml"
assert len(arm_params["joint_limits_min_rad"]) == 6
assert len(arm_params["joint_limits_max_rad"]) == 6
assert arm_params.get("simulation_mode") is False
PY

  python3 "${REPO_ROOT}/scripts/lib/robot_profile.py" --neupan-config "${REPO_ROOT}/robots/a2/robot.yaml" >/dev/null
  python3 "${REPO_ROOT}/scripts/lib/robot_profile.py" --local-planner "${REPO_ROOT}/robots/a2/robot.yaml" >/dev/null
  python3 "${REPO_ROOT}/scripts/lib/robot_profile.py" --global-planner "${REPO_ROOT}/robots/a2/robot.yaml" >/dev/null
  python3 "${REPO_ROOT}/scripts/lib/robot_profile.py" --mission-args "${REPO_ROOT}/robots/a2/robot.yaml" >/dev/null

  if [[ "${SKIP_BUILD}" -eq 1 ]] && python3 -c "import pytest" >/dev/null 2>&1; then
    (
      cd "${REPO_ROOT}"
      python3 -m pytest web_console/tests/test_arm.py -q
    ) || fail "web_console/tests/test_arm.py failed in quick mode"
  fi
  pass "Shell scripts, YAML files & robot_profile.py schema checks passed"
}

verify_ldd_for_mode() {
  local mode="$1"
  local bin_path="${ROS2_WS}/install/a2_cmd_vel_bridge/lib/a2_cmd_vel_bridge/a2_cmd_vel_bridge"
  [[ -x "${bin_path}" ]] || fail "Built binary missing: ${bin_path}"

  local ldd_out
  ldd_out="$(ldd "${bin_path}")"
  if echo "${ldd_out}" | grep -q "not found"; then
    echo "${ldd_out}" | grep "not found" >&2
    fail "Missing shared libraries in ${bin_path} (SIMULATION_MODE=${mode})"
  fi

  if [[ "${mode}" == "OFF" ]]; then
    echo "${ldd_out}" | grep -q "libddsc.so" || fail "SIMULATION_MODE=OFF binary does not link libddsc.so"
    echo "${ldd_out}" | grep -q "libddscxx.so" || fail "SIMULATION_MODE=OFF binary does not link libddscxx.so"
  else
    if echo "${ldd_out}" | grep -Eq "libddsc|unitree"; then
      echo "${ldd_out}" | grep -E "libddsc|unitree" >&2
      fail "SIMULATION_MODE=ON binary must not link CycloneDDS/unitree_sdk2 libs"
    fi
  fi
}

verify_test_results() {
  local mode="$1"
  shift
  local pkg
  for pkg in "$@"; do
    local res_dir="${ROS2_WS}/build/${pkg}"
    local summary
    summary="$(cd "${ROS2_WS}" && colcon test-result --test-result-base "${res_dir}" --verbose)"
    echo "${summary}"
    python3 - "${pkg}" "${mode}" "${summary}" <<'PY'
import re
import sys

pkg, mode, text = sys.argv[1:4]
m = re.search(r"Summary:\s+(\d+)\s+tests,\s+(\d+)\s+errors,\s+(\d+)\s+failures,\s+(\d+)\s+skipped", text)
if not m:
    print(f"Could not parse colcon test-result summary for {pkg} ({mode})", file=sys.stderr)
    sys.exit(1)
tests, errors, failures, skipped = map(int, m.groups())
if tests <= 0 or errors != 0 or failures != 0 or skipped != 0:
    print(
        f"Test gate failed for {pkg} (SIMULATION_MODE={mode}): "
        f"tests={tests}, errors={errors}, failures={failures}, skipped={skipped}",
        file=sys.stderr,
    )
    sys.exit(1)
PY
  done
}

ensure_base_packages_built() {
  source_ros2_env 0
  local missing=() pkg
  for pkg in nav_interfaces ons2_bringup; do
    if [[ ! -d "${ROS2_WS}/install/${pkg}" ]]; then
      missing+=("${pkg}")
    fi
  done
  if [[ ${#missing[@]} -eq 0 ]]; then
    if (
      source_ros2_env 1
      python3 -c "import nav_interfaces.msg" >/dev/null 2>&1
    ); then
      return 0
    fi
    missing+=(nav_interfaces)
  fi

  log "=== [4/5] Building prerequisite workspace packages: ${missing[*]} ==="
  (
    cd "${ROS2_WS}"
    colcon build --symlink-install --packages-select "${missing[@]}"
  ) || fail "Failed to build prerequisite packages: ${missing[*]}"
}

run_mode_build_and_test() {
  local mode="$1"
  log "=== [4/5] Building & testing (SIMULATION_MODE=${mode}) ==="
  source_ros2_env 0

  (
    cd "${ROS2_WS}"
    colcon build --symlink-install \
      --packages-select a2_cmd_vel_bridge inspection_hook piper_msgs piper a2_arm_bridge \
      --cmake-clean-cache --cmake-args "-DSIMULATION_MODE=${mode}"
  ) || fail "colcon build failed (SIMULATION_MODE=${mode})"

  verify_ldd_for_mode "${mode}"

  (
    source_ros2_env 1
    cd "${ROS2_WS}"
    colcon test --packages-select a2_cmd_vel_bridge inspection_hook a2_arm_bridge --event-handlers console_direct+
  ) || fail "colcon test failed (SIMULATION_MODE=${mode})"

  verify_test_results "${mode}" a2_cmd_vel_bridge inspection_hook a2_arm_bridge

  if python3 -c "import pytest" >/dev/null 2>&1; then
    (
      cd "${REPO_ROOT}"
      python3 -m pytest web_console/tests -q
    ) || fail "web_console pytest suite failed"
  fi

  if [[ "${mode}" == "ON" ]]; then
    local smoke_log rc=0
    smoke_log="$(mktemp)"
    set +e
    (
      source_ros2_env 1
      timeout 2 ros2 run a2_cmd_vel_bridge a2_cmd_vel_bridge --ros-args -p simulation_mode:=true >"${smoke_log}" 2>&1
    )
    rc=$?
    set -e
    cat "${smoke_log}"
    if [[ "${rc}" -ne 0 && "${rc}" -ne 124 ]]; then
      rm -f "${smoke_log}"
      fail "Simulation runtime smoke exited unexpectedly with code ${rc}"
    fi
    grep -q "Initialized simulated Unitree A2 SDK" "${smoke_log}" || {
      rm -f "${smoke_log}"
      fail "Simulation runtime smoke did not initialize SimChassisSdk"
    }
    rm -f "${smoke_log}"

    local arm_smoke_log arm_rc=0
    arm_smoke_log="$(mktemp)"
    set +e
    (
      source_ros2_env 1
      timeout 2 ros2 run a2_arm_bridge a2_arm_bridge --ros-args -p simulation_mode:=true >"${arm_smoke_log}" 2>&1
    )
    arm_rc=$?
    set -e
    cat "${arm_smoke_log}"
    if [[ "${arm_rc}" -ne 0 && "${arm_rc}" -ne 124 ]]; then
      rm -f "${arm_smoke_log}"
      fail "a2_arm_bridge simulation smoke exited unexpectedly with code ${arm_rc}"
    fi
    grep -q "a2_arm_bridge started:.*sim=True" "${arm_smoke_log}" || {
      rm -f "${arm_smoke_log}"
      fail "a2_arm_bridge simulation smoke did not start in simulation mode"
    }
    rm -f "${arm_smoke_log}"
  fi

  pass "SIMULATION_MODE=${mode} build, ldd, colcon test (0 skipped/failures) verified"
}

check_bringup_launch() {
  log "=== [5/5] Verifying ons2_bringup/launch/bringup.launch.py resolution ==="
  source_ros2_env 1

  python3 - "${REPO_ROOT}" <<'PY'
import os
from pathlib import Path
import sys
import launch
from ament_index_python.packages import get_package_share_directory
from launch.launch_description_sources import PythonLaunchDescriptionSource

repo_root = Path(sys.argv[1])
profile_path = str(repo_root / "robots" / "a2" / "robot.yaml")
src = os.path.join(get_package_share_directory("ons2_bringup"), "launch", "bringup.launch.py")
ld = PythonLaunchDescriptionSource(src).get_launch_description(launch.LaunchContext())

ctx = launch.LaunchContext()
ctx.launch_configurations["profile"] = profile_path

includes = {}
node_execs = []
for entity in ld.entities:
    if isinstance(entity, launch.actions.DeclareLaunchArgument):
        entity.visit(ctx)
    elif isinstance(entity, launch.actions.OpaqueFunction):
        for act in entity.execute(ctx):
            if isinstance(act, launch.actions.IncludeLaunchDescription):
                lds = act.launch_description_source
                lds.get_launch_description(ctx)
                loc_str = str(lds.location)
                args = {}
                for k, v in act.launch_arguments:
                    if isinstance(v, list):
                        args[k] = "".join(item.perform(ctx) if hasattr(item, "perform") else str(item) for item in v)
                    elif hasattr(v, "perform"):
                        args[k] = v.perform(ctx)
                    else:
                        args[k] = str(v)
                includes[os.path.basename(loc_str)] = args
            elif hasattr(act, "_Node__node_executable"):
                node_execs.append(getattr(act, "_Node__node_executable"))

for expected_exec in ("static_transform_publisher", "pointcloud_to_laserscan_node", "sliding_map_node", "map_planner_node"):
    assert expected_exec in node_execs, f"Missing expected node in bringup.launch.py: {expected_exec} (got {node_execs})"

assert "a2_control.launch.py" in includes, f"a2_control.launch.py not included by bringup.launch.py: {list(includes)}"
bridge_args = includes["a2_control.launch.py"]
expected_bridge = {
    "cmd_vel_topic": "/cmd_vel",
    "network_interface": "auto",
    "stand_on_start": "false",
    "simulation_mode": "false",
    "climb_gait_id": "5",
    "default_gait_id": "3",
}
for k, v in expected_bridge.items():
    assert bridge_args.get(k) == v, f"bringup bridge arg mismatch for {k}: {bridge_args.get(k)!r} != {v!r}"

neupan_includes = [name for name, args in includes.items() if "config_file" in args]
assert neupan_includes, f"No local planner include found in bringup.launch.py: {includes}"
cfg_path = includes[neupan_includes[0]]["config_file"]
assert cfg_path.endswith("robots/a2/neupan/config.yaml"), f"Unexpected neupan config path: {cfg_path}"
print("Resolved nodes:", node_execs)
print("Resolved a2_control.launch.py args:", bridge_args)

# Also verify a2_arm.launch.py contract resolution (both simulation_mode=false and true)
arm_launch = os.path.join(get_package_share_directory("a2_arm_bridge"), "launch", "a2_arm.launch.py")
arm_ld = PythonLaunchDescriptionSource(arm_launch).get_launch_description(launch.LaunchContext())
arm_arg_names = [e.name for e in arm_ld.entities if hasattr(e, "name")]
for req_arg in ("simulation_mode", "can_port", "piper_ns", "gripper_exist", "params_file"):
    assert req_arg in arm_arg_names, f"Missing launch argument '{req_arg}' in a2_arm.launch.py"
PY

  pass "ons2_bringup & a2_arm Launch contract resolution verified"
}

main() {
  check_git_boundaries
  check_static_redlines
  check_scripts_and_yaml

  if [[ "${SKIP_BUILD}" -eq 0 ]]; then
    ensure_base_packages_built
    if [[ "${SIM_ONLY}" -eq 0 ]]; then
      run_mode_build_and_test OFF
    else
      log "=== [4/5] --sim-only set: skipping SIMULATION_MODE=OFF ==="
    fi
    run_mode_build_and_test ON
  else
    log "=== [4/5] --quick/--skip-build set: skipping colcon build & test ==="
  fi

  check_bringup_launch
  echo "[verify_a2] ALL GATES PASSED (${PASS_COUNT} stages verified)."
}

main "$@"
