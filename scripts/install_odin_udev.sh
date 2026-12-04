#!/usr/bin/env bash
# Install persistent ODIN1 USB permissions, disable USB autosuspend on ODIN1 and its parent hub,
# and persist usbcore.usbfs_memory_mb via systemd-tmpfiles on the Unitree A2 PC3 host.

set -euo pipefail

VID="2207"
PID="0019"
HUB_VID="0bda"
HUB_PID="0411"
USBFS_MB="128"
RULE_FILE="/etc/udev/rules.d/99-odin-usb.rules"
TMPFILES_FILE="/etc/tmpfiles.d/odin-usb.conf"

usage() {
  cat <<EOF
Usage: $0 [--vid HEX] [--pid HEX] [--hub-vid HEX] [--hub-pid HEX] [--usbfs-mb INT]

Installs persistent USB settings on the PC3 host so odin_ros_driver inside Docker
or non-root shells can access ODIN1 reliably over USB 3.0:
  1. ${RULE_FILE}: sets 0666/plugdev permissions and power/control=on for ODIN1
     and its parent USB 3.0 hub (default Realtek ${HUB_VID}:${HUB_PID}, plus auto-detected parent).
  2. ${TMPFILES_FILE}: sets /sys/module/usbcore/parameters/usbfs_memory_mb=${USBFS_MB}
     at boot via systemd-tmpfiles (Jetson L4T compiles usbcore built-in, ignoring modprobe.d).

Options:
  --vid HEX       ODIN1 USB vendor ID (default: ${VID})
  --pid HEX       ODIN1 USB product ID (default: ${PID})
  --hub-vid HEX   Parent USB hub vendor ID (default: ${HUB_VID})
  --hub-pid HEX   Parent USB hub product ID (default: ${HUB_PID})
  --usbfs-mb INT  usbfs memory limit in MB; 0 skips tmpfiles setup (default: ${USBFS_MB})
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --vid)
      [[ $# -ge 2 ]] || { echo "Missing value for --vid" >&2; exit 1; }
      VID="$2"
      shift 2
      ;;
    --pid)
      [[ $# -ge 2 ]] || { echo "Missing value for --pid" >&2; exit 1; }
      PID="$2"
      shift 2
      ;;
    --hub-vid)
      [[ $# -ge 2 ]] || { echo "Missing value for --hub-vid" >&2; exit 1; }
      HUB_VID="$2"
      shift 2
      ;;
    --hub-pid)
      [[ $# -ge 2 ]] || { echo "Missing value for --hub-pid" >&2; exit 1; }
      HUB_PID="$2"
      shift 2
      ;;
    --usbfs-mb)
      [[ $# -ge 2 ]] || { echo "Missing value for --usbfs-mb" >&2; exit 1; }
      USBFS_MB="$2"
      shift 2
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      echo "Unknown option: $1" >&2
      usage
      exit 1
      ;;
  esac
done

[[ "${USBFS_MB}" =~ ^[0-9]+$ ]] || { echo "Invalid --usbfs-mb value: ${USBFS_MB}" >&2; exit 1; }

VID_LC="${VID,,}"
PID_LC="${PID,,}"
HUB_VID_LC="${HUB_VID,,}"
HUB_PID_LC="${HUB_PID,,}"

SUDO=""
if [[ "${EUID}" -ne 0 ]]; then
  SUDO="sudo"
fi

# Collect unique parent hub VID:PID pairs (explicit default + any auto-detected parent of connected ODIN1).
HUB_PAIRS=("${HUB_VID_LC}:${HUB_PID_LC}")
for dev_dir in /sys/bus/usb/devices/*; do
  [[ -f "${dev_dir}/idVendor" && -f "${dev_dir}/idProduct" ]] || continue
  v="$(tr '[:upper:]' '[:lower:]' < "${dev_dir}/idVendor")"
  p="$(tr '[:upper:]' '[:lower:]' < "${dev_dir}/idProduct")"
  if [[ "${v}" == "${VID_LC}" && "${p}" == "${PID_LC}" ]]; then
    real_dev="$(readlink -f "${dev_dir}")"
    parent_dir="$(dirname "${real_dev}")"
    if [[ -f "${parent_dir}/idVendor" && -f "${parent_dir}/idProduct" ]]; then
      hv="$(tr '[:upper:]' '[:lower:]' < "${parent_dir}/idVendor")"
      hp="$(tr '[:upper:]' '[:lower:]' < "${parent_dir}/idProduct")"
      pair="${hv}:${hp}"
      # Skip Linux root hubs (1d6b:*); only tune physical external/board hubs.
      if [[ "${hv}" != "1d6b" ]]; then
        seen=0
        for existing in "${HUB_PAIRS[@]}"; do
          [[ "${existing}" == "${pair}" ]] && seen=1 && break
        done
        [[ "${seen}" -eq 0 ]] && HUB_PAIRS+=("${pair}")
      fi
    fi
  fi
done

RULES_TEXT="SUBSYSTEM==\"usb\", ACTION==\"add|change\", ATTR{idVendor}==\"${VID_LC}\", ATTR{idProduct}==\"${PID_LC}\", MODE=\"0666\", GROUP=\"plugdev\", TEST==\"power/control\", ATTR{power/control}=\"on\""
for pair in "${HUB_PAIRS[@]}"; do
  hv="${pair%%:*}"
  hp="${pair#*:}"
  RULES_TEXT+=$'\n'"SUBSYSTEM==\"usb\", ACTION==\"add|change\", ATTR{idVendor}==\"${hv}\", ATTR{idProduct}==\"${hp}\", TEST==\"power/control\", ATTR{power/control}=\"on\""
done

echo "[install_odin_udev] Writing ${RULE_FILE}:"
printf '%s\n' "${RULES_TEXT}" | sed 's/^/  /'
printf '%s\n' "${RULES_TEXT}" | ${SUDO} tee "${RULE_FILE}" >/dev/null

if [[ "${USBFS_MB}" -gt 0 ]]; then
  TMPFILES_TEXT="# Persist usbfs_memory_mb across reboots (Jetson L4T compiles usbcore built-in, ignoring modprobe.d)"$'\n'"w /sys/module/usbcore/parameters/usbfs_memory_mb - - - - ${USBFS_MB}"
  echo "[install_odin_udev] Writing ${TMPFILES_FILE} (usbfs_memory_mb=${USBFS_MB})..."
  printf '%s\n' "${TMPFILES_TEXT}" | ${SUDO} tee "${TMPFILES_FILE}" >/dev/null
  if command -v systemd-tmpfiles >/dev/null 2>&1; then
    ${SUDO} systemd-tmpfiles --create "${TMPFILES_FILE}"
  elif [[ -w /sys/module/usbcore/parameters/usbfs_memory_mb ]] || [[ -n "${SUDO}" ]]; then
    printf '%s\n' "${USBFS_MB}" | ${SUDO} tee /sys/module/usbcore/parameters/usbfs_memory_mb >/dev/null
  fi
fi

echo "[install_odin_udev] Reloading udev rules..."
${SUDO} udevadm control --reload-rules
for pair in "${HUB_PAIRS[@]}"; do
  hv="${pair%%:*}"
  hp="${pair#*:}"
  ${SUDO} udevadm trigger --action=change --subsystem-match=usb \
    --attr-match="idVendor=${hv}" --attr-match="idProduct=${hp}" || true
done
${SUDO} udevadm trigger --action=change --subsystem-match=usb \
  --attr-match="idVendor=${VID_LC}" --attr-match="idProduct=${PID_LC}" || true

if [[ -r /sys/module/usbcore/parameters/usbfs_memory_mb ]]; then
  echo "[install_odin_udev] usbfs_memory_mb=$(cat /sys/module/usbcore/parameters/usbfs_memory_mb)"
fi

if command -v lsusb >/dev/null 2>&1; then
  echo "[install_odin_udev] Connected matching USB devices:"
  lsusb -d "${VID_LC}:${PID_LC}" || echo "  (none detected right now; replug ODIN1 if already connected)"
fi

for dev_dir in /sys/bus/usb/devices/*; do
  [[ -f "${dev_dir}/idVendor" && -f "${dev_dir}/idProduct" ]] || continue
  v="$(tr '[:upper:]' '[:lower:]' < "${dev_dir}/idVendor")"
  p="$(tr '[:upper:]' '[:lower:]' < "${dev_dir}/idProduct")"
  if [[ "${v}" == "${VID_LC}" && "${p}" == "${PID_LC}" ]]; then
    spd="$(cat "${dev_dir}/speed" 2>/dev/null || echo "0")"
    pwr="$(cat "${dev_dir}/power/control" 2>/dev/null || echo "unknown")"
    echo "[install_odin_udev] Detected ${VID_LC}:${PID_LC} at $(basename "${dev_dir}") speed=${spd}M power/control=${pwr}"
    if [[ "${spd}" -lt 5000 ]] 2>/dev/null; then
      echo "[install_odin_udev][WARN] ODIN1 is running at ${spd}M (USB 2.0), not 5000M (USB 3.0)."
      echo "[install_odin_udev][WARN] Check cable/port (must be USB 3.0) before high-rate SLAM mapping or save_map."
    fi
  fi
done

echo "[install_odin_udev] Done."
