#!/usr/bin/env bash
# =============================================================================
# Install persistent SocketCAN gs_usb driver & udev rule for AgileX PiPER arm
# on Unitree A2 PC3 (USB-to-CAN adapter 1d50:606f -> interface 'can_piper' @ 1 Mbps).
#
# Usage:
#   sudo bash scripts/install_piper_can.sh [--vid 1d50] [--pid 606f] [--ifname can_piper] [--bitrate 1000000]
# =============================================================================

set -euo pipefail

VID="1d50"
PID="606f"
IFNAME="can_piper"
BITRATE="1000000"
KERNEL_TAG="v5.15.185"

usage() {
  cat <<EOF
Usage: sudo bash $0 [options]

Builds/loads gs_usb.ko if absent on Jetson L4T and creates persistent udev +
modules-load rules so the AgileX PiPER USB-to-CAN adapter binds reliably as
'${IFNAME}' at 1 Mbps without conflicting with onboard Jetson mttcan (can0).

Options:
  --vid HEX        USB Vendor ID (default: 1d50)
  --pid HEX        USB Product ID (default: 606f)
  --ifname NAME    Target SocketCAN netdev name (default: can_piper)
  --bitrate BPS    CAN bitrate in bps (default: 1000000)
  -h, --help       Show this help message
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --vid) VID="$2"; shift 2 ;;
    --pid) PID="$2"; shift 2 ;;
    --ifname) IFNAME="$2"; shift 2 ;;
    --bitrate) BITRATE="$2"; shift 2 ;;
    -h|--help) usage; exit 0 ;;
    *) echo "Unknown option: $1" >&2; usage; exit 1 ;;
  esac
done

if [[ "${EUID}" -ne 0 ]]; then
  echo "[install_piper_can][FAIL] Please run as root: sudo bash $0" >&2
  exit 1
fi

KVER="$(uname -r)"
DST_DIR="/lib/modules/${KVER}/updates/drivers/net/can/usb"
RULE_FILE="/etc/udev/rules.d/99-piper-can.rules"
MOD_LOAD_FILE="/etc/modules-load.d/gs_usb.conf"

if ! modinfo gs_usb >/dev/null 2>&1; then
  echo "[install_piper_can] gs_usb module missing for ${KVER}; building out-of-tree module..."
  BUILD_DIR="$(mktemp -d)"
  trap 'rm -rf "${BUILD_DIR}"' EXIT
  KDIR="/lib/modules/${KVER}/build"
  [[ -d "${KDIR}" ]] || { echo "[install_piper_can][FAIL] Missing kernel headers at ${KDIR}" >&2; exit 1; }

  PREBUILT_C="${HOME}/gs_usb_build/gs_usb.c"
  if [[ -f "${PREBUILT_C}" ]]; then
    cp "${PREBUILT_C}" "${BUILD_DIR}/gs_usb.c"
  else
    curl -sSfL "https://raw.githubusercontent.com/gregkh/linux/${KERNEL_TAG}/drivers/net/can/usb/gs_usb.c" \
      -o "${BUILD_DIR}/gs_usb.c" \
      || curl -sSfL "https://git.kernel.org/pub/scm/linux/kernel/git/stable/linux.git/plain/drivers/net/can/usb/gs_usb.c?h=${KERNEL_TAG}" \
      -o "${BUILD_DIR}/gs_usb.c"
  fi
  cat > "${BUILD_DIR}/Makefile" <<'MK'
obj-m += gs_usb.o
KDIR := /lib/modules/$(shell uname -r)/build

all:
	$(MAKE) -C $(KDIR) M=$(PWD) modules
MK
  make -C "${KDIR}" M="${BUILD_DIR}" modules
  install -d "${DST_DIR}"
  install -m 0644 "${BUILD_DIR}/gs_usb.ko" "${DST_DIR}/gs_usb.ko"
  depmod -a "${KVER}"
else
  echo "[install_piper_can] gs_usb module already available for ${KVER}."
fi

printf "gs_usb\n" > "${MOD_LOAD_FILE}"

cat > "${RULE_FILE}" <<EOF
# Disable USB autosuspend for AgileX PiPER USB-to-CAN adapter (${VID}:${PID})
ACTION=="add|change", SUBSYSTEM=="usb", ATTR{idVendor}=="${VID}", ATTR{idProduct}=="${PID}", TEST=="power/control", ATTR{power/control}="on"

# Bind USB-to-CAN adapter to fixed name ${IFNAME} at ${BITRATE} bps
ACTION=="add", SUBSYSTEM=="net", ATTRS{idVendor}=="${VID}", ATTRS{idProduct}=="${PID}", NAME="${IFNAME}", RUN+="/bin/sh -c '/sbin/ip link set ${IFNAME} down 2>/dev/null || true; /sbin/ip link set ${IFNAME} type can bitrate ${BITRATE} restart-ms 100 && /sbin/ip link set ${IFNAME} up'"
EOF

echo "[install_piper_can] Reloading udev and loading gs_usb..."
modprobe -r gs_usb 2>/dev/null || true
udevadm control --reload-rules
modprobe gs_usb
udevadm trigger --subsystem-match=usb --attr-match=idVendor="${VID}" --attr-match=idProduct="${PID}" --action=change || true
udevadm settle --timeout=5 || true

if ! ip link show "${IFNAME}" >/dev/null 2>&1; then
  for iface in $(ip -br link show type can 2>/dev/null | awk '{print $1}'); do
    drv="$(ethtool -i "${iface}" 2>/dev/null | awk -F': ' '/^driver:/{print $2}' || true)"
    if [[ "${drv}" == "gs_usb" ]]; then
      ip link set "${iface}" down 2>/dev/null || true
      ip link set "${iface}" name "${IFNAME}"
      break
    fi
  done
fi

if ip link show "${IFNAME}" >/dev/null 2>&1; then
  if ! ip link show "${IFNAME}" | grep -q "UP"; then
    ip link set "${IFNAME}" type can bitrate "${BITRATE}" restart-ms 100
    ip link set "${IFNAME}" up
  fi
  ip -details link show "${IFNAME}"
  echo "[install_piper_can] OK: ${IFNAME} is UP @ ${BITRATE} bps."
else
  echo "[install_piper_can][WARN] gs_usb installed, but USB-to-CAN (${VID}:${PID}) is not plugged in yet."
fi
