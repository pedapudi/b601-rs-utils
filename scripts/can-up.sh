#!/usr/bin/env bash
# can-up.sh: bring up the SocketCAN interface used by the Seeed B601-RS arm.
#
# Usage:
#   scripts/can-up.sh [up|down|status] [options]     (default action: up)
#
# Options:
#   -i IFACE    CAN interface            (default: can0)
#   -b BITRATE  bitrate in bit/s         (default: 1000000)
#   -q QLEN     txqueuelen               (default: 1000; the kernel default of 10 causes ENOBUFS drops)
#   -r MS       restart-ms after bus-off (default: 100; 0 = stay bus-off until manually restarted)
#   -e          also turn on bus-error reporting, if the adapter supports it
#               (makes every bus error visible to `candump -e`; noisier, useful when debugging)
#   -h          show this help
#
# This only configures and raises the link. It never transmits a CAN frame.
# Needs root for up/down; re-runs itself under sudo when needed.

set -euo pipefail

IFACE=can0
BITRATE=1000000
QLEN=1000
RESTART_MS=100
BERR=0
ACTION=up
ORIG_ARGS=("$@")

die()  { echo "error: $*" >&2; exit 1; }
warn() { echo "warning: $*" >&2; }
usage() { sed -n '2,/^$/{s/^# \{0,1\}//;p}' "$0"; }

is_action() { [[ ${1:-} == up || ${1:-} == down || ${1:-} == status ]]; }

if is_action "${1:-}"; then ACTION=$1; shift; fi
while getopts ":i:b:q:r:eh" opt; do
  case $opt in
    i) IFACE=$OPTARG ;;
    b) BITRATE=$OPTARG ;;
    q) QLEN=$OPTARG ;;
    r) RESTART_MS=$OPTARG ;;
    e) BERR=1 ;;
    h) usage; exit 0 ;;
    :) die "option -$OPTARG needs a value (see -h)" ;;
    *) die "unknown option -$OPTARG (see -h)" ;;
  esac
done
shift $((OPTIND - 1))
if is_action "${1:-}"; then ACTION=$1; shift; fi
[[ $# -eq 0 ]] || die "unexpected argument: $1 (see -h)"

for v in BITRATE QLEN RESTART_MS; do
  [[ ${!v} =~ ^[0-9]+$ ]] || die "$v must be a non-negative integer, got '${!v}'"
done

# up/down need CAP_NET_ADMIN.
if [[ $ACTION != status && $EUID -ne 0 ]]; then
  exec sudo -- "$(readlink -f "$0")" "${ORIG_ARGS[@]}"
fi

# Make sure the interface exists and is a CAN interface.
if ! ip link show "$IFACE" &>/dev/null; then
  if [[ $EUID -eq 0 ]]; then
    modprobe peak_usb 2>/dev/null || true
    udevadm settle 2>/dev/null || true
  fi
  if ! ip link show "$IFACE" &>/dev/null; then
    echo "CAN interfaces present:" >&2
    ip -br link show type can >&2 || true
    die "$IFACE not found. Is the USB-CAN adapter plugged in? (check: lsusb | grep -i 0c72)"
  fi
fi
ip -details link show "$IFACE" | grep -q 'link/can' || die "$IFACE is not a CAN interface"

field() {  # field <regex-before-value> <value-charset>: first match in `ip -details link show`
  ip -details link show "$IFACE" | sed -n "s/.*$1\([$2]*\).*/\1/p" | head -n1
}
link_is_up() { ip link show "$IFACE" | grep -Eq '<([^>]*,)?UP[,>]'; }

summary() {
  local state bitrate sp qlen up=down
  state=$(field 'can state ' 'A-Z-')
  bitrate=$(field '[[:space:]]bitrate ' '0-9')
  sp=$(field 'sample-point ' '0-9.')
  qlen=$(field '[[:space:]]qlen ' '0-9')
  link_is_up && up=up
  printf '%s: link %s, can state %s, bitrate %s, sample-point %s, txqueuelen %s\n' \
    "$IFACE" "$up" "${state:-?}" "${bitrate:-unset}" "${sp:-?}" "${qlen:-?}"
}

case $ACTION in
  status)
    summary
    echo
    ip -details -statistics link show "$IFACE"
    exit 0
    ;;
  down)
    ip link set "$IFACE" down
    summary
    exit 0
    ;;
esac

# ACTION=up. Load the CAN protocol core first: until a CAN socket module is
# loaded, the kernel discards every received frame and counts it in rx_dropped,
# which makes the drop counter look like packet loss.
modprobe can_raw 2>/dev/null || warn "could not load can_raw"

# Bit timing can only be changed while the link is down.
ip link set "$IFACE" down

can_args=(bitrate "$BITRATE" restart-ms "$RESTART_MS")
if (( BERR )); then
  if ! ip link set "$IFACE" type can "${can_args[@]}" berr-reporting on 2>/dev/null; then
    warn "adapter refused berr-reporting; continuing without it"
    ip link set "$IFACE" type can "${can_args[@]}"
  fi
else
  ip link set "$IFACE" type can "${can_args[@]}"
fi

ip link set "$IFACE" txqueuelen "$QLEN"
ip link set "$IFACE" up

# Verify what the kernel actually applied.
sleep 0.2
summary
fail=0
link_is_up || { warn "$IFACE did not come up"; fail=1; }
state=$(field 'can state ' 'A-Z-')
[[ $state == ERROR-ACTIVE ]] || { warn "can state is '$state', expected ERROR-ACTIVE (check bitrate, wiring, termination, arm power)"; fail=1; }
actual=$(field '[[:space:]]bitrate ' '0-9')
[[ $actual == "$BITRATE" ]] || warn "requested bitrate $BITRATE but kernel applied ${actual:-none}"
qlen=$(field '[[:space:]]qlen ' '0-9')
[[ $qlen == "$QLEN" ]] || warn "requested txqueuelen $QLEN but got ${qlen:-?}"

if ! command -v candump &>/dev/null; then
  echo "tip: install can-utils for candump/cansend: sudo apt install can-utils"
else
  echo "watch traffic and errors with: candump -td -e -x $IFACE"
fi
exit "$fail"
