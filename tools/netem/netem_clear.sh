#!/usr/bin/env bash
#   sudo ./netem_clear.sh <iface>
set -euo pipefail
IFACE=${1:?usage: netem_clear.sh <iface>}
tc qdisc del dev "$IFACE" root 2>/dev/null || true
echo "[netem] $IFACE: $(tc qdisc show dev "$IFACE")"
