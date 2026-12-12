#!/usr/bin/env bash
#   ./netem_show.sh [iface]   不带参数时列出所有网卡的 qdisc
if [[ -n "${1:-}" ]]; then tc qdisc show dev "$1"; else tc qdisc show; fi
