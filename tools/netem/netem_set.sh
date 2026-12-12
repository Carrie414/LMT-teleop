#!/usr/bin/env bash
# 在指定网卡的出口方向加人为延迟（tc netem）
#   sudo ./netem_set.sh <iface> <delay_ms> [jitter_ms] [loss_pct]
# 例：sudo ./netem_set.sh enp3s0 25            # 单向 25 ms
#     sudo ./netem_set.sh enp3s0 25 5 0.5      # 25±5 ms，丢包 0.5 %
#
# 注意：
#  * netem 只延迟“出口”流量 -> 两台机器都要在各自连 LAN 的网卡上设同样的值，才是对称的双向延迟
#  * 不要在 lo 上加：会影响本机 ROS 2 通信（脚本直接拒绝）
#  * 加 jitter 时 netem 默认会让包乱序，这正是要测的现象之一（SeqTracker 会统计乱序包）
set -euo pipefail
IFACE=${1:?usage: netem_set.sh <iface> <delay_ms> [jitter_ms] [loss_pct]}
DELAY=${2:?delay_ms required}
JITTER=${3:-0}
LOSS=${4:-0}

if [[ "$IFACE" == "lo" ]]; then
  echo "refusing to add netem on lo (would delay local ROS 2 traffic)" >&2
  exit 1
fi
if ! ip link show "$IFACE" >/dev/null 2>&1; then
  echo "no such interface: $IFACE  (see: ip -br link)" >&2
  exit 1
fi

tc qdisc del dev "$IFACE" root 2>/dev/null || true
if [[ "$DELAY" == "0" && "$JITTER" == "0" && "$LOSS" == "0" ]]; then
  echo "[netem] $IFACE: cleared (0 ms)"
  exit 0
fi
ARGS=(delay "${DELAY}ms")
if [[ "$JITTER" != "0" ]]; then ARGS+=("${JITTER}ms" distribution normal); fi
if [[ "$LOSS" != "0" ]]; then ARGS+=(loss "${LOSS}%"); fi
# limit 加大：200 ms × 1 kHz = 200 个包在队列里，默认 1000 足够，但加 jitter/多流时留余量
tc qdisc add dev "$IFACE" root netem "${ARGS[@]}" limit 10000
echo "[netem] $IFACE: $(tc qdisc show dev "$IFACE")"
