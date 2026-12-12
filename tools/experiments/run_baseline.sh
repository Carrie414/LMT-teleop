#!/usr/bin/env bash
# =============================================================================
# 通信基线（讲义 5 任务 / 实验设计第 1 步）：只跑 UDP 双向通信，不接机器人
#
# localhost：
#   ./run_baseline.sh local
# 有线 LAN（先在 PC A 上运行脚本打印出来的 echo 命令，端口要和这里一致）：
#   ./run_baseline.sh lan 192.168.10.1
#
# 环境变量：
#   DURATION=60 RATE=1000 OUT=logs/baseline BIN_DIR=<udp_baseline 所在目录>
#   CMD_PORT=51001 STATE_PORT=51002   基线默认不用 50001/50002：
#                                     整改后的 UDP 端口是独占的（去掉了 SO_REUSEADDR），
#                                     Gazebo 的桥接节点开着时再绑 50001/50002 会直接 bind() failed。
#   SPIN_US=                          客户端每周期忙等微秒数；不设 = udp_baseline 默认 100。
#                                     虚拟机里设 SPIN_US=0（阶段 1 测试里忙等会和 Gazebo 抢 CPU）。
#   TAG=                              输出子目录名；不设 = localhost_<rate>hz / lan_<rate>hz 加时间戳，
#                                     不覆盖之前的基线结果
# =============================================================================
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "$HERE/../.." && pwd)"
MODE=${1:?usage: run_baseline.sh local | lan <echo_host_ip>}
DURATION=${DURATION:-60}
RATE=${RATE:-1000}
OUT=${OUT:-logs/baseline}
BIN=${BIN_DIR:+$BIN_DIR/}udp_baseline
CMD_PORT=${CMD_PORT:-51001}
STATE_PORT=${STATE_PORT:-51002}
SPIN_US=${SPIN_US:-}
STAMP=$(date +%Y%m%d_%H%M%S)

command -v "$BIN" >/dev/null 2>&1 || [[ -x "$BIN" ]] || {
  echo "udp_baseline not found: $BIN (set BIN_DIR=...)" >&2; exit 1; }

PORT_ARGS=(--cmd_port="$CMD_PORT" --state_port="$STATE_PORT")
CLIENT_ARGS=("${PORT_ARGS[@]}" --rate_hz="$RATE" --duration_s="$DURATION" --log_dir="$OUT")
[[ -n "$SPIN_US" ]] && CLIENT_ARGS+=(--spin_us="$SPIN_US")
mkdir -p "$OUT"

case "$MODE" in
  local)
    TAG=${TAG:-localhost_${RATE}hz_${STAMP}}
    ECHO_LOG="$OUT/${TAG}_echo.log"
    "$BIN" --role=echo "${PORT_ARGS[@]}" >"$ECHO_LOG" 2>&1 &
    ECHO_PID=$!
    trap 'kill $ECHO_PID 2>/dev/null || true' EXIT
    sleep 0.3
    # 端口独占后，端口被占用时 echo 会立刻退出；以前它会静默和旧进程分包
    if ! kill -0 "$ECHO_PID" 2>/dev/null; then
      echo "[baseline] echo side exited immediately (port $CMD_PORT in use?):" >&2
      cat "$ECHO_LOG" >&2
      echo "[baseline] check: ss -ulpn | grep -E '$CMD_PORT|$STATE_PORT'" >&2
      exit 1
    fi
    "$BIN" --role=client --remote_ip=127.0.0.1 "${CLIENT_ARGS[@]}" --tag="$TAG"
    python3 "$REPO/tools/analysis/analyze_run.py" "$OUT/$TAG" --skip_s=1
    ;;
  lan)
    HOST=${2:?echo host ip required}
    TAG=${TAG:-lan_${RATE}hz_${STAMP}}
    echo "[baseline] PC A must be running:  udp_baseline --role=echo --cmd_port=$CMD_PORT --state_port=$STATE_PORT"
    "$BIN" --role=client --remote_ip="$HOST" "${CLIENT_ARGS[@]}" --tag="$TAG"
    python3 "$REPO/tools/analysis/analyze_run.py" "$OUT/$TAG" --skip_s=1
    ;;
  *) echo "unknown mode $MODE" >&2; exit 2 ;;
esac
