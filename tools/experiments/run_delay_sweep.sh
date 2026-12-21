#!/usr/bin/env bash
# =============================================================================
# 阶段 2 时延实验：在 Leader 机器（PC B）上运行
#
# 对每个延迟档位 × 每次重复：
#   1) 设本机出口 netem；对端（PC A）出口 netem：有 FOLLOWER_SSH 就自动设，否则提示手动设
#   2) 跑一次 Leader（固定时长），日志写到 $OUT/delay_XXXms_runN/
#      同时保存终端输出 leader_console.log 和结果 run_result.json（退出码、卡顿次数、会话数）
#   3) 用 Falcon 时记录主观感受（拖拽感 / 是否发抖）到 $OUT/subjective_notes.csv
# 全部结束后清掉 netem，并提示如何收集 Follower 日志、生成汇总。
#
# 和整改后的阶段 1 对齐的几点：
#   * Leader 两个周期间隔超过 stall_ms 会强制松开离合、力清零（恢复后需松开再按 B0）。
#     有卡顿的运行在 sweep_summary.py 里标为无效；用 Falcon 时脚本会问要不要重做（重做用新 tag，不覆盖原数据）。
#   * UDP 端口独占：上一次的 Leader 没退出、或别的程序占着 state_port 时，Leader 会 bind() failed 退出。
#     脚本检查退出码，失败就停下（ABORT_ON_FAIL=0 可改为只记录、继续）。
#   * 程序结束时的累计统计（received / lost / sessions）和 timing 行（stalls / max_loop_dt）会显示并存档。
#
# 用法（示例）：
#   LEADER_IFACE=enp3s0 FOLLOWER_SSH=lmt@192.168.10.1 FOLLOWER_IFACE=enp4s0 \
#   FOLLOWER_NETEM=/home/lmt/<PC A 上的工作空间>/tools/netem/netem_set.sh \
#   LEADER_BIN=./build/leader/leader_falcon ./tools/experiments/run_delay_sweep.sh
#
# 环境变量（都有默认值）：
#   DELAYS="0 5 10 25 50 100 150 200"   单向人为延迟档位 (ms)
#   RUNS=3                              每档重复次数
#   DURATION=60                         每次时长 (s)
#   JITTER=0  LOSS=0                    进阶：netem 抖动 (ms) / 丢包 (%)
#   LEADER_BIN=leader_falcon            Leader 程序路径（建议写绝对路径，避免调用到别的工作空间的旧二进制）
#   CONFIG=<repo>/src/leader_falcon/config/leader_stage2_lan.conf
#   DEVICE=falcon                       falcon | mock（mock = 自动正弦动作，不需要人）
#   LEADER_IFACE=                       本机连 LAN 的网卡（必填，除非 SKIP_NETEM=1）
#   FOLLOWER_SSH=                       例 lmt@192.168.10.1；为空则提示手动在 PC A 上设 netem
#   FOLLOWER_IFACE=                     PC A 连 LAN 的网卡（设了 FOLLOWER_SSH 时必填）
#   FOLLOWER_NETEM=                     PC A 上 netem_set.sh 的绝对路径（设了 FOLLOWER_SSH 时必填）
#   OUT=logs/sweep_<时间>               输出目录
#   SKIP_NETEM=1                        不碰 netem（例如用 mock_follower --emu_delay_ms 做单机预演）
#   EXTRA_ARGS="--kp=80"                额外传给 Leader 的参数（参数研究时用）
#   ABORT_ON_FAIL=1                     Leader 非 0 退出时停止扫档
#   ASK_REDO=1                          DEVICE=falcon 且出现卡顿 / 未接合时询问是否重做本次
# =============================================================================
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "$HERE/../.." && pwd)"

DELAYS=${DELAYS:-"0 5 10 25 50 100 150 200"}
RUNS=${RUNS:-3}
DURATION=${DURATION:-60}
JITTER=${JITTER:-0}
LOSS=${LOSS:-0}
LEADER_BIN=${LEADER_BIN:-leader_falcon}
CONFIG=${CONFIG:-$REPO/src/leader_falcon/config/leader_stage2_lan.conf}
DEVICE=${DEVICE:-falcon}
LEADER_IFACE=${LEADER_IFACE:-}
FOLLOWER_SSH=${FOLLOWER_SSH:-}
FOLLOWER_IFACE=${FOLLOWER_IFACE:-}
FOLLOWER_NETEM=${FOLLOWER_NETEM:-}
OUT=${OUT:-logs/sweep_$(date +%Y%m%d_%H%M%S)}
SKIP_NETEM=${SKIP_NETEM:-0}
EXTRA_ARGS=${EXTRA_ARGS:-}
ABORT_ON_FAIL=${ABORT_ON_FAIL:-1}
ASK_REDO=${ASK_REDO:-1}

command -v "$LEADER_BIN" >/dev/null 2>&1 || [[ -x "$LEADER_BIN" ]] || {
  echo "Leader binary not found: $LEADER_BIN (set LEADER_BIN=...)" >&2; exit 1; }
[[ -f "$CONFIG" ]] || { echo "config not found: $CONFIG" >&2; exit 1; }
if [[ "$SKIP_NETEM" != "1" && -z "$LEADER_IFACE" ]]; then
  echo "set LEADER_IFACE=<this machine's LAN interface> (see: ip -br addr), or SKIP_NETEM=1" >&2; exit 1
fi
if [[ "$SKIP_NETEM" != "1" && -n "$FOLLOWER_SSH" && ( -z "$FOLLOWER_IFACE" || -z "$FOLLOWER_NETEM" ) ]]; then
  echo "FOLLOWER_SSH is set: also set FOLLOWER_IFACE=<PC A LAN iface> and FOLLOWER_NETEM=<absolute path of" \
       "tools/netem/netem_set.sh on PC A>" >&2
  exit 1
fi

# 解析 Leader 绝对路径并记下指纹，方便日后核对“到底用的哪一份二进制 / 配置”
LEADER_PATH=$(command -v "$LEADER_BIN" 2>/dev/null || echo "$LEADER_BIN")
LEADER_PATH=$(readlink -f "$LEADER_PATH" 2>/dev/null || echo "$LEADER_PATH")
sha() { sha256sum "$1" 2>/dev/null | cut -c1-16 || echo "?"; }
LEADER_SHA=$(sha "$LEADER_PATH")
CONFIG_SHA=$(sha "$CONFIG")

mkdir -p "$OUT"
NOTES="$OUT/subjective_notes.csv"
[[ -f "$NOTES" ]] || echo "delay_ms,run,drag_1to5,oscillation_yes_no,notes,tag" > "$NOTES"
cp "$CONFIG" "$OUT/leader_config_used.conf"
{
  echo "leader_bin=$LEADER_PATH"
  echo "leader_sha256_16=$LEADER_SHA"
  echo "config=$CONFIG"
  echo "config_sha256_16=$CONFIG_SHA"
  echo "host=$(hostname)"
  echo "started=$(date -Iseconds)"
  echo "delays=$DELAYS runs=$RUNS duration=$DURATION jitter=$JITTER loss=$LOSS device=$DEVICE"
  echo "extra_args=$EXTRA_ARGS"
} > "$OUT/sweep_info.txt"

set_netem() {
  local d=$1
  [[ "$SKIP_NETEM" == "1" ]] && return 0
  sudo "$REPO/tools/netem/netem_set.sh" "$LEADER_IFACE" "$d" "$JITTER" "$LOSS"
  if [[ -n "$FOLLOWER_SSH" ]]; then
    # PC A 上需要能免密 sudo tc，或者先 ssh 上去手动 sudo -v
    ssh -t "$FOLLOWER_SSH" "sudo $FOLLOWER_NETEM $FOLLOWER_IFACE $d $JITTER $LOSS"
  else
    echo ">>> 请在 PC A 上执行:  sudo tools/netem/netem_set.sh <PC A 网卡> $d $JITTER $LOSS"
    read -r -p ">>> 设好后按 Enter 继续 " _
  fi
}

cleanup() {
  echo; echo "[sweep] clearing netem ..."
  if [[ "$SKIP_NETEM" != "1" ]]; then
    sudo "$REPO/tools/netem/netem_clear.sh" "$LEADER_IFACE" || true
    if [[ -n "$FOLLOWER_SSH" ]]; then
      ssh -t "$FOLLOWER_SSH" "sudo $FOLLOWER_NETEM $FOLLOWER_IFACE 0" || true
    else
      echo ">>> 记得在 PC A 上清掉 netem:  sudo tools/netem/netem_clear.sh <PC A 网卡>"
    fi
  fi
}
trap cleanup EXIT

# 从 Leader 终端输出里取一个整数字段，例如 field stalls "$log"
field() { grep -oE "$1[^=]*=[0-9.]+" "$2" | tail -1 | sed -E 's/.*=//' || true; }

# 跑一次 Leader。返回 0 = 数据可用；1 = 有卡顿或从未接合（数据无效）；2 = Leader 非 0 退出
run_once() {
  local d=$1 r=$2 tag=$3
  mkdir -p "$OUT/$tag"
  cat > "$OUT/$tag/run_meta.json" <<EOF
{"delay_ms": $d, "jitter_ms": $JITTER, "loss_pct": $LOSS, "run": $r, "duration_s": $DURATION,
 "device": "$DEVICE", "config": "$(basename "$CONFIG")", "config_sha256_16": "$CONFIG_SHA",
 "leader_bin": "$LEADER_PATH", "leader_sha256_16": "$LEADER_SHA", "extra_args": "$EXTRA_ARGS",
 "started": "$(date -Iseconds)"}
EOF
  local console="$OUT/$tag/leader_console.log"
  # 终端只显示每秒状态、结束统计、timing 行和警告（卡顿 / 设备读取失败 / bind 失败），完整输出存档
  # 调用方已经 set +e；这里不能再打开 set -e，否则函数 return 1 时整个脚本会直接退出。
  # shellcheck disable=SC2086
  "$LEADER_BIN" --config="$CONFIG" --device="$DEVICE" --log_dir="$OUT" --tag="$tag" \
    --duration_s="$DURATION" $EXTRA_ARGS 2>&1 | tee "$console" |
    grep --line-buffered -E "^\[leader\] (t=|done|timing|logs|WARNING)|stalled|failed|error|cannot|警告|失败|错误|无法"
  local rc=${PIPESTATUS[0]}

  local stalls sessions engaged
  stalls=$(field "stalls" "$console"); stalls=${stalls:-0}
  sessions=$(field "sessions" "$console"); sessions=${sessions:-0}
  engaged=$(grep -c "ENGAGED" "$console" || true)
  cat > "$OUT/$tag/run_result.json" <<EOF
{"exit_code": $rc, "stalls": $stalls, "sessions": $sessions, "engaged_status_lines": $engaged,
 "ended": "$(date -Iseconds)"}
EOF
  if [[ $rc -ne 0 ]]; then
    echo "!!! [sweep] Leader exited with code $rc (see $console)." >&2
    echo "!!! 常见原因：端口被占用（ss -ulpn | grep 5000）、Falcon 打不开 / 硬件看门狗不可用、设备读取连续失败。" >&2
    return 2
  fi
  if [[ "$stalls" != "0" ]]; then
    echo "!!! [sweep] $tag: $stalls 次控制循环卡顿（> stall_ms），离合被强制松开，本次数据会被标为无效。" >&2
    return 1
  fi
  if [[ "$engaged" == "0" ]]; then
    echo "!!! [sweep] $tag: 整次运行没有进入 ENGAGED（没按 B0 或一直处于 COMM_LOST），本次数据无效。" >&2
    return 1
  fi
  return 0
}

echo "[sweep] delays: $DELAYS ms | runs: $RUNS | duration: ${DURATION}s | device: $DEVICE | out: $OUT"
echo "[sweep] leader: $LEADER_PATH (sha256 $LEADER_SHA) | config: $CONFIG (sha256 $CONFIG_SHA)"
for d in $DELAYS; do
  set_netem "$d"
  for r in $(seq 1 "$RUNS"); do
    attempt=0
    while :; do
      tag=$(printf "delay_%03dms_run%d" "$d" "$r")
      [[ $attempt -gt 0 ]] && tag="${tag}_redo${attempt}"
      echo
      echo "================ $tag ================"
      if [[ "$DEVICE" == "falcon" ]]; then
        echo "标准动作：按住 B0，沿机器人 y 轴（左右）来回移动手柄，振幅约 3 cm，约 2 秒一个来回，持续 ${DURATION}s。"
        echo "如果中途出现 COMM_LOST / 卡顿，离合会被强制松开：先松开 B0 再按下才能继续。"
        read -r -p ">>> 手柄放到中间，准备好后按 Enter 开始 " _
      fi
      set +e
      run_once "$d" "$r" "$tag"
      res=$?
      set -e
      if [[ $res -eq 2 && "$ABORT_ON_FAIL" == "1" ]]; then
        echo "[sweep] aborting (ABORT_ON_FAIL=1). 已完成的数据保留在 $OUT" >&2
        exit 1
      fi
      if [[ "$DEVICE" == "falcon" ]]; then
        read -r -p ">>> 拖拽感 1(无)-5(很重): " drag
        read -r -p ">>> 是否发抖/弹跳 (y/n): " osc
        read -r -p ">>> 备注: " note
        echo "$d,$r,${drag:-},${osc:-},\"${note//\"/\'}\",$tag" >> "$NOTES"   # tag 区分重做的运行
      fi
      sleep 2   # 间隔 > 0.5 s，Follower 侧据此切分会话日志
      if [[ $res -ne 0 && "$DEVICE" == "falcon" && "$ASK_REDO" == "1" ]]; then
        read -r -p ">>> 本次数据无效，重做一次? (y/N) " redo
        if [[ "${redo:-n}" =~ ^[yY] ]]; then attempt=$((attempt + 1)); continue; fi
      fi
      break
    done
  done
done

echo
echo "[sweep] done. Leader logs in $OUT"
echo "下一步："
echo "  1) 把 PC A 上桥接节点的日志拷过来（launch 时 tag/log_dir 指定的目录，里面是 session_*）："
echo "       scp -r <user>@<PC A>:<log_dir>/<tag> $OUT/follower"
echo "  2) 生成汇总和曲线（有卡顿 / 未接合 / Leader 失败的运行自动排除，并在 summary.md 里列出）："
echo "       python3 $REPO/tools/analysis/sweep_summary.py $OUT"
