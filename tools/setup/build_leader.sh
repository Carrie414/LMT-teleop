#!/usr/bin/env bash
# =============================================================================
# 检查环境并编译 Leader 和 mock_follower。WSL、虚拟机、原生 Ubuntu、任意型号树莓派用同一条命令：
#   tools/setup/build_leader.sh
#   DHD_ROOT=<DHD SDK 目录> tools/setup/build_leader.sh      # 要接 Falcon 的机器
#
# 不需要 ROS，不需要 sudo；缺依赖时只打印安装命令。
# 环境变量：BUILD_DIR=build/leader  DHD_ROOT=  JOBS=
# =============================================================================
set -euo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
BUILD_DIR=${BUILD_DIR:-$REPO/build/leader}
cd "$REPO"

# ---- 1. 识别环境 ----
MODEL=""
[[ -r /proc/device-tree/model ]] && MODEL=$(tr -d '\0' </proc/device-tree/model)
if [[ "$MODEL" == *"Raspberry Pi"* ]]; then ENV_NAME="树莓派（$MODEL）"
elif grep -qi microsoft /proc/version; then ENV_NAME="WSL"
elif grep -q hypervisor /proc/cpuinfo; then ENV_NAME="虚拟机"
else ENV_NAME="实体机"; fi
MEM_MB=$(awk '/MemTotal/ {print int($2/1024)}' /proc/meminfo)
echo "[setup] 环境：$ENV_NAME"
echo "[setup] CPU：$(uname -m)，系统 $(getconf LONG_BIT) 位，$(nproc) 核，内存 ${MEM_MB} MB"
echo "[setup] 本机 IP：$(hostname -I 2>/dev/null || echo 未知)"

# ---- 2. 检查依赖 ----
MISSING=()
command -v cmake >/dev/null || MISSING+=(cmake)
command -v g++ >/dev/null || MISSING+=(build-essential)
if [[ -n "${DHD_ROOT:-}" ]] && ! ls /usr/lib/*/libusb-1.0.so >/dev/null 2>&1; then MISSING+=(libusb-1.0-0-dev); fi
if (( ${#MISSING[@]} )); then
  echo "[setup] 缺少依赖，请先运行：sudo apt update && sudo apt install ${MISSING[*]}" >&2
  exit 1
fi

# ---- 3. 编译（内存小的树莓派只用 1 个任务，避免内存耗尽） ----
JOBS=${JOBS:-$(( MEM_MB < 1500 ? 1 : $(nproc) ))}
ARGS=()
[[ -n "${DHD_ROOT:-}" ]] && ARGS+=("-DDHD_ROOT=$DHD_ROOT")
cmake -S src/leader_falcon -B "$BUILD_DIR" ${ARGS[@]+"${ARGS[@]}"}
cmake --build "$BUILD_DIR" -j "$JOBS"

# ---- 4. 自检 ----
"$BUILD_DIR/test_leader_core"
echo
echo "[setup] 编译完成：$BUILD_DIR/leader_falcon"
echo "[setup]           $BUILD_DIR/teleop_common/mock_follower"
if [[ -x "$BUILD_DIR/falcon_force_test" ]]; then
  echo "[setup] 已启用 Falcon。第一次出力前先运行：$BUILD_DIR/falcon_force_test"
else
  echo "[setup] 没有启用 Falcon（没找到 DHD SDK），只能用 --device=mock"
fi
