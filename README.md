# LMT 数字孪生遥操作 —— 阶段 1 + 阶段 2 代码（阶段 2 整改版）

> **版本说明（2026-11-30）**：本工作空间 = 整改后的阶段 1 源码（`改动后的stage1/teleop_ws-main`，含两轮修改和
> 硬件看门狗 Expert Mode 修复，`src/` 逐字节一致）+ 按阶段 1 新逻辑整改过的阶段 2 部分
> （`leader_stage2_lan.conf` 注释、`tools/experiments/*`、`tools/analysis/*`、本 README 第 1.3 / 3 节）。
> 改了什么、为什么改，见 [doc/阶段2_整改说明.md](doc/阶段2_整改说明.md)。
> 包名和旧工程完全相同：同一个终端里不要同时 source 两个工作空间的 `install/setup.bash`；
> 扫档时用 `LEADER_BIN=<本工作空间>/build/leader/leader_falcon` 这样的绝对路径，避免调用到旧二进制。

按《LMT 数字孪生遥操作项目：最终方案》实现到**阶段 2（时延分析）**为止：

- **阶段 1 平台搭建**：Falcon Leader（离合 + 映射 + P-P 力反馈 + 安全）、UDP 协议、ROS 2 桥接节点、Gazebo fr3 笛卡尔阻抗控制器
- **阶段 2 时延分析**：Leader 单独编译到 PC B、`tc netem` 延迟注入、扫档实验脚本、五项指标分析与作图

```
teleop_ws/
├── src/
│   ├── teleop_common/        纯 C++：协议、UDP、日志、配置 + 工具 mock_follower / udp_baseline
│   ├── leader_falcon/        纯 C++：Leader 程序（DHD SDK / mock 设备）、10 N 限力测试
│   ├── teleop_bridge/        ROS 2：UDP ↔ /teleop/* 桥接节点
│   ├── teleop_controllers/   ROS 2：笛卡尔阻抗控制器插件（ros2_control）
│   ├── teleop_bringup/       ROS 2：一键启动 Gazebo + 控制器 + 桥接
│   ├── tactile_explorer/     Python：路径推荐、软硬判断、视觉、数字孪生、实验工具（核心不依赖 ROS）
│   └── follower_panda/       纯 C++：真机 Panda 从端（libfranka 0.9，colcon 默认跳过）
└── tools/
    ├── netem/                延迟注入脚本
    ├── experiments/          run_baseline.sh（通信基线）、run_delay_sweep.sh（时延扫档）
    └── analysis/             analyze_run.py（单次运行）、sweep_summary.py（扫档汇总）
```

---

## 0. 已验证 / 未验证

| 部分 | 状态 |
|---|---|
| 逐级加力、刚度判定、最快路线、小车和评分（2026-12-31，`feature/step-press`） | C++ 和 Python 单元测试通过；mock_follower 端到端通过（真机增益 + 噪声，含超力、力失效、断流、急停的故障注入）。已在 ROS 2 Jazzy 里编译，并用 `explore_mock.launch.py auto:=true` 跑完整局，见[验收记录](doc/验收记录_M00_M01.md)。2027-01-01 复核的异常边界（E06–E12）已修复并复测。**Gazebo、真机从端还没有接入逐级加力**：`explorer_gazebo.yaml` 和 `explorer_real.yaml` 仍是 `press_source: stream`，`follower_panda` 没有调用 `requireRealParams` |
| 游戏窗口、热力图、力–位移曲线、剩余路线数、结束画面（2026-12-31） | 画面用模拟从端的真实对局检查过；独立窗口在虚拟显示器上打开运行过（Qt 后端）。已接真实 ROS 话题，在 Ubuntu 24.04 的虚拟显示器上看过窗口和 RViz（软件渲染）；RViz 里路线线条会挡住部分刚度数字 |
| P-F、TDPA、单端口通信（2026-12-21） | 单元测试、mock 全链路、NAT 网络、32 / 64 位 ARM 模拟器通过；**真实 Falcon、树莓派未测** |
| tactile_explorer（2026-12-21） | ROS 2 Jazzy 里自动操作者跑完整流程通过，RViz 画面已检查（软件渲染）；视觉只用合成图像测过；软硬板在 Gazebo 里单独测过，**和 fr3 一起未测** |
| follower_panda（2026-12-21） | 用 libfranka 0.9.2 编译通过，安全逻辑有单元测试；**从未连接过真机** |
| teleop_common、leader_falcon、mock_follower、udp_baseline | 在 Ubuntu 24.04 / g++ 13 上编译通过（POSIX 后端），单元测试全部通过 |
| Leader ↔ mock_follower 全链路（1 kHz、离合、P-P、看门狗、多次重启） | 本机实测通过：0 丢包，RTT ≈ 0.06 ms |
| 分析脚本、扫档脚本 | 整改前版本用 mock + 模拟延迟 0/25/100/200 ms 跑通（RTT ≈ 2×延迟）。2026-11-30 按阶段 1 新逻辑整改（卡顿 / 会话 / 有效性、端口独占、结果存档），**整改后还没有运行过**：只做了 `bash -n` 语法检查和人工逐段检查，Python 部分没有在任何机器上执行过 |
| 阶段 2 双机 LAN + netem 实验 | **未开始**（阶段 1 的 Gazebo 正弦闭环、真实 Falcon 尚未验收，见阶段 1 测试报告） |
| DHD（Falcon）代码 | 只用桩头文件做了语法检查，**需要在有 SDK 和设备的机器上实测** |
| Boost.Asio 后端 | 写好但本机没有 Boost，**未编译**；没装 Boost 时自动用 POSIX；编不过时加 `-DTELEOP_UDP_BACKEND=POSIX`，行为相同 |
| teleop_bridge、teleop_controllers、launch | 已在 ROS 2 Jazzy + franka_ros2 源码上编译，并在 Gazebo 里用 mock Leader 跑过（logs/stage1_mock_*）；2026-11-26 默认增益改为 K=300/D=50、K_rot=10/D_rot=1（加大阻尼和刚度），**还没在 Gazebo 里重新跑** |

---

## 1. 编译

### PC A（Ubuntu 24.04 + ROS 2 Jazzy + franka_ros2 源码）

```bash
sudo apt install libboost-system-dev libeigen3-dev
# franka_ros2 按官方说明放在同一个工作空间或另一个已 source 的工作空间
cd ~/teleop_ws
source /opt/ros/jazzy/setup.bash
source ~/franka_ros2_ws/install/setup.bash        # 如果 franka_ros2 在单独的工作空间
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release \
  -DDHD_ROOT=$HOME/chai3d/external/DHD               # Falcon 也接在 PC A 上时（阶段 1）
source install/setup.bash
```

### PC B / 树莓派（只编 Leader，不需要 ROS）

推荐直接用 `tools/setup/build_leader.sh`（见第 3c 节）；下面是手动编译的方法。

```bash
sudo apt install build-essential cmake libboost-system-dev libusb-1.0-0-dev
cmake -S src/leader_falcon -B build/leader -DDHD_ROOT=$HOME/chai3d/external/DHD
cmake --build build/leader -j
# 产物：build/leader/leader_falcon、build/leader/falcon_force_test、
#       build/leader/teleop_common/{mock_follower,udp_baseline}、build/leader/test_leader_core
```

没有 DHD SDK 时也能编，只是只能用 `--device=mock`。

CHAI3D 自带的 SDK 目录名是 `externals`（不是 `external`），而且可能只有 `libdrd.a`（里面包含 dhd 函数）、
没有 `libdhd.a`。这时显式指定库：
```bash
cmake -S src/leader_falcon -B build/leader \
  -DDHD_ROOT=<chai3d>/externals/DHD \
  -DDHD_LIBRARY=<chai3d>/externals/DHD/lib/lin-x86_64/libdrd.a
```
CMake 输出里要确认“支持 dhdSetWatchdog”：阶段 2 的 Falcon 接在 PC B 上，Leader 默认
`require_hw_watchdog = true`，PC B 的 SDK 不支持硬件看门狗时会拒绝打开 Falcon（见第 5 节排错）。

---

## 2. 阶段 1：按子任务的使用方法

**1.1 Gazebo fr3**：先按 franka_ros2 文档跑通
`ros2 launch franka_gazebo_bringup gazebo_franka_arm_example_controller.launch.py controller:=joint_impedance_example_controller`

**1.2 Falcon + 10 N 限力**（写任何发力程序之前）：
```bash
./falcon_force_test                 # 纯软件检查：超限 / NaN 力向量都被压到 ≤ 10 N、方向不变
./falcon_force_test --device_test   # 设备上：弹簧拉向中心，实时显示请求力和实际输出力，按 B0 退出
```

**1.3 通信基线（讲义 5 任务）**：
```bash
tools/experiments/run_baseline.sh local                               # 本机
udp_baseline --role=echo --cmd_port=51001 --state_port=51002          # PC A 上
tools/experiments/run_baseline.sh lan 192.168.10.1                    # PC B 上
```
打印平均 / 标准差 / 最大 RTT、吞吐量、丢包率，并生成 `analysis/summary.txt` 和 `rtt.png`。
- 基线脚本默认用 51001/51002：UDP 端口现在是独占的，Gazebo 的桥接节点占着 50001/50002 时再绑同一端口会
  `bind() failed`（以前会静默分包）。改端口用 `CMD_PORT=… STATE_PORT=…`，PC A 的 echo 端口要一致。
- 虚拟机里加 `SPIN_US=0`（不忙等）；实体机保留默认 100。每次输出到带时间戳的新目录，不覆盖旧结果。

**1.4 + 1.5 控制器 + 桥接，先用模拟 Leader 测 Follower 链路**：
```bash
# 终端 1（PC A）
ros2 launch teleop_bringup teleop_sim.launch.py
# 终端 2：模拟 Leader（无 Falcon，1 s 后自动“按下 B0”，沿 y 轴正弦运动）
leader_falcon --config=src/leader_falcon/config/leader_stage1_local.conf --device=mock
```
launch 会先启动 Gazebo（初始控制器默认 `gravity_compensation_example_controller`，机械臂停在 ready 位姿），
约 10 s 后加载并切换到 `teleop_cartesian_impedance_controller`，再启动桥接节点。切换瞬间机械臂保持当前位姿。
可用 `ros2 control list_controllers` 确认。
激活时末端必须在工作空间盒内，否则控制器拒绝激活（日志里有 `refusing to activate`）。这时 `--strict` 切换整体失败，初始控制器也会被停掉（只剩插件的重力补偿，仿真里机械臂停在原地），需要重新 launch。
不要把初始控制器换成 `joint_impedance_example_controller`：它让关节 4、5 来回摆，激活位姿每次不同。

还没跑通 Gazebo 时，可以用 `mock_follower` 代替终端 1，先把 Leader 调通（它不依赖 ROS）：
```bash
mock_follower --wall=true --wall_z=0.45      # 带一面虚拟墙，体验 P-P 的“摸到东西”
```

**1.6 + 1.7 Falcon 操纵 fr3**：
```bash
leader_falcon --config=src/leader_falcon/config/leader_stage1_local.conf --kp=0 --kd=0   # 1.6：先不出力
leader_falcon --config=src/leader_falcon/config/leader_stage1_local.conf                 # 1.7：P-P，kp 从 100 起调
```
- 程序启动后处于 **RELEASED**，必须**按下 B0** 才跟随；松开 B0 时目标保持、力为 0，可把手柄移回中间。
- 每秒打印一行：状态、循环频率、收包率、丢包、RTT、|F|。
- **先确认坐标方向**：按住 B0 依次沿各轴推手柄，看机械臂方向是否一致；不一致就改配置里的 `axis_map`（方案“待确认事项”）。
- 任何参数都能在命令行覆盖：`--kp=80 --scale=1.5 --force_limit=5`（`force_limit` 只能调低，代码里写死上限 10 N）。

### 状态机（Leader）

| 状态 | 进入条件 | 行为 |
|---|---|---|
| WAIT_STATE | 启动 | 只发“空目标”包（让 Follower 学到 Leader 地址、开始测 RTT），力 = 0 |
| RELEASED | 收到第一个状态包；或松开 B0 | 目标保持；力 = 0（或 `free_damping` 小阻尼） |
| ENGAGED | 按下 B0（启动时已按着的不算） | 映射跟随 + P-P；力 200 ms 内从 0 升到 1 |
| COMM_LOST | 超过 `watchdog_ms` 没收到状态包 | 力立刻清零、目标保持；恢复后必须**松开再按** B0 |

设备读取失败（某个周期 `dhdGetPosition` 出错）：沿用上一帧位置、力清零；接合中则强制回到 RELEASED，恢复后必须**松开再按** B0。连续失败约 100 ms（100 个周期）程序清零力后退出。

循环卡顿（两个周期间隔超过 `stall_ms`，默认 50 ms，例如虚拟机停顿）：处理方式同设备读取失败，stderr 打印 `控制循环卡顿 (stalled)`，程序结束时汇总 `stalls` 和 `max_loop_dt`。卡顿期间程序本身不运行，真实 Falcon 要靠**硬件看门狗**（`hw_watchdog_ms`，默认 20 ms）由设备固件断力；SDK 或设备不支持时默认拒绝打开 Falcon（`--require_hw_watchdog=false` 可强制运行，风险是卡顿期间力会保持）。

锚点规则：重新接合时锚点 = 上一次目标；如果它和实际位置差 > 2 cm（多半碰到了东西），改取实际位置，并在 200 ms 内平滑过渡，目标不跳。

---

## 3. 阶段 2：时延实验

### 开始前提
方案要求“每个阶段通过验收再进入下一阶段”。阶段 2 只改网络这一个变量，所以下面几项要先在阶段 1 上确认，
否则时延曲线里会混进和网络无关的问题：
- Gazebo 正弦闭环能连续跑完设定时长，Leader 结束行 `timing:` 里 `stalls(>50ms)=0`；
- PC A 上 Gazebo 的实时因子（RTF）已记录（RTF < 1 会表现为额外的“时延”）；
- 用真实 Falcon 时：`axis_map` 方向、离合、低力 P-P、10 N 限力、硬件看门狗已在阶段 1 实测；
  Leader 循环能到 1 kHz（2026-11-26 实测只有约 205 Hz，原因未定位；低于 90 % 的运行在汇总里会出警告）。

### 网络
PC A 与 PC B 用网线接同一交换机，配静态 IP（例如 PC A 192.168.10.1、PC B 192.168.10.2）。
Leader 用 `leader_stage2_lan.conf`：控制与安全参数和整改后的 `leader_stage1_local.conf` 一致，只差 `remote_ip`，
以及 `spin_us`（PC B 是实体机保留 100；PC B 是虚拟机时改 0）。桥接节点会从第一个命令包自动学习 Leader 的 IP。

### 步骤
```bash
# PC A：启动 Follower，日志目录固定下来，方便之后拷走（tag 每次扫档换新的，不覆盖旧日志）
ros2 launch teleop_bringup teleop_sim.launch.py tag:=sweep1 log_dir:=$HOME/teleop_logs
ros2 control list_controllers      # teleop_cartesian_impedance_controller active，初始控制器 inactive

# PC B：先做通信基线（Gazebo 不用关；基线默认用 51001/51002，不和桥接节点的 50001/50002 冲突）
#   PC A: udp_baseline --role=echo --cmd_port=51001 --state_port=51002
#   PC B: tools/experiments/run_baseline.sh lan 192.168.10.1

# PC B：扫档（每档 3 次 × 60 s，Falcon 时会提示做标准动作并记录主观感受）
LEADER_IFACE=enp3s0 FOLLOWER_SSH=lmt@192.168.10.1 FOLLOWER_IFACE=enp4s0 \
FOLLOWER_NETEM=/home/lmt/<PC A 上的工作空间>/tools/netem/netem_set.sh \
LEADER_BIN=$PWD/build/leader/leader_falcon \
tools/experiments/run_delay_sweep.sh

# 拷 Follower 日志并汇总
scp -r lmt@192.168.10.1:~/teleop_logs/sweep1 logs/sweep_XXXX/follower
python3 tools/analysis/sweep_summary.py logs/sweep_XXXX
```
- 档位默认 `0 5 10 25 50 100 150 200` ms（单向），两台机器出口都加 netem → 对称双向延迟。脚本拒绝在 `lo` 上加。
- 没有配 `FOLLOWER_SSH` 时，脚本每档会停下来提示你在 PC A 上手动执行 `netem_set.sh`；配了 `FOLLOWER_SSH` 就必须同时给
  `FOLLOWER_IFACE` 和 `FOLLOWER_NETEM`（PC A 上脚本的绝对路径，不再默认指向旧工程 `~/teleop_ws`）。
- 进阶：`JITTER=5 LOSS=0.5 tools/experiments/run_delay_sweep.sh`。
- 参数研究（讲义 8 任务 2）：`DELAYS=50 EXTRA_ARGS="--kp=60 --kd=0.5" OUT=logs/kp60 ...`，控制器 K/D 改 `teleop_controllers.yaml` 后重启 launch，UDP 周期改 `--rate_hz`。
  控制器默认增益已是整改后的 K=300/D=50、K_rot=10/D_rot=1；往上调时一次只改一个量。
- **大延迟（> 100 ms）先调低 kp 和 force_limit**（方案“时延引起的风险”）。

### 和整改后阶段 1 安全逻辑的配合
- **卡顿**：Leader 两个周期间隔超过 `stall_ms`（50 ms）就力清零、强制松开离合，stderr 打印 `控制循环卡顿 (stalled)`。
  恢复后必须**松开再按** B0。扫档脚本检查每次运行的卡顿次数：有卡顿的运行标为无效；用 Falcon 时会问要不要重做，
  重做的运行用新 tag（`..._redo1`），原数据保留。`DEVICE=mock` 默认一直按着 B0，卡顿后不会重新接合，只能整次重跑。
- **看门狗**：恒定 netem 延迟下状态包仍然 1 kHz 连续到达，不会触发 `watchdog_ms`；出现 COMM_LOST 多半是丢包 / 抖动 / 断流。
  汇总表里 COMM_LOST 次数单独一列，不当成振荡。
- **端口独占**：上一次的 Leader 没退出、或别的程序占着 50002 时，Leader 会 `bind() failed` 并非 0 退出。
  扫档脚本发现非 0 退出码就停下（`ABORT_ON_FAIL=0` 改为只记录、继续），先用 `ss -ulpn | grep 5000` 查进程。
- **硬件看门狗**：Falcon 接在 PC B 上时，PC B 的 SDK 要支持 `dhdSetWatchdog`（Expert Mode），否则默认拒绝打开 Falcon。

### 每次运行保存的文件（`<sweep>/delay_XXXms_runN[_redoK]/`）

| 文件 | 内容 |
|---|---|
| `leader_control.csv` / `leader_net.csv` | Leader 日志；控制日志末尾有 `t_mono_ns, loop_dt_ms, stalled` 三列 |
| `leader_console.log` | Leader 完整终端输出（含 `done.` 累计统计、`timing:` 行、卡顿 / 设备 / bind 警告） |
| `run_meta.json` | 延迟档位、重复序号、Leader 二进制和配置的路径与 sha256 前缀 |
| `run_result.json` | 退出码、卡顿次数、会话数 |

`<sweep>/sweep_info.txt` 记录本次扫档用的二进制、配置、主机名和全部参数，用来核对两端代码版本。

### 输出（`<sweep>/summary/`）

| 文件 | 内容 |
|---|---|
| `summary.md` | 网络表、控制表现表（含 COMM_LOST 次数和主观记录）、Leader 循环健康度、自动判断的“开始不稳定的延迟档位”、**无效运行清单** |
| `by_delay.csv` / `runs.csv` | 每档聚合（只用有效运行）/ 每次运行的全部指标（含 `valid`、`invalid_reasons`） |
| `delay_vs_rtt.png` | 实测 RTT 与 2×设定延迟对照 |
| `delay_vs_tracking_error.png` | **时延–跟踪误差曲线**（端到端 + Follower 侧） |
| `delay_vs_network.png` | 吞吐量、丢包率 |
| `delay_vs_oscillation.png` | 振荡指标（> 3 Hz 分量），用于找不稳定档位 |

无效运行（默认不进统计，`--include_invalid` 可强制计入）：`never_engaged`（整次没接合）、`engaged_only_X`（接合时间不足
`--min_engaged_pct`，默认 50 %）、`stalls=N`（分析窗口内有循环卡顿）、`leader_exit_code=N`（Leader 异常退出）。

五项指标的定义：

1. **时延**：Follower 回显 Leader 的发送时间戳和自己的停留时间，`RTT = 收到时刻 − 回显时间戳 − 停留时间`，只用 Leader 的时钟，不需要两台机器对时；单向 ≈ RTT/2。
2. **吞吐量**：每秒实际收到的包数和字节数，两个方向分别统计。
3. **丢包率**：按序号统计缺失，另计乱序和重复。和 Leader 里的 `SeqTracker` 同一口径：收包间隔 > 0.5 s 或序号重新开始就切成新会话，
   各会话分别统计再求和（= Leader 结束行里的累计 `lost`），同时给出会话数（> 1 说明中途断流或卡顿 > 0.5 s）。
4. **位置跟踪误差**：两种都给——**Follower 侧**（同一台机器、同一时钟下目标与实际之差，只反映控制器）和**端到端**（Leader 发出的目标与 Leader 收到的实际之差，含两段网络时延，对应操作者感受）；另给滞后（互相关）。
   Leader 卡顿 > 0.5 s 时桥接节点会把同一次运行切成几个 `session_*`，分析时自动合并。
5. **力**：阶段 2 记录 Leader 输出力的均值 / 最大 / 饱和比例 / 振荡；力误差要阶段 3 有了 f_ext 才有意义。

### 单机预演
没有 PC B 时，可以用 mock_follower 内部模拟延迟先熟悉流程（正式数据仍要用 netem）。
Gazebo 开着时桥接节点占着 50001/50002，预演换一组端口（端口是独占的）：
```bash
mock_follower --emu_delay_ms=100 --cmd_port=51001 --state_port=51002
SKIP_NETEM=1 DEVICE=mock DELAYS=100 RUNS=1 DURATION=20 \
  CONFIG=src/leader_falcon/config/leader_stage1_local.conf \
  EXTRA_ARGS="--cmd_port=51001 --state_port=51002" \
  LEADER_BIN=$PWD/build/leader/leader_falcon tools/experiments/run_delay_sweep.sh
```
（`DELAYS=100` 这里只是给目录起名；实际延迟来自 mock_follower 的 `--emu_delay_ms`。）

---

## 3b. P-F 力反馈（mode = 1）

`F = pf_gain · Rᵀ · f_ext(低通 + 死区) − pf_damping · v_m`，再经软启动和限力。`f_ext` 约定为**环境作用在末端上的力**（基座系）。

```bash
# 不需要 ROS / Falcon 的预演
build/leader/teleop_common/mock_follower --leader_ip=127.0.0.1 --wall=true --wall_z=0.47
build/leader/leader_falcon --config=src/leader_falcon/config/leader_stage3_pf.conf --device=mock --mock_axis=2   # 另一个终端
# 从端 Gazebo（启动 franka_robot_state_broadcaster 并回传外力）
ros2 launch teleop_bringup teleop_sim.launch.py force_feedback:=true leader_ip:=<树莓派 IP>
```

**符号检查（第一次使用、换 franka_ros2 版本、换真机后必做）**：接反会变成正反馈，把手柄推向障碍物。
1. 用 `--pf_gain=0 --pf_damping=0` 启动 Leader（完全不出力），慢慢把末端向下压到桌面。
2. 看 Leader 每秒打印的 `f_ext`：z 必须为**正**。为负就把 `bridge.yaml` 的 `wrench_sign` 取反，再测一次。
3. 自由空间里慢速移动，记录 `f_ext` 残差，把 `pf_deadband` 设得略大于它。
4. 从 `--pf_gain=0.1`、`force_limit` 3 N 开始，确认手柄受到向上的阻力，再逐步加大。

**保护**：`f_ext` 超过 `wrench_timeout_ms` 未更新或为 NaN 时，状态包不置 `kStatusForceValid`，Leader 清零力并松开离合；恢复后要松开再按 B0。

---

## 3c. 以后导入树莓派：树莓派（主端）+ 电脑（从端）：WSL、虚拟机、原生 Ubuntu 通用

```text
Falcon --USB--> 树莓派 192.168.10.2 <--网线 / 交换机--> 电脑 192.168.10.1（WSL / 虚拟机 / Ubuntu）
```

由**电脑先连树莓派**，树莓派再把命令发回包的来源地址。所以 WSL 和虚拟机用默认 NAT 网络即可，不需要端口转发、
镜像网络或桥接网卡。所有人用同一份代码和配置，只需要知道树莓派的 IP。

### 第 1 步：编译（每台机器同一条命令，不需要 ROS）

```bash
sudo apt update && sudo apt install build-essential cmake libusb-1.0-0-dev
tools/setup/build_leader.sh                            # 会打印识别到的环境、位数和 IP
DHD_ROOT=<DHD SDK 目录> tools/setup/build_leader.sh    # 只有接 Falcon 的机器需要
```

- 没装 Boost 会自动改用 POSIX 套接字；`spin_us` 按运行环境自动选择。
- 树莓派型号不限，32 / 64 位系统都会自动选对应目录的 DHD 库。但 SDK 里必须有这一位数的 ARM 库，没有就只能用 mock。

### 第 2 步：设置 IP

树莓派（使用 NetworkManager 的系统，例如 Raspberry Pi OS Bookworm；网卡名用 `ip link` 查）：
```bash
sudo nmcli con add type ethernet ifname eth0 con-name lmt ipv4.method manual ipv4.addresses 192.168.10.2/24
sudo nmcli con up lmt
```

电脑：
| 环境 | 在哪里设 192.168.10.1 / 255.255.255.0 |
|---|---|
| WSL | **Windows** 的以太网适配器（设置 → 网络和 Internet → 以太网 → IP 分配 → 手动）。WSL 里面不用设 |
| 虚拟机（NAT） | **宿主机**的以太网适配器，虚拟机里面不用设 |
| 原生 Ubuntu | 本机，命令同树莓派，IP 改为 192.168.10.1 |

然后在 WSL / 虚拟机 / Ubuntu 里检查：`ping 192.168.10.2`。

### 第 3 步：先用 mock 验证，再接 Falcon 和 Gazebo

```bash
# 树莓派
build/leader/leader_falcon --config=src/leader_falcon/config/leader_stage3_pf.conf --device=mock --mock_axis=2
# 电脑
build/leader/teleop_common/mock_follower --leader_ip=192.168.10.2 --wall=true --wall_z=0.47
```
树莓派应打印“已连接电脑端”，之后每秒一行：`循环`和`收包`接近 1000 Hz，`丢包`接近 0，`卡顿`为 0。

通过后，电脑端换成 Gazebo：
```bash
ros2 launch teleop_bringup teleop_sim.launch.py force_feedback:=true leader_ip:=192.168.10.2
```

- 一直停在 `WAIT_STATE`：电脑 ping 不通树莓派、`leader_ip` 写错，或 Gazebo 的控制器还没激活。
- 同一时间只接受一台电脑；先连上的停发 0.5 s 后，另一台才能接入。
- 阶段 1 / 2 的旧配置（`remote_ip` 写具体 IP）用法不变。

---

## 3d. 完整探索流程（tactile_explorer）

玩家选格、接触 → 从端逐级加力并测刚度 → 更新数字孪生 → 推荐最快的路线 → 小车到达终点。规则见 `doc/LMT_项目方案_精简版_v6.pdf`。

> **协议版本已升到 2**（监视包加入逐级加力数据）。树莓派和电脑必须用同一版代码重新编译，否则互相收不到包。

三种从端共用同一套探索程序：

| 从端 | 启动命令 | 用途 |
|---|---|---|
| 模拟板（mock_follower） | `ros2 launch tactile_explorer explore_mock.launch.py` | 只要 Falcon + 一台电脑，先练流程、调 P-F |
| Gazebo fr3 + 软硬板 | `ros2 launch tactile_explorer explore_gazebo.launch.py` | 完整仿真 |
| 真机 Panda | `follower_panda` + `ros2 launch tactile_explorer explore_panda.launch.py` | 真机实验 |

### 编译（Ubuntu 24.04 + ROS 2 Jazzy；WSL、虚拟机相同）

```bash
sudo apt install build-essential cmake git usbutils libusb-1.0-0-dev python3-colcon-common-extensions ros-jazzy-rviz2 python3-opencv python3-numpy python3-yaml python3-matplotlib python3-tk fonts-noto-cjk
source /opt/ros/jazzy/setup.bash
# 只用模拟板：不需要 franka_ros2
colcon build --symlink-install --packages-up-to tactile_explorer leader_falcon --cmake-args -DDHD_ROOT=<DHD SDK 目录>
# 要用 Gazebo：先 source franka_ros2 工作空间，再编译全部
colcon build --symlink-install --cmake-args -DDHD_ROOT=<DHD SDK 目录>
source install/setup.bash
```

### 第 0 步：不装 ROS，直接在终端里玩

```bash
tools/setup/build_leader.sh                                   # 编译 mock_follower 和 leader_falcon
cd src/tactile_explorer
python3 -m tactile_explorer.mock_game play --auto             # 自动操作者玩地图 2：应按 10 次到达终点
python3 -m tactile_explorer.mock_game play --auto --realistic --map random --seed 7 --n_soft 8
python3 -m tactile_explorer.mock_game play                    # 用 Falcon 玩：另开终端运行 leader_falcon（P-F 配置）
python3 -m tactile_explorer.mock_game collect --reps 5 --realistic   # 5 轮 × 25 格，共 125 个计划位，约 12 分钟；只能采模拟板
```

### 第 1 步：不接 Falcon，自动跑一遍

```bash
ros2 launch tactile_explorer explore_mock.launch.py auto:=true
```
自动操作者按推荐完成一次探索，终端最后应显示“核验通过”和总分。

### 第 2 步：接 Falcon（没有树莓派时，主从都在本机）

Falcon 接到 Linux：
- **WSL**：在 Windows 管理员 PowerShell 里安装 [usbipd-win](https://github.com/dorssel/usbipd-win)，然后
  `usbipd list` 找到 Falcon 的 BUSID，`usbipd bind --busid <BUSID>`，`usbipd attach --wsl --busid <BUSID>`。每次重新插拔后要再 attach。
- **虚拟机**：在虚拟机的 USB 菜单里把 Falcon 连接到虚拟机（控制器选 USB 2.0 或 3.0）。
- **权限**：`echo 'SUBSYSTEM=="usb", ATTRS{idVendor}=="0403", MODE="0666"' | sudo tee /etc/udev/rules.d/80-falcon.rules`，
  再 `sudo udevadm control --reload && sudo udevadm trigger`，重新插拔。

```bash
falcon_force_test                 # 软件限力检查；再加 --device_test 在设备上检查
# 终端 1
ros2 launch tactile_explorer explore_mock.launch.py
# 终端 2（先不出力，看方向和循环频率）
leader_falcon --config=src/leader_falcon/config/leader_stage3_pf.conf --pf_gain=0 --pf_damping=0
# 方向正确后，去掉上面两个参数
```
看 Leader 打印的 `循环`：USB 转接（WSL、虚拟机）可能达不到 1000 Hz。之前实测约 205 Hz，频率低时接触更容易振荡，
要用更小的 `pf_gain`；仍不稳定就换原生 Ubuntu。

操作：按住 B0 跟随，移到推荐格上方，往下压到接触后**保持不动**，程序会自动加力；提示“请抬起”后抬手，再去下一格。
提前抬手（手柄上移超过 5 mm）或松开 B0 会中止这次按压，算一次无效。测完后机械臂自动抬起 10 mm 等手，手抬到同样高度才恢复跟随。

**游戏窗口**（`dashboard`，独立进程，随 launch 启动，`dashboard:=false` 关闭；不用 ROS 时 `mock_game play --window`）：

- 左：刚度热力图。灰 = 未知，深红 → 橙 → 黄 → 浅绿 → 深绿连续过渡，位置由标定阈值决定；斜线 = 待确认；蓝框 = 推荐格。
  每格显示编号、刚度和按压次数。01 蓝色圆点、02 紫色方块、03 橙色三角是下一格不同的三条推荐路线
- 右上：力–位移曲线，加载为实线，卸载为虚线，红点为各级稳定点；保留到下一次按压
- 右下：信息栏。结束后换成得分和对比，右上换成真实地图

RViz 里是同样的内容（文字用英文）：S / G = 起点 / 终点，橙色方块和细线 = 小车和实际轨迹，灰线 = 探头轨迹，粗绿线 = 已确认路线。
真实布局和最短路线只在本局结束后显示。窗口每秒最多刷新 5 次，RViz 每秒 10 次，都不在控制循环里。
重新开始：`ros2 service call /explore/reset std_srvs/srv/Trigger`。

### 常用参数

`map:=1|2|random`，`seed:=…  n_soft:=6|8|10`（随机地图），`quarter_turns:=0..3 swap:=true|false`（布局），`log_dir:=…`，`trial_name:=…`。
每次探索保存到 `logs/explore/<run_id>/`，目录名就是 run_id（`trial_name` 或 `--name` 加日期时间，重置多次也不会覆盖）：

| 文件 | 内容 | 何时写 |
|---|---|---|
| `run.json` | 提交号、是否有未提交修改、代码指纹、启动命令、全部参数、地图编号和种子、单位和时钟 | 开局 |
| `presses.csv` | 每次按压一行。`t_start` = 开始接触，`t` = 得出结果。断线时错过的按压 `counted = 0`，不计次数 | 每次按压后 |
| `levels.csv` | 每一级的力和深度，用 `run_id` + `press`（= `presses.csv` 的 `index`）关联 | 同上 |
| `trajectory.csv` | 探头轨迹和力。一次按压对应 `t_start`–`t` 之间的行 | 逐帧 |
| `events.csv` | `start`、`car`（小车每一步）、`hold` / `release`（停车与恢复）、`finish` | 发生时 |
| `result.json` | 结局、核验和评分 | 结束 |
| `truth.json` | 真实布局，只用于核验 | 结束 |

从日志独立复算（不调用项目自己的规划和评分代码），有问题时退出码为 1：

```bash
python3 -m tactile_explorer.check_run logs/explore                  # 检查每一局；装了 ROS 后也可以 ros2 run tactile_explorer check_run
python3 -m tactile_explorer.check_run logs/explore/<run_id> --trace # 另外打印从按压到评分的追溯表
```

加入 `run.json` 之前的旧记录会报“缺少文件”，不能用它检查；2026-12-31 之后的旧记录仍可检查。一局损坏不影响其他局，缺文件的局也会列出。
`--roster 名单.csv` 可以检查名单里的局是否都在（格式见下面的“实验名单”）。

不同情况下应有的文件：

| 情况 | 应有的文件 |
|---|---|
| 有真值的一局（模拟板、Gazebo、赛后填了 `truth_map` 的真机） | 上表七个文件齐全 |
| 没有真值 | 没有 `truth.json`；`result.json` 没有 `correct`，不给分数，汇总时列为“无法核验” |
| 还没开局就保护停止 | 七个文件都在；`events.csv` 只有一行 `finish`，`t_start`、用时和分数为空，轨迹可以是空的 |
| 中途退出 | 结局 `aborted`，没有 `finish` 事件和用时 |
| 批量采集（`collect`） | `run.json`、`presses.csv`、`levels.csv`、`trajectory.csv`、`truth.json`，加上 `plan.csv`、`collect.csv`、`collect.json`；`events.csv` 只有表头，没有 `result.json` |

记录写入失败（磁盘满、没有权限）时，探索节点会提示并每秒重试；没有保存成功之前不能 `/explore/reset`。
`result.json` 最后写：它存在就表示这一局写完了。

### 批量采集

```bash
python3 -m tactile_explorer.mock_game collect --reps 5 --realistic                          # 写到 logs/collect/mock_follower/<run_id>/
python3 -m tactile_explorer.mock_game collect --reps 5 --realistic --resume <上一批的目录>  # 接着采没完成的，写进新目录，旧文件不动
python3 -m tactile_explorer.check_collect logs/collect/mock_follower --backend mock_follower   # 独立核查，不完整时退出码为 1
```

- 每个计划位只留第一个有效测量，“不确定”也算。按偏、按在板外、断线没看到接触、无效的按压照样记录，但不占用计划位，同一位最多再按到 3 次（`--max_attempts`）。
- `presses.csv` 里的格子和 `label` 是**实际接触的那一格**；计划格在 `recommended_*` 和 `collect.csv` 里。
- 续采要求地图、种子、参数和从端程序都相同，否则拒绝，要另立批次。
- 2027-01-01 之前采的数据没有计划位，格子和标签直接取自计划，不能证明实际按的是哪一格，**不要用于正式统计**。
- 目前没有 Gazebo 的采集程序；模拟板的数据不能标成 Gazebo。

测量数据异常时不判软硬，格子保持原状态（未知格不能通行），并提示重新按压；连续 3 次会提示停下检查：

| 情况 | 处理 |
|---|---|
| 位移正常 | 计算刚度 |
| 位移变化在 ±0.1 mm 以内 | 每级力稳定、且连续两级都很小，才判极硬（≥ 15） |
| 力增加，深度却减小超过 0.1 mm | 测量无效，检查位移测量和坐标方向 |
| 扣除 c0 后位移低于 −0.1 mm | 测量无效，检查 c0 标定 |
| 力或位移不是有效数字、力没有逐级增加、位置读数卡死 0.1 s、位置一个周期突跳超过 3 mm | 测量无效 |

0.1 mm 是初值，真机上用厚钢块反复按压后再定（从端 `--assist_depth_tol`，探索程序 `press.depth_tol`，两边必须一致）。
从端（C++，`checkLevels`）和探索程序（Python，`check_levels`）规则相同，共用 `teleop_common/test/press_cases.csv` 测试；改规则时先改这份表。

**按压失败不等于整局失败。** 失败的代价体现在用时和按压次数里，已探索的地图、路线、小车位置和计时都保留：

| 情况 | 分类 | 能否重按 | 计时 |
|---|---|---|---|
| 达到硬格标准、5 N 或 8 mm | 正常 | 需要时可以 | 继续 |
| 提前抬手、松开 B0、横向滑动、加载中离开板面 | `INVALID` | 可以 | 继续 |
| 上表的测量无效 | `INVALID` | 可以 | 继续 |
| 力超过 8 N | `INVALID`，停止加力、卸载并暂停 | 恢复正常后可以 | 继续 |
| 力信号失效、通信中断、卸载没有完成 | `FAULT`，暂停并检查设备 | 恢复正常后可以 | 继续 |
| 刚度在软硬之间、接触不稳、超时 | `UNCERTAIN`，提示复测 | 可以 | 继续 |
| Panda 碰撞保护、急停、外力超过 force_stop | 整局终止，无成绩 | 不可以 | 停止 |

评分（`scoring.py`，`scoring_version = time_efficiency_v1`）：

得分 = 100 × min(1, 理想用时 / 实际用时)，保留 1 位小数。

- 理想用时：事先知道真实布局，沿最短可通行路线逐格按过去，小车同时跟进。等长的最短路线有多条时取推演用时最短的。每张地图单独计算
- 实际用时：从开始到小车到达终点，包括思考、误按、重按、中止、卸载、可恢复故障的暂停和小车折返
- 按压次数、无效次数、操作失误、路线长度只作统计，不再扣分
- 只有安全到达终点且通过真实布局核验才有分数；超时、陷车、误通行、退路断开、没有路线、机械臂保护停止和中途退出都没有
- 真机没有真值地图或起终点对不上时，只保存数据，不给理想用时和分数
- 时间上限 = 整块板上最慢的路线（走满 24 格）的预计用时 × 1.2，按初值约 143 s。`time_limit` 参数可以覆盖

地图 2 按初值：理想 38.9 s、8 次、8 步。用时 38.9 / 42.79 / 49.63 / 80 s 分别得 100.0 / 90.9 / 78.4 / 48.6 分。

结局的优先级：机械臂保护停止 > 超时 > 其他。用时达到上限的那一帧，即使小车本来会到终点，也算超时。

候选路线数量（`RoutePlanner.stats()`，只在地图变化时重算）：全部 8512 条；`remaining` 只排除经过软格的，未知格和待确认格仍算可能；
`active` 是实际参与推荐的；`verified` 是全部格子都确认为硬的。复测纠错使路线恢复时，另记 `restored`。完成一局不需要排除到只剩一条。

**小车走过的格子又测出相反结果时**，小车不再前进（正停在该格就退回上一个硬格），首选变为复测该格（路线已打通也一样）：

| 复测结论 | 处理 |
|---|---|
| 硬 | 继续前进 |
| 软 | 本轮失败，结局 `false_pass`，`result.json` 的 `passed_soft` 记录误通行的格子 |
| 仍不能确认 | 小车能沿硬格到终点或回到起点就继续；否则本轮失败，结局 `cut_off` |

断线和数据失效的检测（从端 `press_assist.hpp`，显示端 `press.py`、`explorer_node.py`）：

| 情况 | 处理 |
|---|---|
| 按压中主端断流，或主端报告自己因故障松开（命令包 `kCmdFlagFault`） | 卸载，暂停；不算玩家提前抬手 |
| 不在按压时断流或传感器失效 | 从端进入 `HoldComm` / `HoldSensor`：水平不动、退到板面以上；恢复 0.5 s 且手抬到探头高度后才继续 |
| 力信号卡死 0.1 s、下压 15 mm 力仍不上升 | 力信号失效 |
| 接近板面时已顶住却没有力、力的方向相反 | 暂停，检查传感器和 `wrench_sign` |
| 显示端收不到从端数据 | 位姿、按压状态（或旧方法的力）各自计时，任何一路过期就暂停，1 s 后提示；独立定时器继续计时并判断超时 |
| 显示端断线期间开始的按压 | 没有亲眼看到接触：不论恢复时在稳定、加载还是卸载，结果都作废，格子不变，要求重按，不计入次数；计时继续 |
| 断线前已经看到接触的按压 | 接触位置可信，恢复后结果照常采用 |
| 从端程序重启，按压编号从头开始 | 自动识别。局限：协议没有启动编号，断线期间重启又恰好按到相同编号时，只能靠“级数变少”识别 |

“卡死”按读数一位不变来判断。Gazebo 静止时的读数是否也会有微小变化还没有验证，接入时要检查。

**暂停期间小车也不动**：从中止的那一刻起停车，恢复后重新等满一步再走；计时不停。结局一旦确定（包括急停），不会再被后面的事件改变。

“恢复正常”由从端判断：探头已抬起，力信号有效、接近 0 N，命令不断，B0 按住，连续 0.5 s。整局终止后，要人工检查、重新启动从端，才能
`/explore/reset`。用模拟从端可以演练：`mock_game play --auto -- --sim_fault=force_spike`（还有 `force_lost`、`force_frozen`、`pose_frozen`、`pose_jump`、`comm_lost`、`monitor_lost`、`robot_stop`；加 `--sim_fault_air=true` 改为悬空时注入）。

从端的停止逻辑（`press_assist.hpp`，由 `test_press_assist.cpp` 的 `testStopLogic` 逐条测试）：

| 项目 | 规则 |
|---|---|
| 失去接触 | 低于 0.5 N 不到 0.25 s 算弹跳，达到 0.25 s 算离开。稳定阶段离开：自动重试一次，再离开就结束；加载阶段离开：本次无效 |
| 加载中弹跳 | 弹跳的那一帧照样检查深度和 6 s 总时限；没有接触时读到的深度不用来判软 |
| 自动退回 | 1 s 内没有退开 5 mm 就停止；目标高度有上限 |
| 重试的稳定时限 | 从再次接触开始计 1.5 s，不含慢速下降的时间 |
| 8 N 中止 | 滤波后的力达到 8 N，或未滤波的力连续 2 ms 达到 8 N |
| 卸载完成 | 实际力低于 0.5 N 持续 0.05 s，并且探头已抬起。3 s 内做不到：结果作废，暂停检查 |

8 N 是测量中止，不是安全保护。真机另有三层独立保护：`follower_panda` 的 `force_stop`、控制柜碰撞检测、急停按钮。

逐级加力的参数在从端（mock_follower）用 `--assist_*` 设置，默认值就是方案 v6 的数值，**只能作为仿真初值**，全部列在
`teleop_common/press_assist.hpp`。标定后 `--assist_k_hard`、`--assist_c0` 必须与 `explorer_*.yaml` 的 `k_hard_min`、`c0` 一致。
`--assist=false` 恢复为手直接控制下压。

### 离线实验、标定和汇总（不需要 ROS）

```bash
cd src/tactile_explorer
python3 -m tactile_explorer.offline_sim                      # 固定地图 672 次；FAST 是现在的规则，A0–A2 是旧规则对照
python3 -m tactile_explorer.offline_sim --random_maps 1000   # 另加随机地图，检查结论能否推广
python3 -m tactile_explorer.experiment calibrate calib.csv --out press.yaml # 由标定数据算阈值和 c0
python3 -m tactile_explorer.experiment blind blind.csv --params press.yaml  # 盲测统计
python3 -m tactile_explorer.experiment summary <log_dir> --roster 名单.csv    # 汇总；不给名单时不能当作正式统计
python3 -m pytest test                                       # 单元测试
```
**标定（calibrate）**：`calib.csv` 是 `presses.csv` 的副本，填好 `label` 列（steel = 厚钢块，用来求系统柔度 c0；hard / soft / soft_edge）。
同目录要有 `levels.csv`，或用 `--levels` 指定；合并多局时两个表都要合并。钢块、硬、软、邻硬软各至少 3 次有效，不够就不输出配置。
除 `press.yaml` 外还会写 `press.calib.json`，记录用过哪些按压。仿真没有钢块时加 `--simulation`，得到的配置会标明不能用于真机。

**盲测（blind）**：另采核对集，三类各至少 2 次。每次按压用冻结的配置按在线规则重放（逐级数据、停止原因、滑动），
不是拿一个刚度数值比阈值。输出真值 × 判定矩阵，不确定和无效都留在分母里。以下任一条都不放行（退出码 1）：误判、
正确次数不够、与在线判定不同、用了标定时的数据、没有钢块标定。通过也只表示数据条件满足，不能代替现场验收。

**实验名单**：CSV，表头 `run_id,kind`，可以加其他列。`run_id` 写目录全名，或日期时间之前的计划名；`kind` 是 `formal`（正式首测）、
`retake`（补测）或 `trial`（试录）。汇总只统计 `formal`，失败和缺失的局都留在分母里。平均用时、按压和得分只算**核验成功**的局：
到达终点但走过真实软格的，列为“核验失败”。汇总前每一局都先用 `check_run` 复算，有问题的列为“日志检查未通过”，留在分母里但不进平均。

### TDPA

有时延或接触振荡时，先降 `pf_gain`、加 `pf_damping`；仍不稳定就给 Leader 加 `--tdpa=true`。
这是主端单端口的无源观测器 / 无源控制器，能量和注入阻尼记录在 `leader_control.csv` 的 `tdpa_energy`、`tdpa_damping`。

### 真机 Panda

```bash
# 连机械臂的电脑：实时内核 + libfranka 0.9.x（不需要 ROS）
cmake -S src/follower_panda -B build/panda -DCMAKE_PREFIX_PATH=<libfranka 目录>
cmake --build build/panda -j && build/panda/test_safety
build/panda/follower_panda --config=src/follower_panda/config/panda.conf
```
首次上真机按顺序来，每步通过再做下一步，急停始终在手边：
1. 填好 `panda.conf` 里标 `<<<` 的项，`workspace_min` 的 z 高于桌面。**先不写 `wrench_sign`**。
2. Leader 加 `--mode=0 --kp=0 --kd=0`（不出力），小范围空载跟随，确认方向。
3. 慢慢压软垫，看 Leader 打印的 `f_ext` 的 z：为正就写 `wrench_sign = 1`，为负写 `-1`。
4. P-F 从 `--pf_gain=0.1` 开始。
5. 低力分别触发 `force_stop`、控制柜碰撞检测和急停，确认机械臂停下、探索程序显示“本轮终止”。没有验收前不做逐级加力。

`follower_panda` 还没有接入逐级加力。接入时必须在启动处调用 `PressAssistParams::requireRealParams`：`panda.conf` 里没有逐项写明的参数会被拒绝。

外力超过 `force_stop`、按 Ctrl+C 或 libfranka 报错时程序会停止并退出，不会自动恢复。
姿态保持启动时的值。显示和探索程序可以在另一个系统或机器上运行，把 `monitor_ip` 设为它的 IP。

### 视觉定位

`explore_panda.launch.py use_vision:=true`，需要另外启动相机驱动（发布 `/image_raw` 和 `/camera_info`）。
四个角标记（默认 10、11、12、13 = 左上、右上、右下、左下，DICT_4X4_50）贴在板的**底座**上，不随板旋转；0、1 号贴在起点、终点旁边。
手眼标定：探头尖端依次对准四个角标记中心，每次调用一次 `ros2 service call /board/add_point std_srvs/srv/Trigger`，
误差小于格宽的 1/4 才会保存。板移动后调用 `/board/relocate`，再调用 `/explore/reset`。

---

## 4. 协议（`teleop_common/protocol.hpp`）

固定长度、小端、`#pragma pack(1)`，`static_assert` 检查大小。命令包 120 B，状态包 144 B，1 kHz 下每方向约 1 Mbit/s。

公共头：`magic, version, type, seq, t_send_ns, echo_seq, echo_t_ns, echo_delay_us`
命令包：`mode, clutch, flags, p_target[3], q_target[4], v_target[3]`
状态包：`p_actual[3], q_actual[4], v_actual[3], f_ext[3], status`
监视包（从端 → udp_monitor，50003，200 Hz，204 B）：状态包内容 + `joints[7]`，只供显示和探索

相对方案的两处补充：`echo_delay_us`（扣掉对端停留时间，RTT 更准）和 `flags` 里的 `NoTarget`（Leader 等待第一个状态包期间也能发包，让 Follower 学到地址）。改协议时要同时改 `kProtocolVersion`。

---

## 5. 主要参数速查

| 位置 | 参数 | 默认 | 说明 |
|---|---|---|---|
| Leader | `scale` | 2.0 | 位置缩放 s |
| Leader | `axis_map` | `-1 0 0  0 -1 0  0 0 1` | Falcon → 机器人基座的旋转 R，**需实测** |
| Leader | `kp` / `kd` | 100 / 1.0 | P-P 增益（设备空间） |
| Leader | `force_limit` | 10 | 只能调低 |
| Leader | `watchdog_ms` | 50 | 断流多久清零力 |
| Leader | `stall_ms` | 50 | 控制周期间隔超过它视为卡顿：力清零、强制松开 |
| Leader | `hw_watchdog_ms` / `require_hw_watchdog` | 20 / true | Falcon 硬件断力看门狗；不支持时默认拒绝运行 |
| Leader / 桥接 / mock_follower | `spin_us` | 自动 | 每周期忙等微秒数。不写、`auto`（桥接节点用 -1）= WSL / 虚拟机 0，实体机和四核树莓派 100；也可写具体数字 |
| udp_baseline | `spin_us` | 100 | 基线测量保留忙等；虚拟机里 `SPIN_US=0 run_baseline.sh ...` |
| 控制器 | `translational_stiffness` / `translational_damping` | 300 / 50 | K (N/m) / D (N·s/m)，阻尼比约 0.65-0.85。上一组 150/12 欠阻尼（超调 23%）；旧默认 800 在 Gazebo 里振荡 |
| 控制器 | `rotational_stiffness` / `rotational_damping` | 10 / 1.0 | 姿态误差现在用完整转角（以前 sin(θ/2) 只有一半刚度）；旋转阻尼不要太大（腕部惯量小） |
| 控制器 | `nullspace_stiffness` | 0.5 | 保持肘部姿态 |
| 控制器 | `workspace_min/max` | [0.25,−0.4,0.05] / [0.75,0.4,0.8] | 工作空间盒 |
| 控制器 | `max_linear_velocity` | 0.5 | 目标限速 (m/s) |
| 桥接 | `watchdog_ms` | 100 | 超时不再发布目标 |

---

## 6. 排错

- **Leader 一直 WAIT_STATE**：Follower 没回包。检查 IP / 端口 / 防火墙（`sudo ufw allow 50001:50002/udp`），以及桥接节点是否收到了 `/teleop/ee_pose`（`ros2 topic hz /teleop/ee_pose`）——没有机器人状态时桥接节点不回包。
- **控制器激活失败**：`ros2 control list_hardware_interfaces` 看接口名；如果 franka_ros2 版本的模型接口名不是 `fr3/robot_model`、`fr3/robot_state`，改 `arm_id` 或控制器里的接口名。
- **launch 切换控制器失败**：把 `switch_delay` 调大（Gazebo 启动慢）；或 `initial_controller:=<franka 示例里的控制器名>`；也可以手动：
  `ros2 run controller_manager spawner teleop_cartesian_impedance_controller -p <yaml> --inactive` 然后
  `ros2 control switch_controllers --deactivate gravity_compensation_example_controller --activate teleop_cartesian_impedance_controller`。
- **控制器拒绝激活（refusing to activate … outside the workspace box）**：机械臂不在 ready 位姿附近。确认初始控制器是 `gravity_compensation_example_controller`，或重启 Gazebo。
- **Boost 找不到 / Asio 编不过**：`-DTELEOP_UDP_BACKEND=POSIX`。
- **bind() failed on port 5000x**：端口被之前没关掉的程序占着（现在不再允许两个进程共用同一 UDP 端口，以免静默抢包）。用 `ss -ulpn | grep 5000` 找到进程并关掉。
- **新增益在 Gazebo 里振荡**：先退回 `translational_stiffness: 150`、`translational_damping: 35`（只加阻尼）；还不行再退回 150/12、5/0.6。
- **无法打开触觉设备：硬件力看门狗不可用**：SDK 或 Falcon 不支持 `dhdSetWatchdog`。确认风险后可加 `--require_hw_watchdog=false`。
- **Gazebo 实时因子 < 1**：会表现为额外的“时延”。实验时记录实时因子；对照组可以用 mock_follower。
- **循环 overruns 偏多**：普通内核下偶尔几个正常；多的话关掉无关程序，或给 Leader `sudo nice -n -20`。
- **扫档中途 `[sweep] Leader exited with code N`**：看该运行目录里的 `leader_console.log`。常见是端口被占（上一次的 Leader 或
  mock_follower 没关）、Falcon 打不开 / 硬件看门狗不可用、设备读取连续失败（约 100 ms 后退出）。
- **summary.md 里大量无效运行（stalls）**：Leader 机器调度不稳（虚拟机、CPU 被占满）。先在 PC B 上单独跑
  `run_baseline.sh lan` 看 `max gap` 和会话数；PC B 是虚拟机时把 `spin_us` 改 0。不要把有卡顿的运行当作时延效应。
- **summary.md 里出现 COMM_LOST**：恒定延迟不会触发 Leader 看门狗；看是否加了 `LOSS` / `JITTER`、网线 / 交换机是否断过。
  加 jitter/loss 做进阶实验时可适当调大 `watchdog_ms`（例如 `EXTRA_ARGS="--watchdog_ms=100"`），并在报告里写明。
