# S3 键盘仿真交接与 80 分样例复算

本指南涵盖 Gazebo 中的 FR3 探头控制、三材料识别、路线推荐、虚拟小车通行及赛后核验。S3 已完成真人键盘整局，本期键盘验收免录像。复现无需实体手柄、树莓派或机械臂。

[启动仿真](#play) · [规则](#rules) · [评分](#score) · [真人局复盘（含路线）](#example) · [换机与构建](#build) · [已完成工作](#progress) · [源码索引](#code) · [完整终端命令表](S0-S3_Common_Terminal_Command.md)

| 使用场景 | 入口 | 复现目标 |
|---|---|---|
| 已构建的实验机 | [键盘启动](#play) | 测量单格、抬起换格，直至小车到达终点 |
| 仅安装 Python | [离线样例](#example)（含通关路线） | 独立复算得到 80.0 分，无需 ROS |
| 已配置 Jazzy 和 Franka 仿真环境 | [编译与检查](#build) | 依次验证模拟板、Gazebo 自动局和键盘局 |
| 开发与实验 | [工作清单](#progress) 和 [代码入口](#code) | 追踪测量、地图更新、推荐与计分的关系 |

> **版本依赖**　使用 Git 时核对键盘窗口、RViz 棋盘及新版评分是否齐备。交接包须解压至独立目录。源码包不含 ROS、Gazebo、Franka 依赖、编译产物或现场设备配置授权。

<a id="play"></a>

## 1. 键盘仿真启动与单格测量

在 Ubuntu 图形桌面打开 Bash，退出 Conda，进入含 `src/` 和 `install/` 的已构建仓库。每次只运行一局。先查 UDP 端口归属，确认上一局已退出。不同 ROS 域仍共用本机端口。

```bash
pwd
ss -lunp | grep -E ':(50001|50002|50003)\b'
```

端口空闲后在原终端执行。域 74 为示例。共享网络时选空闲实验域，所有终端保持一致。

```bash
source install/setup.bash
export ROS_DOMAIN_ID=74 GZ_PARTITION="lmt_s3_${USER}_74" GZ_IP=127.0.0.1
unset ROS_LOCALHOST_ONLY
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
ss -lunp | grep -E ':(50001|50002|50003)\b'
ros2 pkg executables tactile_explorer | grep keyboard_operator
ros2 launch tactile_explorer explore_gazebo.launch.py \
  keyboard:=true map:=2 headless:=true rviz:=true dashboard:=true \
  trial_name:=HUMAN_KBD_P02
```

将 `P02` 替换为个人编号。`headless:=true` 仅隐藏 Gazebo 原生窗口，物理仿真、RViz 俯视图、看板和键盘窗口仍运行。键盘模式须关闭自动主端，待位姿、接触力及对局状态就绪后操作。

### 首次探测（E、等待、Q）

1. **接合。** 单击键盘小窗，等它显示就绪，再按 `Enter`。初始在板外时，跟随底部箭头移入。首次接合前时间保持 0，接合后的第一帧有效数据开始计时。
2. **选格。** 按看板蓝框推荐或自选未知格。用 `W A S D` 或方向键平移，按住 `Shift` 微调，使探头实测圆点对准格心，避开格线。
3. **探测。** 按住 `E` 下压，出现「稳定接触」或「逐级加载」后松开。控制器自动加载、采样并卸载。4 秒仅用于路线估时。
4. **抬起。** 卸载后探头回升，键盘目标仍需上移。出现「请抬起」时按住 `Q`，直至显示「自由移动」且离板至少 8 mm，再横移。
5. **继续。** 根据判定、推荐与小车位置选格，优先完成系统复测。显示「已连通」后等待小车到达，确认终局保存后按 `Esc` 退出。

空格或切窗会松开离合。返回键盘窗口按 `Enter` 重新接合，计时延续。若仍暂停，先查反馈。反馈恢复且提示抬起时按住 `Q`。测量中提前抬起会中止本次测量。新局须重新接合。

默认整局不限时，加载、通信和卸载保护独立生效。控制器、窗口、UDP 端口与按键异常见[终端指南的排错表](S0-S3_Common_Terminal_Command.md#faq)。

<a id="rules"></a>

## 2. 探头测量与小车通行规则

**5×5** 棋盘初始仅起点已确认。列从左至右 A–E，行从上到下 1–5。固定地图 2 含 18 格硬、3 格中、4 格软。未旋转、未交换时从 **A1** 出发，终点为 **E5**。棋盘几何、起终点已知，开局只确认起点可通行，终点须测量。在线规划无法读取材料真值。

| 看到什么 | 代表什么 | 下一步 |
|---|---|---|
| 灰色 | 尚未测量 | 可以选它探测，小车先等 |
| 绿色，硬 | 目前判定可通行 | 若与小车所在的硬格区连通，小车可沿已确认路线行进 |
| 橙色，中；红色，软 | 两类均阻断 | 排除经过该格的路线，看看板新推荐 |
| 黄底斜线 | 结论冲突或待确认 | 小车暂不进入，按提示补测 |
| 蓝框、01 / 02 / 03 | 首选探测格和不同下一格的备选 | 可自由选择，偏离推荐只作记录 |

探头可跨格移动，悬空经过时格子仍为未知。小车沿推荐路径上已确认的硬格行进，仅能上下左右移动，改道时可能折返。应分别记录首次连通、最终稳定连通和到达。通关无需测遍 25 格。

### 推荐格与小车位置的关系

规划器排除已知阻断路线，暂将未知格视为可通行，估算探头与小车并行运动的到达时间。若估时相同，优先选择与其他快速路线共享格子较多的路线。系统推荐该路线上靠近探头的待测格，最多另列两项备选。必要时优先复测。

**路线按预计到达时间推荐，探索分按计分探测次数计算。** 默认估时为按压 4 秒、探头移动 0.8 秒/格、小车每步 0.5 秒。近路若仍需探测 3 格，稍远路线仅需 1 格，后者可能更早连通并少测两次。推荐路线未必得满分。

### 材料判定依据

球形探头接触后，从端逐级加载并记录稳定力与压入深度。力增量相近时，压入越浅通常表示刚度越高。程序检查各级数据的一致性，达到停止条件后卸载并确认离板。力或位置无效时记录异常并提示处理。

地图 2 的 Gazebo 格距为 40 mm。仿真默认刚度边界为软 ≤ 1.0、中 1.2–2.5、硬 ≥ 3.0 N/mm。落在间隙、数据不足或各级不一致时可能要求复测。**判硬须结合多级数据，单次峰值力或变形量不足以判定。** 看板右上曲线中，实线表示加载，虚线表示卸载，红点表示稳定读数。点击格子查看历史，返回控制窗口后重新接合。

<a id="score"></a>

## 3. 探索分与同分排序（示例 10 次探测得 80 分）

`exploration_v2` 仅对到达且真值核验通过的对局评分。赛后按真实布局计算最短通行步数。起点已知，计数从下一格开始。

**探索分 = 100 × min(1, 最短可通行步数 ÷ 计分探测次数)**，保留一位小数。

| 情形 | 计分探测如何变化 |
|---|---|
| 在未知格取得一次读数，包括测到中、软，或首次得到不确定 | +1 |
| 有明确结论后自己决定再测，或这次发现与旧结论冲突 | +1；原地按不增加移动格数 |
| 系统需要补测，格子仍为未知或待确认 | 后续同格复测合并到该探测组，直到明确；换格后再回来仍合并 |
| 无效、板外、设备故障、断线漏记 | 单列，主分和移动格数不增加 |
| 未到达、保护终止、核验失败或没有匹配真值 | 留空；保留结局和已完成进度 |

同布局、同起终点且同分时，**探头移动格数**少者优先，再相同则并列。从起点开始，按计分探测顺序累计行差和列差的绝对值。例如 B1→C2 计 2 格，格内微调忽略。小车步数、探头移动格数、总按压与计分探测分别统计。

| 地图 2 的例子 | 计分探测 | 移动 | 探索分 | 结论 |
|---|---:|---:|---:|---|
| 理想情况 | 8 | 8 格 | 100.0 | 每次都选通路上的硬格 |
| 两种选格顺序 | 10 | 12 / 42 格 | 均为 80.0 | 同分时 12 格优先 |
| 多一次主动复测 | 11 | 取决于选格 | 72.7 | 重测有成本 |
| 操作慢 164.9 秒 | 同样 10 次 | 同样 12 格 | 均为 80.0 | S1 快慢对照，两局旧时间分为 85.8 / 18.5 |

`legacy_time_score` 仅供历史对照，旧局按原版本复核。单局探索分受选格偶然性影响。比较策略时，先比较匹配布局下的安全完成率，再比较成功局的计分探测与移动格数。练习、脚本、自动和真人数据分组统计。

<a id="example"></a>

## 4. 真人键盘局复算与地图 2 路线

**HUMAN_KBD_001_20270102_125844** · 2027-01-02 · 本机 Gazebo · 真人键盘（操作者确认）。日志中 `keyboard:=true` 标识键盘模式。两套复算结果一致，均为 `done`、`correct=true`、80.0 分。日志可核对轨迹与结果，但无法区分人工与脚本输入或核实每次焦点切换。

| 实际发生的事 | 复盘 |
|---|---|
| 探头选格 | B1 → B2 → C2 → C1 → D2 → D3 → E3 → E2 → E4 → E5 |
| 判定 | B2、D3 为中，其余 8 格为硬。本局没有按到软格。 |
| 小车轨迹 | A1 → B1 → C1 → C2 → D2 → E2 → E3 → E4 → E5，全程 8 步，真值误通行 0 |
| 额外 2 次探测 | B2、D3 两次探测用于排除阻断路线，各计 1 次。先探 E3，再探测未知的 E2，两次独立计数。 |
| 探头移动 | 1 + 1 + 1 + 1 + 2 + 1 + 1 + 1 + 2 + 1 = **12 格**。C1→D2 横纵各 1，E2→E4 跨 2 格。 |
| 实际与计分 | 总按压 10，计分探测 10，系统复测 0，无效 0，故障 0。8 ÷ 10 × 100 = **80.0 分**。 |
| 连通和到达 | 第 256.20 秒硬格首次连通，第 256.35 秒小车抵达 E5。终局墙钟 256.35 秒，旧版对照分 15.2。默认不限时。 |

**日志字段**：`presses.csv` 的行列从 0 开始，例如 `(0,1)` 是 B1。`events.csv` 里的 `car` 记录小车实际走过的格子。`result.json` 的 `optimal_path` 只表示最短参考路径，玩家可走另一条安全通路。日志时刻是单调时钟，减去 `start` 事件时刻可和看板对齐。

### 在普通电脑上离线复算

仓库与交接包均附[真人局样例](../examples/HUMAN_KBD_001_20270102_125844/)。样例将 CSV 换行统一为 LF，并将 `run.json` 中的个人主目录替换为 `/home/group/`，原始记录保留在采集机。以下命令从含 `src/` 的项目根目录执行。需要 Python 3.10+，无需安装游戏。

```bash
RUN=examples/HUMAN_KBD_001_20270102_125844
python3 -I tools/analysis/independent_check_v2.py "$RUN"
```

应看到「全部一致」、`done`、最短 8 步、80.0 分。脚本独立读取逐级力–位移、事件、位置和真值。装好软件后，在同一目录追加核验：

```bash
source install/setup.bash
python3 -m tactile_explorer.check_run "$RUN" --trace
```

### 新局复算与归档

终局保存后，将示例路径替换为终端输出目录，核对局号与时间戳。

```bash
ls -dt logs/explore/HUMAN_KBD_P02_*/
```

```bash
RUN=logs/explore/HUMAN_KBD_P02_替换为实际时间戳
python3 -m tactile_explorer.check_run "$RUN" --trace
python3 -I tools/analysis/independent_check_v2.py "$RUN"
```

交接完整局目录、两套复算输出与退出码，注明局号、输入方式、操作日期和异常。无需录屏。保护停止局可通过日志核验且无分。分数截图不足以复核，一局数据也无法估计推荐的效果。

| 查什么 | 看哪份文件 |
|---|---|
| 本局版本、启动参数、地图方向与种子 | `run.json`；仿真物性快照在 `scene.json` |
| 选了哪格、是否跟随首选、质量和停止原因 | `presses.csv`，按 `index` 对应 `levels.csv` 的 `press` |
| 哪一级力和压深支持判定 | `levels.csv`，单位 N、mm；结合 `trajectory.csv` 查实际位置、高度和卸载 |
| 开始、停车、恢复、连通、小车和结局 | `events.csv`；用同一局 `result.json` 核对计数与探索分 |
| 真实布局和赛后误判 | `truth.json`；只允许赛后使用 |

<a id="build"></a>

## 5. 环境依赖与跨机复现

已构建的实验机直接执行第 1 节。换机时解压至独立目录并替换绝对路径。避免复制原机的 `install/`、`build/`、`log/` 或引用旧工作区的 Python 路径。

本机参考：Ubuntu 24.04 x86_64、ROS 2 Jazzy、Gazebo Harmonic（Sim 8.16.0）、Python 3.12、`franka_ros2` v3.6.1、`franka_description` 2.9.0、`libfranka` 0.20.5。还需有 Jazzy 对应的控制器、`ros_gz`、`gz_ros2_control`、RViz、Tk、NumPy 和 Matplotlib。仓库使用现有的 Franka 仿真工作区。这些第三方软件请用组内已核对的版本或官方配套安装。**只有 Python 的电脑可先做第 4 节。**

### 在组内电脑复现

在 ROS 桌面终端进入解压后的根目录（下方第一行是原机路径）。从零安装依赖见 [ROS Jazzy](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) 与 [franka_ros2](https://github.com/frankarobotics/franka_ros2/tree/v3.6.1)。检查第三方工作区是否已构建。

```bash
cd ~/LMT-teleop_ws/LMT-teleop    # 换机用解压后的仓库路径，目录内应有 src/
source /opt/ros/jazzy/setup.bash
source ~/franka_ros2_ws/install/setup.bash
if [[ -f ../franka_overlay/install/local_setup.bash ]]; then
  source ../franka_overlay/install/local_setup.bash
fi
command -v colcon
for p in franka_gazebo_bringup franka_robot_state_broadcaster franka_semantic_components gz_ros2_control ros_gz_sim rviz2; do
  ros2 pkg prefix "$p" || echo "待补依赖：$p"
done
/usr/bin/python3 -c 'import tkinter, numpy, matplotlib, rclpy; print("Python OK")'
```

缺依赖时先停。原机的 `franka_robot_state_broadcaster` 是单独编译的覆盖层。只有基础层缺这个包，且本机有同版源码时，才在独立新目录补建，具体命令见[终端指南 S0](S0-S3_Common_Terminal_Command.md#s0)。换机后勿照抄原机绝对目录。

```bash
colcon list
colcon build --symlink-install --packages-up-to \
  tactile_explorer teleop_common teleop_bringup teleop_controllers \
  --parallel-workers 4 --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
ros2 pkg prefix tactile_explorer
ss -lunp | grep -E ':(50001|50002|50003)\b'
ros2 pkg executables tactile_explorer | grep keyboard_operator
ros2 launch tactile_explorer explore_gazebo.launch.py --show-args
```

项目根目录即 colcon 工作区。请勿将整个仓库置于另一工作区的 `src/` 并同时加载两套安装。每个新终端优先加载本仓库的同名包。两份指南均以 ROS 域 74 为例。

### 分级验证

先验证无需 ROS 图形或实体设备的模拟板局，确认 `mock_follower` 来自本次构建。

```bash
command -v mock_follower
python3 -m tactile_explorer.mock_game play --auto --map 2 --name TEAM_MOCK
```

按第 1 节设置域和分区。Gazebo 自动局保存退出后再启动键盘局。每次仅运行一个主端，`keyboard:=true` 使用本机回环地址。

```bash
ros2 launch tactile_explorer explore_gazebo.launch.py \
  map:=2 auto:=true headless:=true rviz:=false dashboard:=false \
  trial_name:=TEAM_GZ_AUTO
```

**验收条件**　模拟板完成整局。Gazebo 的阻抗控制器切至 `active`，自动局结果为 `done` 和 `correct=true`，且核验通过。键盘模式可测量指定格并恢复自由移动。关闭 Gazebo 原生窗口后物理仿真继续运行。图形性能不足时保留看板并关闭 RViz。

| 现象 | 接手人先做什么 |
|---|---|
| 命令找不到 / 只有旧入口 | 先查 `pwd`、`ros2 pkg prefix tactile_explorer`，核对工作区、五个新增文件、构建摘要，重新加载环境 |
| 没有推荐或提示等待状态 | 在第二个同域终端查 `ros2 control list_controllers`、`ros2 topic info /teleop/press`；再查终端 A 第一条启动错误 |
| 窗口就绪，按键无反应 | 先点击键盘窗口，再按 Enter。若无法横移，先用 Q 抬起至 8 mm 以上 |
| 仿真提示设备故障或失效 | 松开操作并保存日志，确认恢复提示后再接合抬起。反复出现先停测，不放宽保护阈值 |
| 日志里状态 1000 Hz、命令约 100 Hz | 回传状态和键盘输入方向不同，丢包要看对应方向的序号。停局后保留同一时段的桥接记录 |
| 用时超过 143 秒 | 新版默认不限时。本局核对 `time_limit`、`scoring_version`，按实际结局复算 |


<a id="progress"></a>

## 6. 本机验证结果与局限

本期验收截至 S3 真人键盘仿真。旧版时间评分记录单列。实体手柄、双机通信、现场实验和正式采集均未纳入本次验收。材料模型仅适用于当前仿真配置。

| 进度 | 已交付的具体能力 | 核验依据 |
|---|---|---|
| S0 工作区 | Jazzy、Gazebo、控制器、桥接、独立状态广播覆盖层和本机包来源 | 本机完成构建；现场的网络与真机资源仍待实验室确认 |
| S1 模拟板 | 自动整局、随机图、保护停止、同路不同速度与同分不同移动对照。独立复算 21 局旧分和 15 类篡改 | 地图 2 与慢局均 80.0 分；主动重测和系统补测有独立判例。新版兼顾旧日志，汇总按评分版本分开 |
| S2 Gazebo | 带探头机械臂、本地逐级加力、棋盘实际接触、自动推荐、小车到达、真值核验 | `GZ_V2_AUTO_001` 到达，10 次计分、12 格、80.0 分，旧时间分 64.5；该局没有无效探测 |
| S3 软件 | 三材料曲线、测量与保护边界、RViz 棋盘、看板、键盘、逐级曲线。修复重开后自动计时、故障后无法接合抬手 | S3 归档回归为 563 项 Python + 3 项 C++ 通过。计数边界 9 组使用固定轨迹。此前 25 格核对和 108 项状态边界是开发验证 |
| S3 界面和计分 | 键盘失焦清键、离合、重开、提示和终局显示；录入探索分、移动格数、复测和对照分 | 脚本按键 `GZ_V2_KBD_002` 含中止、主动重测与通信中断，72.7 分；`003` 和 `004` 各 80.0 分。真人局见第 4 节 |
| S3 辅助工具 | 游戏看板和标定页中英对照、标定窗口打开、未采样曲线空态、地图与逐格核查 | 窗口修复已验证。模拟板标定页的展示、Gazebo 游戏、实体标定需分别看证据 |

**待查异常**　曾出现力或位置反馈过期、探头横向移动时触板、控制器配置失败。近期自然运行未复现，根因待查。注入断流后的恢复记录仅覆盖该测试条件。复现时保存局号、首次异常附近的终端输出、`events.csv`、`trajectory.csv` 和同局桥接状态。

### 交接后优先检查

- 换机后先确认 Gazebo 加载的是本次构建的控制器和更新过的 UDP 启动配置。新机完成自动局后再开键盘。
- 尚未自然复现的两项异常继续追踪。故障局保留完整目录，同时报告是否脚本注入。
- 区分探索效率与手速。不要把本次键盘局当成策略对照的正式玩家样本、真实手柄验收或正式材料采集。

**版本范围**：这份交接基于 `42f9786` 加本机工作区差异。真人局记录的探索包 Python 源码指纹为 `7ae61d3622e73d25`，交接时已核对。该指纹只覆盖包内 Python 文件，C++、launch 和配置另以交接包清单核对。新版为本组工作区规则，历史方案、旧报告和旧日志保留各自的口径。

<a id="code"></a>

## 7. 功能模块与源码索引

在线数据流：**键盘目标 → 本机 UDP 桥 → Gazebo 控制器加载与卸载 → 按压判定 → 已知棋盘与候选路线 → 小车 → 核验评分**。配置与材料快照由启动文件一次生成，控制器和探索节点使用同一份参数。在线决策不得读取仿真真值。

| 你要查的现象 | 先读这些文件 |
|---|---|
| 启动参数、接合开表、倒计时、重开 | [仿真入口](../src/tactile_explorer/launch/explore_gazebo.launch.py)、[启动参数](../src/tactile_explorer/launch/common.py)、[探索节点](../src/tactile_explorer/tactile_explorer/explorer_node.py) |
| 按键、焦点、离合 | [keyboard_operator.py](../src/tactile_explorer/tactile_explorer/keyboard_operator.py)；控制端每一帧检查状态与反馈时效 |
| 一次按压为什么停、为什么复测 | [加载状态机](../src/teleop_common/include/teleop_common/press_assist.hpp)、[分级读数](../src/tactile_explorer/tactile_explorer/press.py)、[仿真配置](../src/tactile_explorer/config/explorer_gazebo.yaml) |
| 探测格更新、复测冲突、小车和结局 | [session.py](../src/tactile_explorer/tactile_explorer/session.py)、[route_planner.py](../src/tactile_explorer/tactile_explorer/route_planner.py) |
| 探索分、对局结果和独立审计 | [scoring.py](../src/tactile_explorer/tactile_explorer/scoring.py)、[recorder.py](../src/tactile_explorer/tactile_explorer/recorder.py)、[check_run.py](../src/tactile_explorer/tactile_explorer/check_run.py)、[独立脚本](../tools/analysis/independent_check_v2.py) |
| 看板、英文字段、RViz | [view.py](../src/tactile_explorer/tactile_explorer/view.py)、[dashboard.py](../src/tactile_explorer/tactile_explorer/dashboard.py)、[english.py](../src/tactile_explorer/tactile_explorer/english.py)、[rviz_board.py](../src/tactile_explorer/tactile_explorer/rviz_board.py) |
| 做策略对照或批量汇总 | [offline_sim.py](../src/tactile_explorer/tactile_explorer/offline_sim.py)、[experiment.py](../src/tactile_explorer/tactile_explorer/experiment.py)、[测试用例](../src/tactile_explorer/test/) |

### 选格顺序对照练习

用不同局号完成两局地图 2。第二局仅将首次选格改为备选，随后沿用推荐。比较探测顺序、排除路线数、计分次数、移动格数和结局，两局可能同分。评价推荐效果还需在多张匹配的陌生地图上轮换顺序，固定规则与噪声，分列手动和自动结果。

```bash
python3 -m tactile_explorer.experiment summary logs/explore
python3 -m tactile_explorer.offline_sim --seeds 0 --out logs/offline/team_baseline
```

第一条命令汇总实际对局，练习与正式首测分列。第二条输出四种策略的无噪声离线结果 `offline_runs.csv`，适用范围限于模拟条件。修改计分须同步更新独立复算与测试。修改按压状态或通信须复测保护与卸载。修改 UI 须检查启动、焦点、终局及布局保密。

**交接验收**　组员能在同一版本启动键盘局，独立对格测量，解释小车的通行、停车与计分，并提交可复算的新局记录。本期免录像，无需操作实体设备。
