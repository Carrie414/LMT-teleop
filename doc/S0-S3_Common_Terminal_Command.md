# LMT S0–S3 仿真命令与验收步骤

[先看组员交接首页](S3_HANDOVER.md) · 真人键盘参考局 `HUMAN_KBD_001_20270102_125844` 已通过核验，探索分 80.0。本期免录像。


本机 ROS 2 Jazzy · Gazebo · 5×5 三材料板 · 评分 `exploration_v2`

已构建环境依次执行[终端准备](#setup)、[真人键盘局](#human)、[日志核验](#audit)。首次配置或代码变更后按 S0 → S1 → S2 → S3 验证。

本指南适用于键盘控制虚拟探头，无需实体手柄、树莓派或机械臂。每次仅运行一局，保留一个命令源。模拟板、Gazebo 自动局、脚本按键局和真人键盘局分列。

| 阶段 | 运行内容 | 完成标志 |
|---|---|---|
| S0 | 环境和构建 | 找到本工作区的包、可执行程序与启动参数 |
| S1 | 模拟板回归 | 成功局能复算，保护停止局无分且能追到原因 |
| S2 | Gazebo 自动局 | 控制器激活，小车到终点，两套核验一致 |
| S3 | 图形、接触、真人键盘 | 完成整局，核对按压、到达、真实通行性与探索分 |

---

<a id="setup"></a>

**快速跳转**　[S0 构建](#s0) · [S1 模拟板](#s1) · [S2 自动局](#s2) · [S3 键盘局](#human) · [复算](#audit) · [排错](#faq) · [交接](#evidence)

## Setup · 终端环境

### 0. 进入仓库，加载环境

在 Ubuntu 图形桌面打开 Bash，按本机路径修改首行。若提示 `(base)`，重复执行 `conda deactivate` 直至退出 Conda。

```bash
cd ~/LMT-teleop_ws/LMT-teleop    # 换机：改成解压后含 src 的项目目录
source install/setup.bash
export ROS_DOMAIN_ID=74
export GZ_PARTITION="lmt_s3_${USER}_74" GZ_IP=127.0.0.1
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
unset ROS_LOCALHOST_ONLY
command -v python3
ros2 pkg prefix tactile_explorer
```

- 预期 Python 为 `/usr/bin/python3`，包路径指向当前仓库的 `install/tactile_explorer`。首次构建没有 `install/setup.bash` 时，先做第 1 步。
- 终端 A 启动，终端 B 观察与复算。两端均执行上述命令，保留 `DISPLAY` 和 `XAUTHORITY`。多人共机时选择空闲的 ROS 域和 Gazebo 分区，两端一致。共享网络下核对实验域内仅有本组节点。
- Gazebo 启动前核对本机 UDP 端口归属。退出本人上局进程并等待端口释放。切换 ROS 域无法解除 UDP 占用。

```bash
ss -lunp | grep -E ':(50001|50002|50003)\b'
```

---

<a id="s0"></a>

## S0 · 构建和检查

### 1. 首次构建与启动文件、入口或 C++ 变更后的重建

在**新的 Bash 终端**执行，以下依赖路径适用于本机已有的 Jazzy 和仿真覆盖层。本期只构建仿真所需包，无需手柄 SDK。

```bash
cd ~/LMT-teleop_ws/LMT-teleop    # 换机：改成解压后含 src 的项目目录
if [[ -d .git ]]; then git status -sb; git branch -vv; git log -1 --oneline; fi
source /opt/ros/jazzy/setup.bash
source ~/franka_ros2_ws/install/setup.bash
if [[ -f ../franka_overlay/install/local_setup.bash ]]; then
  source ../franka_overlay/install/local_setup.bash
fi
ros2 pkg prefix franka_robot_state_broadcaster
colcon list
colcon build --symlink-install --packages-up-to \
  tactile_explorer teleop_bringup teleop_controllers \
  --parallel-workers 4 --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
```

构建成功后执行第 0 步。核对入口：

```bash
command -v mock_follower
ros2 pkg prefix teleop_controllers
ros2 pkg executables tactile_explorer | grep -E 'explorer|keyboard_operator|rviz_board|check_run'
ros2 launch tactile_explorer explore_gazebo.launch.py --show-args
```

找不到 `franka_robot_state_broadcaster` 时先核对覆盖层与系统依赖。用 `--symlink-install` 构建后，改已有 Python 文件通常只需重启节点。新增入口、改安装规则或控制器后重新构建。

### 2. 常用文件

| 文件 | 用途 |
|---|---|
| [探索启动参数](../src/tactile_explorer/launch/common.py) | 地图、时间上限、输出目录、窗口 |
| [Gazebo 启动文件](../src/tactile_explorer/launch/explore_gazebo.launch.py) | 自动局、键盘局、仿真场景 |
| [Gazebo 参数](../src/tactile_explorer/config/explorer_gazebo.yaml) | 格距、探头长度、加载与材料判定 |
| [键盘控制](../src/tactile_explorer/tactile_explorer/keyboard_operator.py) | 接合、平移、下压、抬起 |
| [对局规则](../src/tactile_explorer/tactile_explorer/session.py) · [评分](../src/tactile_explorer/tactile_explorer/scoring.py) | 探测合并、小车、终局和分数 |
| [日志核验](../src/tactile_explorer/tactile_explorer/check_run.py) | 从原始记录复算 |

---

<a id="s1"></a>

## S1 · 模拟板，无需 Gazebo

### 3. 自动局和保护停止局

**终端 A** 依次运行以下命令，每局退出后再启动下一局。保留 `--auto`。

```bash
python3 -m tactile_explorer.mock_game play --auto --map 2 --name S1_MAP2
```

```bash
python3 -m tactile_explorer.mock_game play --auto --realistic \
  --map random --seed 7 --n_blocked 8 --name S1_RANDOM7
```

```bash
python3 -m tactile_explorer.mock_game play --auto --map 2 --name S1_STOP -- --sim_fault=robot_stop
```

- 地图 2 参考结果：`done`、10 次计分探测、12 格移动、80.0 分。随机图以该局真值和日志为准。
- 末条命令仅向模拟板注入保护停止，预期结局为 `fault`，分数为空。进程退出码仅反映程序执行状态，局结果按[第 9 步](#audit)核对。
- 每局结束会打印记录目录。退出码和对局结局分别记录。

### 4. 修改软件后的回归（可选）

关闭已有仿真。以下回归包含本机 UDP 回环，完整运行可能需要十几分钟。

```bash
colcon test --packages-select teleop_common tactile_explorer
colcon test-result --verbose
```

只检查键盘、计时及日志复算：

```bash
python3 -m pytest -q src/tactile_explorer/test/test_keyboard_operator.py \
  src/tactile_explorer/test/test_explorer_node.py \
  src/tactile_explorer/test/test_runs.py
```

记录本次通过、失败和跳过数量。遇到 `PermissionError` 时查看是否在创建本机 UDP 套接字时受限，受阻用例单列。

---

<a id="s2"></a>

## S2 · Gazebo 自动整局

### 5. 无窗口自动操作

**终端 A**，先执行第 0 步：

```bash
ros2 launch tactile_explorer explore_gazebo.launch.py \
  map:=2 auto:=true headless:=true rviz:=false dashboard:=false \
  trial_name:=S2_AUTO
```

保留终端，等待控制器切换、材料板生成及自动主端接合。终局保存后若 launch 仍在运行，按 `Ctrl+C` 退出。

**终端 B**，同样执行第 0 步，趁对局运行时检查：

```bash
ros2 control list_controllers
ros2 topic info /teleop/target_pose
ros2 topic info /teleop/operator
ros2 topic info /teleop/ee_pose
ros2 topic info /teleop/press
ros2 topic echo /explore/advice --once
```

- 阻抗控制器、关节状态广播器和机械臂状态广播器应为 `active`。切换完成后重力补偿示例控制器应为 `inactive`。
- 目标位姿和离合话题应各有一个发布者。出现多个发布者时先找出多开的主端。
- 地图 2 参考局：最短 8 步、10 次计分探测、移动 12 格、80.0 分。首条路线连通后继续等小车到达。自动局结束后做第 9 步。

### 6. 自动局带画面（可选）

退出第 5 步的仿真后再启动，观察接触、加载与卸载过程。

```bash
ros2 launch tactile_explorer explore_gazebo.launch.py \
  map:=2 auto:=true headless:=true rviz:=true dashboard:=true \
  trial_name:=S2_VIEW
```

`headless:=true` 只关闭 Gazebo 自带的三维窗口，仍可显示 RViz 和游戏看板。需要看 Gazebo 原生画面时，把上面一行改成 `headless:=false rviz:=false dashboard:=true`。

---

<a id="human"></a>

## S3 · 真人键盘局

### 7. 启动真人键盘仿真

**终端 A** 完成第 0 步，关闭其他对局。首局已归档，将 `HUMAN_KBD_TEAM` 替换为个人局名，如 `HUMAN_KBD_P02`。练习局单列为 `KBD_PRACTICE`。

```bash
ros2 launch tactile_explorer explore_gazebo.launch.py \
  keyboard:=true map:=2 headless:=true rviz:=true dashboard:=true \
  time_limit:=0.0 trial_name:=HUMAN_KBD_TEAM
```

RViz 显示探头和小车，看板显示推荐、力和计时。将键盘窗口置于棋盘外并保持焦点。

1. 核对键盘窗口、看板与 RViz 均可见且显示同一地图。
2. 窗口显示就绪及接合提示后，等待 **10 秒**。确认计时保持 `0.0`，点击键盘窗口并按 `Enter`。
3. 若初始位置在板外，按底部箭头移入。对准推荐格中心，依次完成下压、测量与抬起，再换格。
4. 中途按空格松开离合，按 `Enter` 重新接合。切至看板后返回，再按 `Enter`。确认计时连续累计。
5. 硬格连通后等待小车到达，核对终局布局及评分。日志保存后按 `Esc`。待启动进程退出后核验。

### 8. 探头按键速查

| 按键 | 什么时候用 | 完成提示 |
|---|---|---|
| `Enter` | 首次接合、松开离合后恢复、重新开局后接合 | 首次接合后开始计时，重新接合不清零 |
| `W A S D` / 方向键 | 平移到选定的格子 | 圆点表示探头实际位置 |
| `Shift` + 方向键 | 慢速对准格心 | 先对准，再下压 |
| `E` | 按住下压，出现稳定接触或逐级加载时松开 | 保持位置，让控制器完成测量 |
| `Q` | 等到「请抬起」后按住 | 直到恢复自由移动，再横移 |
| 空格 / 切窗 | 松开离合 | 返回键盘窗口后重新按 `Enter` |
| `Esc` | 退出当前局 | 到达前退出会记为中断，无分 |

**测量顺序**　按 E 至接触，松开并等待抬起提示，再按 Q 至自由移动。提前抬起会中止测量。离板至少 8 mm 后再横移。按提示在原格复测。

默认整局不限时。若场地实验明确规定 300 秒上限，单独开局，把 `time_limit:=0.0` 换为 `time_limit:=300.0`，使用新局名。按压、卸载、通信保护仍各自生效。

#### 练习局的中断与重置

仅在 `KBD_PRACTICE` 练习局测试。按住 `E` 接触后提前按 `Q`，核对按压表保留记录且计分次数不变。抬起后再测。

重置会终止当前练习局并新建目录。核对局名后在**终端 B** 执行。返回键盘窗口，确认计时为 0 后按 `Enter`。

```bash
ros2 service call /explore/reset std_srvs/srv/Trigger '{}'
```

正式局保留每次尝试。提前退出须保存原局，重试另设局名，禁止重开替换成绩。

---

<a id="audit"></a>

## Check · 对局核验与复算

### 9. 定位对局目录

**样例核验（可选）**　在项目根目录执行。首条命令依赖构建环境，第二条仅依赖 Python。

```bash
python3 -m tactile_explorer.check_run examples/HUMAN_KBD_001_20270102_125844 --trace
python3 -I tools/analysis/independent_check_v2.py examples/HUMAN_KBD_001_20270102_125844
```

两套结果应一致，探索分 80.0，计分探测 10 次，移动 12 格。核验新局时按下文切换目录。

**终端 B**，完成第 0 步。只改第一行局名前缀，例如 `S1_MAP2`、`S1_STOP`、`S2_AUTO` 或 `HUMAN_KBD_TEAM`。

```bash
PREFIX=HUMAN_KBD_TEAM    # 使用你启动时设置的局名
ls -dt logs/explore/"${PREFIX}"_*/
```

以下命令按前缀选取最新目录。对照终端 A 的完整局号，多局时按时间戳指定 `RUN`。缺失结果时检查启动终端和保存错误。

```bash
RUN=$(ls -dt logs/explore/"${PREFIX}"_*/ | head -n 1)
printf '本次核验目录：%s\n' "$RUN"
if [[ -n "$RUN" && -f "$RUN/result.json" ]]; then ls -lh "$RUN"; else echo "对局未保存，请核对局名和目录"; fi
```

**确认目录正确且有 `result.json` 后**，在同一个终端逐条执行。找不到目录时不要继续。

```bash
python3 -m tactile_explorer.check_run "$RUN" --trace
echo "核验退出码：$?"
```

```bash
python3 - "$RUN" <<'PY'
import json, sys
from pathlib import Path
r = json.loads((Path(sys.argv[1]) / "result.json").read_text())
for key in ("run_id", "outcome", "correct", "scoring_version", "optimal_presses",
            "actual_presses", "effective_probes", "system_retests", "probe_moves",
            "invalid_presses", "faults", "actual_time", "time_limit", "score", "legacy_time_score"):
    print(f"{key:22} {r.get(key, '缺字段')}")
PY
```

`check_run` 返回 0 表示日志一致。成功须同时满足 `outcome=done`、`correct=true` 且分数有效。`fault`、`aborted`、`timeout` 均可通过一致性检查，但无成绩。

### 10. 独立复算（验收必做）

在仓库根目录运行随源码提供的复算脚本，仅依赖 Python 标准库。

```bash
VERIFY=tools/analysis/independent_check_v2.py
if [[ -f "$VERIFY" ]]; then
  python3 -I "$VERIFY" "$RUN"
else
  echo '缺少本机独立脚本，第二套复算待补'
fi
```

新电脑可先运行 `python3 -I tools/analysis/independent_check_v2.py examples/HUMAN_KBD_001_20270102_125844`，预期 80.0 分。

### 11. 探索分与排名

**探索分 = 100 × min(1, 真值最短可通行步数 ÷ 计分探测次数)**，保留一位小数。起点已知、终点需要测。终局前不能打开真值文件。

| 地图 2 最短 8 步 | 计分探测 | 格间移动 | 探索分 |
|---|---:|---:|---:|
| 最短路线一次探通 | 8 | 8 | 100.0 |
| 基准选格顺序 | 10 | 12 | 80.0 |
| 同样次数，跨棋盘选格 | 10 | 42 | 80.0 |
| 比基准多一次主动重测 | 11 | 视格子而定 | 72.7 |

同布局、同起终点且同分时，从起点按计分探测顺序累计行差和列差的绝对值，总和较小者优先。主动重测计一次，系统要求的同格复测合并计分。无效、故障和漏记单列。实耗时间、加载时长和抖动均不计分。4 秒仅供路线估时。旧版时间分 `legacy_time_score` 仅作历史对照。

正式汇总前按名单核对局号，区分练习、旧版和中断记录。

```bash
python3 -m tactile_explorer.experiment summary logs/explore
```

---

<a id="faq"></a>

## Troubleshooting · 仿真故障排查

### 12. 常用检查

| 现象 | 先做什么 |
|---|---|
| `Package 'tactile_explorer' not found` | 回仓库根目录执行第 0 步。若只能找到 `/opt/ros/jazzy`，检查 `install/setup.bash` 和构建摘要。 |
| 提示 `50002` 被占用 | 检查自有自动局、键盘局和 UDP 监视器。端口释放后再开。模拟板还会使用 50003。 |
| 终端有命令频率，但探头不动 | 看是否显示「已松开」。点击控制小窗再按 Enter，确认变为跟随。键盘命令与状态回传分别计频，不能用两者的频率差推断丢包。 |
| 通信暂停、力或位置失效 | 松开操作，记录首次错误和时刻，检查位姿、接触力及按压状态。只有反馈恢复且界面允许后才按 Enter、Q 抬起。持续暂停则结束本局，保留日志。 |
| 控制器配置失败 | 保存最早的配置错误与前后日志，检查第 5 步的控制器状态、依赖来源及是否有残留进程。 |
| 无窗口或白屏 | 在本地图形桌面检查 `echo "$DISPLAY"`。先用 `headless:=true rviz:=true dashboard:=true`，关闭其他自有仿真。 |
| `score` 为空 | 先核对结局和真值。查看 `events.csv` 的最后一行，再看 `result.json` 中的核验原因。 |
| 两种分数差很多 | 核对 `scoring_version`、`effective_probes`、`system_retests` 和 `probe_moves`。分别记录探索分与旧版对照分。 |

**终端 B**，仿真运行期间查看一次反馈，观察频率时按 `Ctrl+C` 退出观察：

```bash
ros2 topic echo /teleop/press --once
ros2 topic hz /teleop/ee_pose
```

**终端 A**，键盘模式按 `Esc`，自动模式保存后按 `Ctrl+C`。等本次 launch 退出。只检查自己启动的进程，避免误关其他人的仿真：

```bash
ss -lunp | grep -E ':(50001|50002|50003)\b'
pgrep -afu "$USER" 'gz sim|explore_gazebo|keyboard_operator|auto_operator|mock_follower'
```

---

<a id="evidence"></a>

## Submission · S3 收尾

### 13. 保存一局的证据

| 保存项 | 核对内容 |
|---|---|
| 整个 `logs/explore/HUMAN_KBD_TEAM_时间戳/` | 保留 `run.json`、`presses.csv`、`levels.csv`、`trajectory.csv`、`events.csv`、`result.json`，以及该局的 `truth.json`、`scene.json` |
| 手动操作说明 | 开始计时、首格、离合、切窗恢复、连通、小车到达和终局；只记录自己实际检查过的项目 |
| 复算 | 两个核验程序的输出、退出码、局名、探索分、移动格数、旧版对照分 |
| 现场说明 | 操作人、日期、地图、代码版本、工作区修改、启动命令及异常 |

真人局交接记录格式如下。

```text
局名：HUMAN_KBD_TEAM_实际时间戳
日志目录：
输入方式：真人键盘 / 脚本按键 / 自动操作者（三选一）
操作人及日期：
首次接合前 10 秒用时是否保持 0.0：
松离合、切窗、重新接合后计时是否连续：
首格 / 连通 / 到达 / 结局：
探测次数 / 系统复测 / 移动格数 / 探索分：
核验结果与异常：
```

若本机保留历史验收目录，可只读查阅三类材料曲线和新版边界测试。历史记录与本次结果分开存放。

```bash
ls logs/stages/S3/S3_*/curves/curves_hard_medium_soft.png
head -n 12 logs/stages/S3/S3_v2_*/boundary/counting.log
```

本指南截至 S3。真人键盘记录归入手动仿真，实体手柄另行验收。
