# LMT 数字孪生遥操作项目：最终方案

Nov 24, 2026 · @JR

## 方案总览

**一句话目标**：操作者用 Falcon 触觉设备远程操纵 Franka 机械臂，并把力反馈到手上。前期 Follower 是 Gazebo 里的 fr3 模型，后期换成实验室的真 Panda，并逐步加入时延分析、接触任务、TDPA 和数字孪生环境更新。

**设计主线**：先在仿真里搭一个"以后只换部件、不重写"的平台。每一层都为后续阶段预留接口：

- Leader 程序不依赖 ROS，以后可以直接搬到树莓派上。
- 主从之间始终走 UDP，即使在同一台机器上也一样；以后换网络只改 IP。
- Follower 侧用一个桥接节点隔离 ROS 2；以后换成真 Panda，只替换 Follower 程序，协议不变。
- 数据包从一开始就携带序号、时间戳、完整位姿和力字段，为时延测量、P-F、TDPA 和姿态控制预留。

**关键决策一览**

| 层面 | 最终选择 | 为什么 |
|----|----|----|
| Leader 设备 | Novint Falcon + Force Dimension DHD SDK | 讲义指定；可直接发笛卡尔位置和力指令 |
| Follower | 阶段 1–4：Gazebo 里的 fr3 模型；阶段 5：真 Panda | 先安全调试；fer 模型不再维护且有惯性参数问题 |
| PC 环境 | Ubuntu 24.04 + ROS 2 Jazzy + franka_ros2（源码） | franka_ros2 和 Gazebo 仿真的对应版本 |
| 主从通信 | Boost.Asio 同步 UDP，1 kHz | 低时延、波动小；TCP 重传会破坏闭环稳定性 |
| 机器人内部通信 | ROS 2 topic + ros2_control | Franka / Gazebo 生态的标准接口 |
| 网络 | 阶段 1–3 有线 LAN，阶段 4 起 WLAN | 先在稳定网络里跑通 |
| 双边架构 | 阶段 1–2 P-P；阶段 3 起加 P-F 对比 | 仿真接触力有噪声，位置信号始终干净 |
| Follower 控制 | 笛卡尔阻抗控制（本身即任务空间 PD） | 柔顺、接触安全；不再叠加 PD |
| 工作空间映射 | 缩放 + 离合（按住 B0 跟随）；姿态固定 | Falcon 工作空间约 10 cm，靠离合扩大可操作范围 |
| 仿真 / 渲染 | Gazebo；CHAI3D 作为后期可选 | 前期不引入第二套引擎 |
| 时延稳定性 | TDPA，阶段 4 加入 | 前期先把平台做稳 |
| 安全硬约束 | Falcon 输出力 ≤ 10 N | 防止损坏设备 |

**当前阶段（阶段 1）的验收目标**：Falcon 能顺滑地操纵 Gazebo 里的 fr3，主从之间 1 kHz 稳定通信，P-P 力反馈工作正常，力始终不超过 10 N。

## 系统总体架构

阶段 1 的所有程序都在 PC A 上运行，但结构上已经分成 Leader 和 Follower 两端，两端之间只有 UDP 协议。

![阶段 1 系统架构 · 4 个模块，2 条 1 kHz 数据流](media/image1.png)

*阶段 1 系统架构 · 4 个模块，2 条 1 kHz 数据流*

左侧不依赖 ROS，以后可以搬到另一台机器或树莓派上；右侧在阶段 5 整体换成真机程序。两条数据流各 1 kHz：命令包走"Falcon → Leader → 桥接 → 控制器 → Gazebo"，状态包沿反方向回到 Leader，由 Leader 算力输出到 Falcon。

## 硬件与软件环境

阶段 1 只需要一台 Ubuntu 24.04 PC 和一台 Falcon；其余硬件按阶段加入。

| 设备 | 用途 | 系统 / 软件 | 加入阶段 |
|----|----|----|----|
| PC A（主开发机） | Gazebo 仿真、ROS 2、桥接节点；阶段 1 同时跑 Leader 程序 | Ubuntu 24.04、ROS 2 Jazzy、franka_ros2（源码构建）、Gazebo、Boost | 1 |
| Novint Falcon | Leader 触觉设备 | Force Dimension DHD SDK（CHAI3D 自带版本） | 1 |
| PC B 或树莓派 | 跑 Leader 程序，和 PC A 之间做真实网络通信 | PC B：Ubuntu；树莓派：Raspberry Pi OS 或 Ubuntu for Pi + armv7l 版 DHD SDK | 2（PC B）/ 5（树莓派） |
| 交换机 + 网线 | 有线 LAN | — | 2 |
| WLAN 路由器 | WLAN 实验（建议个人热点，不用 Eduroam） | — | 4 |
| 真 Panda（FER） | 真机 Follower | Franka 控制柜 + FCI | 5 |
| PC C（真机控制机） | 跑 libfranka Follower 程序 | Ubuntu 20.04 + 实时内核 + libfranka 0.9.x | 5 |

**软件依赖**

- **C++ 工具链**：g++、CMake、Git（讲义 2-3）。
- **Leader 侧**：Boost（Asio）、DHD SDK。不依赖 ROS。
- **Follower 侧（仿真）**：ROS 2 Jazzy、ros2_control、gz_ros2_control、franka_ros2（含 franka_gazebo_bringup、franka_example_controllers）。要用支持"Gazebo 插件提供机器人模型和外力估计"的较新源码版本。
- **分析工具**：Python（numpy、pandas、matplotlib）处理日志；tc netem 做延迟注入。

**Falcon 驱动安装与排错**

1.  下载 LKN 云盘里的驱动包和 CHAI3D，按 README 配置。
2.  用 CMake 编译 CHAI3D，运行 bin/lin-x86_64（或类似名字）文件夹里的 demo。
3.  如果设备不动：到 dhd 文件夹里找 README 指定的文件，复制到系统对应位置，然后重新插拔或重启设备。
4.  写任何发力的程序之前，先确认 10 N 限力代码已经生效（见"安全设计"）。

## 模块设计

系统分成四个模块：Leader 程序、通信协议、桥接节点、Follower 控制器。**工作空间映射和离合都放在 Leader 端**：这样 Follower 无论是 Gazebo 还是真 Panda，都只需要"接收末端目标位姿、回传实际状态"。而且离合需要的"上一次目标位置"正好就在 Leader 本地。

### 模块 1：Leader 程序（Falcon 端）

**职责**：读 Falcon 位置和按键 → 离合与工作空间映射 → 发出 Panda 目标位姿 → 接收 Follower 状态 → 计算力 → 安全处理 → 输出到 Falcon。

**线程划分**

| 线程 | 频率 | 工作内容 |
|----|----|----|
| 触觉循环 | 1 kHz | dhdGetPosition、dhdGetButton(0) → 离合状态机 → 映射 → 算力 → 限力 → dhdSetForce；把命令包交给发送端 |
| UDP 发送 | 1 kHz | 发送命令包（可以直接在触觉循环里发） |
| UDP 接收 | 事件驱动 | 阻塞接收状态包；按序号丢弃过时包；更新"最新 Follower 状态" |
| 日志 | 异步 | 从无锁队列取数据写 CSV，不阻塞 1 kHz 循环 |

- 线程之间共享的"最新 Follower 状态"用 std::mutex + std::lock_guard 保护（讲义 2-3）。
- 所有参数（IP、端口、缩放比例、Kp、Kd、模式、力上限、看门狗超时）从配置文件读入。力上限只能调低，不能高于代码里写死的 10 N。
- 启动流程：初始化 Falcon → 等待第一个 Follower 状态包 → 用 Panda 当前末端位置作为初始锚点 → 离合处于松开状态 → 等操作者按下 B0 才开始跟随。

### 模块 2：通信协议（UDP）

**基本约定**

- 两个方向各一个端口（例如 Leader→Follower 50001、Follower→Leader 50002，可配置），每个方向 1 kHz。
- 包是固定长度的二进制结构体，小端字节序（x86 和树莓派的 ARM 都是小端），用 static_assert 检查大小。
- 结构体定义放在公共头文件里，Leader、桥接节点、将来的真机 Follower 共用同一份。
- 阶段 1 发到 127.0.0.1，阶段 2 起发到另一台机器的 IP。

**命令包（Leader → Follower）**

| 字段 | 类型 | 说明 |
|----|----|----|
| magic / version | uint32 | 协议标识和版本，防止收到无关包 |
| seq | uint32 | 序号，每包加 1；用于丢包率和乱序统计 |
| t_send | uint64（ns） | 发送时间戳 |
| echo_seq / echo_t | uint32 / uint64 | 回显最近收到的对端序号和时间戳，用于算往返时延 |
| mode | uint8 | 0 = P-P，1 = P-F |
| clutch | uint8 | 1 = 离合接合（跟随），0 = 松开 |
| p_target | double\[3\]（m） | 机器人基座坐标系下的末端目标位置 |
| q_target | double\[4\] | 末端目标姿态（四元数）；现在填固定值 |
| v_target | double\[3\]（m/s） | 目标速度；为阻尼和 TDPA 预留 |

**状态包（Follower → Leader）**

| 字段 | 类型 | 说明 |
|----|----|----|
| magic / version、seq、t_send、echo_seq / echo_t | 同上 | 同上 |
| p_actual | double\[3\]（m） | 末端实际位置 |
| q_actual | double\[4\] | 末端实际姿态 |
| v_actual | double\[3\]（m/s） | 末端实际速度 |
| f_ext | double\[3\]（N） | 末端外力估计；阶段 1–2 预留，阶段 3 用于 P-F |
| status | uint32 | 控制器状态、是否触发限位、看门狗等标志位 |

每个包约 100–130 字节，1 kHz 下每个方向约 1 Mbit/s，对有线 LAN 和 WLAN 都很轻。

**接收规则**：只保留序号比当前最新的更大的包，过时和重复的包丢弃并计数；没有新包的周期继续使用上一个值（零阶保持）。

### 模块 3：桥接节点（ROS 2）

**职责**：在 UDP 和 ROS 2 之间做翻译，不做控制计算。

- **UDP → ROS 2**：接收命令包，发布 /teleop/target_pose（geometry_msgs/PoseStamped），供 Follower 控制器订阅。
- **ROS 2 → UDP**：订阅机器人状态（末端位姿、速度、外力估计，来自控制器发布的状态 topic 或 franka_robot_state_broadcaster），用 1 kHz 定时器打包发回 Leader。
- **看门狗**：超过设定时间收不到命令包，就不再更新目标，Panda 保持在最后一个目标位置。
- **进阶方案**：ROS 2 的 topic 调度会引入额外时延。如果实测太大，可以把 UDP 接收直接写进控制器插件，用 realtime buffer 传给控制循环。

### 模块 4：Follower 控制器（Gazebo 里的 fr3）

- **控制器**：笛卡尔阻抗控制器，运行在 ros2_control 里（1 kHz），通过 gz_ros2_control 给 Gazebo 中的关节发力矩。
- **做法**：以 franka_example_controllers 里的笛卡尔阻抗示例为基础，改成一个自己的控制器包：增加 /teleop/target_pose 订阅（经 realtime buffer 传入控制循环）、目标限幅、状态发布。
- **目标处理**：目标位置限制在工作空间盒内（取 FR3 和 Panda 的共同范围）；目标每个周期的变化量有上限（限速），防止跳变；姿态目标取固定值。
- **参数**：平移刚度 K、旋转刚度、阻尼 D（初始取临界阻尼 D = 2√K）、零空间刚度（保持肘部姿态）。初始值参考官方示例，再按跟踪表现调。
- **前提和备选**：需要 Gazebo 插件提供机器人模型接口。如果跑不起来，备选 ① 用 KDL 或 Pinocchio 从 URDF 算雅可比和动力学，自己实现阻抗控制；② 逆运动学 + 官方关节阻抗控制器。

### 代码工程结构（规划）

```text
teleop_ws/
├── src/
│ ├── teleop_common/ # 纯 C++：协议结构体、UDP 封装、时间工具（不依赖 ROS）
│ ├── leader_falcon/ # 纯 C++ + CMake：Leader 程序（DHD + Boost.Asio）
│ ├── teleop_bridge/ # ROS 2：UDP ↔ topic 桥接节点
│ ├── teleop_controllers/ # ROS 2：笛卡尔阻抗控制器插件
│ └── teleop_bringup/ # ROS 2：launch、Gazebo world、参数文件
└── tools/
├── netem/ # 延迟注入脚本
└── analysis/ # 日志分析与作图（Python）
```

teleop_common 和 leader_falcon 可以脱离 ROS 单独用 CMake 编译，将来直接拷到树莓派上编译；阶段 5 的真机 Follower（libfranka）也复用 teleop_common。

## 控制原理

本节给出各控制环节的公式和它们之间的关系，可直接用于汇报。符号：x_m 为 Falcon 位置（设备坐标系），p 为机器人末端位置（基座坐标系），下标 m 为 Leader，s 为 Follower。

### 1. 工作空间映射与离合

按下 B0 的时刻记为 t₀，记录 Falcon 起点 x_m(t₀) 和 Panda 锚点 p_anchor；之后的目标位置为：

$$
p_{target}(t) = p_{anchor} + s \cdot R \cdot \big( x_m(t) - x_m(t_0) \big)
$$

- s：位置缩放比例（从 2 左右开始调）。太大会放大手抖，太小则需要频繁离合。
- R：Falcon 坐标系到机器人基座坐标系的旋转（通常是坐标轴的重新排列）。要实测确认 Falcon 各轴方向，保证"手向右、机械臂也向右"。
- **p_anchor 的取法**：默认取**上一次的目标位置**，不跳动也不回退；如果它和 Panda 实际位置差超过 2 cm（通常是碰到了东西），改取实际位置，并在约 200 ms 内平滑过渡。
- **松开 B0 期间**：目标保持不动；发给 Falcon 的力为 0（最多留一点阻尼），操作者可以把手柄移回中间。
- **再次按下**：力从 0 开始，在约 200 ms 内线性恢复。
- **姿态**：q_target 取固定值（例如末端竖直向下）。后期扩展：用按钮切换到姿态控制模式、在预设姿态间切换，或接入其他姿态输入设备。协议已传完整位姿，扩展时不用改协议。

### 2. P-P 力反馈（阶段 1–2）

Leader 先把 Follower 的实际位置反映射回设备坐标系，再用 PD 算力：

$$
\hat{x}_s = x_m(t_0) + \frac{1}{s} R^{\top} \big( p_s - p_{anchor} \big), \qquad F_m = K_p (\hat{x}_s - x_m) + K_d (\hat{v}_s - v_m)
$$

- 含义：Follower 跟不上（被挡住或动态滞后）时，位置差变大，操作者就感到一股把手拉向 Follower 的力。接触物体时，这就是"摸到东西"的感觉。
- Kp、Kd 从小值开始调；Kp 太大会让自由空间里的"拖拽感"变重，有时延时还会发抖。
- F_m 最后必须经过 10 N 限力（见"安全设计"）。

### 3. Follower 笛卡尔阻抗控制

$$
\tau = J^{\top}(q) \Big( K \big( p_{target} - p \big) - D \, \dot{p} \Big) + \tau_{null} + C(q,\dot{q})\dot{q}
$$

- 这就是任务空间里的 PD：K 是 P，D 是 D（姿态部分同理）。重力由 Franka 控制器（仿真里由插件）补偿，τ_null 负责零空间姿态。
- **为什么不再叠加 PD**：阻抗控制已经是 PD，再套一层会变成串级控制，参数互相耦合。调 PD 就是调 K 和 D。
- **为什么用 PD 不用 PID**：积分项在接触时会不断累积误差，把力越压越大，不安全。
- **阻抗的物理意义**：末端像被一根虚拟弹簧拉向目标。碰到东西时弹簧只会压缩，接触力约为 K·(p_target − p)，不会硬撞。

### 4. 一个控制周期里发生什么

1.  Leader 读 Falcon 位置 x_m 和 B0 状态。
2.  离合状态机更新；接合时按公式算 p_target，发出命令包。
3.  桥接节点收到命令包，发布 /teleop/target_pose。
4.  阻抗控制器在下一个 1 ms 周期读到新目标，算关节力矩，Gazebo 推进一步物理仿真。
5.  桥接节点把末端实际状态打成状态包发回。
6.  Leader 收到后算 F_m，经限力、软启动后输出到 Falcon。

### 5. 后期的接入点

- **P-F（阶段 3）**：Follower 在 f_ext 字段里回传外力估计（Gazebo 插件提供），Leader 按 F_m = k_f · Rᵀ · f_ext − b · v_m 渲染（k_f 为力缩放，b 为稳定用的小阻尼），外力要先低通滤波。用 mode 字段在 P-P 和 P-F 之间切换。
- **TDPA（阶段 4）**：在两端"算力 / 发目标"的位置插入能量观测器（PO）和无源控制器（PC）。PO 用包里的速度和力计算流入、流出的能量，发现系统产生多余能量时，PC 就把它耗散掉。作用在位置通道上会引起位置漂移，需要配合漂移补偿。

## 安全设计

安全措施分布在 Leader 和 Follower 两端，任何一端失效时另一端仍然安全。

| 位置 | 措施 | 具体做法 |
|----|----|----|
| Leader | **力饱和（硬约束）** | dhdSetForce 之前把力向量模长限制在 10 N 以内，方向不变、等比缩小；上限写死在代码里，配置只能调低 |
| Leader | 通信看门狗 | 超过设定时间收不到状态包，力立刻清零 |
| Leader | 力的软启动 | 程序启动和每次离合接合时，力系数从 0 线性升到 1 |
| Leader | 离合松开时不出力 | 松开 B0 期间力为 0（或只留小阻尼） |
| Leader | 启动时不自动跟随 | 程序启动后处于松开状态，必须按 B0 才开始控制 |
| Follower | 工作空间限制 | 目标位置裁剪到工作空间盒内（FR3 和 Panda 的共同范围） |
| Follower | 目标限速 | 目标每个周期的变化量有上限，防止目标跳变引起猛冲 |
| Follower | 力矩变化率限制 | 和官方示例一样，限制每个周期关节力矩的变化量 |
| Follower | 通信看门狗 | 收不到命令包时保持最后一个目标，机械臂停在原地 |
| 真机（阶段 5） | 操作规范 | 清空工作空间、急停在手边、先低速测试；仿真参数先降低再上真机，按 Franka 产品手册操作 |

**时延引起的风险**：讲义 8 指出，超过 100 ms 的时延会让系统不稳定：手柄发抖、碰到硬物体时弹跳，甚至发散。在 TDPA 加入之前，大延迟实验只在仿真里做，并先调低 Kp 和力上限。

## 分阶段路线图与验收标准

项目分五个阶段，每个阶段只替换或增加一类部件，通过验收再进入下一阶段。

![分阶段路线图 · 5 个阶段，每个阶段一个验收关口](media/image2.png)

*分阶段路线图 · 5 个阶段，每个阶段一个验收关口*

每个阶段只改一个变量：阶段 2 只改网络，阶段 3 只改力反馈方式，阶段 4 只加稳定性控制，阶段 5 只换 Follower。所以每一步的效果都能和上一步的结果对比。

**阶段 1 子任务清单**

- [ ] 1.1 装好 Ubuntu 24.04、ROS 2 Jazzy，源码构建 franka_ros2，在 Gazebo 里启动 fr3 并跑通官方关节阻抗示例。
- [ ] 1.2 编译 CHAI3D / DHD，跑通 Falcon demo；写最小测试程序验证 10 N 限力。
- [ ] 1.3 实现 teleop_common（协议 + UDP），完成讲义 5 的 1 kHz 双向通信任务，统计平均时延和吞吐量。
- [ ] 1.4 验证笛卡尔阻抗控制器能在 Gazebo 里激活，并能接收目标位姿 topic。
- [ ] 1.5 实现桥接节点，先用一个模拟 Leader（发正弦目标）测试 Follower 链路。
- [ ] 1.6 实现 Leader 程序：映射 + 离合，先不出力。
- [ ] 1.7 加入 P-P 力反馈，从小 Kp 开始调，达到阶段 1 验收标准。

## 评测与时延实验方案

时延实验在阶段 2 进行：Leader 放在另一台机器上，经有线 LAN 连接，用 tc netem 人为加延迟，对比不同延迟下的通信和控制表现。

### 评测指标

| 指标 | 测量方法 | 报告形式 |
|----|----|----|
| 时延 | 包里的发送时间戳 + 回显时间戳，直接得到往返时延 RTT；单向时延取 RTT/2 | 平均值、标准差（抖动）、最大值 |
| 吞吐量 | 每秒实际收到的包数和字节数 | 和目标 1 kHz 对比 |
| 丢包率 | 按序号统计缺失的包，另计乱序和重复 | 百分比 |
| 位置跟踪误差 | 目标位置 p_target 和末端实际位置 p_s 之差（按时间对齐） | RMS、最大值 |
| 力误差（阶段 3 起） | Leader 渲染的力和 Follower 侧力之差 | RMS、最大值 |

### 实验设计

1.  **先做通信基线**（对应讲义 5 的任务）：只跑 UDP 双向通信，不接机器人，测 1 kHz 下的平均时延和吞吐量。分别在 localhost 和有线 LAN 上测。
2.  **延迟档位**：单向人为延迟 0、5、10、25、50、100、150、200 ms。覆盖讲义 8 的三个区间：\< 10 ms 基本无影响，10–100 ms 体验变差，\> 100 ms 不稳定。
3.  **netem 的加法**：netem 只延迟出口流量，所以两台机器的出口都要加，形成对称的双向延迟；不要在 lo 网卡上加，否则会影响本机的 ROS 2 通信。
4.  **标准动作**：每个档位按同一动作操作（例如沿一个轴来回移动、振幅固定），每次约 60 s，重复 3 次。
5.  **记录**：主从两端都写 CSV 日志（时间戳、序号、位置、力、离合状态），实验后用 Python 对齐、计算、作图。
6.  **主观记录**：每个档位记下操作者感受（拖拽感、是否发抖），对应讲义 8 的"体验变差"。
7.  **参数研究**（讲义 8 任务 2）：在固定延迟下，对比不同 Kp、Kd、阻抗 K/D 和 UDP 发送周期的影响。

**预期产出**：时延–跟踪误差曲线、时延–主观体验表，以及系统开始不稳定的延迟档位。这个档位就是阶段 4 TDPA 的对照基线。

**进阶**：加入延迟抖动和丢包率（netem 的 jitter / loss）；用 chrony 或 PTP 同步时钟，测准单向时延。

## 风险与备选方案

| 风险 | 影响 | 应对与备选 |
|----|----|----|
| 真 Panda 不支持 franka_ros2 | Panda 只对应 libfranka 0.9.x + franka_ros + Ubuntu 20.04；当前 franka_ros2 要求 libfranka ≥ 0.20.4 | 真机 Follower 写成纯 libfranka 0.9.x 的 C++ 程序，跑在实时内核的 Ubuntu 20.04 上，复用 teleop_common 协议；Leader 和协议不变 |
| Gazebo 里笛卡尔阻抗控制器跑不起来 | 阻塞阶段 1 | 用较新的 franka_ros2 源码并先验证；备选 KDL / Pinocchio 自写阻抗控制，或 IK + 关节阻抗 |
| FR3 和 Panda 的差异 | 仿真结果不能直接搬到真机 | 关节限位和工作空间取两者的共同范围；真机阶段重新调阻抗参数 |
| Gazebo 实时因子 \< 1 | 仿真变慢，引入额外"时延"，误导时延实验 | 监控并记录实时因子；简化 world 和碰撞模型；关闭不必要的插件 |
| ROS 2 topic 调度时延 | 增加主从间的时延 | 单独测量桥接节点时延；必要时把 UDP 接收写进控制器插件 |
| DHD SDK / CHAI3D 在 Ubuntu 24.04 上的编译问题 | 阻塞 Leader 开发 | 按报错补库或改 CMake 路径；实在不行，Leader 程序放到另一台旧版 Ubuntu 电脑上（反正走 UDP） |
| Falcon 驱动不动 | 无法使用设备 | 按 dhd 文件夹 README 复制文件并重启设备 |
| Gazebo 接触力噪声大 | P-F 效果差 | 低通滤波；调接触参数；保留 P-P 作为对照 |
| TDPA 位置漂移 | 主从位置慢慢对不上 | 加位置漂移补偿；离合本身也能重置偏差 |
| 参考资料缺失 | P-P 参考代码、TDPA 代码、讲义 6 骨架不在 Project 里 | 向导师申请；没有就按本方案从零写 |

**参考链接**：[franka_ros2 仓库](https://github.com/frankarobotics/franka_ros2) · [franka_ros2 更新日志](https://index.ros.org/p/franka_ros2/) · [franka_gazebo_bringup 文档](https://frankarobotics.github.io/docs/franka_ros2/franka_gazebo_bringup/doc/index.html) · [franka_description 说明](https://index.ros.org/p/franka_description) · [Franka 兼容性矩阵](https://franka.de/FR3-compatibility-matrix)

## 中期汇报讲解主线

建议按"为什么 → 是什么 → 怎么做 → 做到哪 → 下一步"的顺序讲。每部分对应本文档的章节：

1.  **背景与动机**：人在回路触觉遥操作的应用（远程手术、深海、救援等，见 Kickoff）；网络进入控制环后的三个核心问题：时延、控制频率无法保证、丢包与乱序（讲义 8）。
2.  **系统架构**（用架构图）：四个模块和两条数据流。重点讲清楚为什么"映射放在 Leader、桥接节点只做翻译"：Follower 可以从 Gazebo 换成真机，其余部分不动。
3.  **关键设计决策**（每条一句话说理由）：
    - 为什么先用 Gazebo：安全、可重复；为什么用 fr3 模型：fer 不再维护，且有惯性参数问题。
    - 为什么 UDP + ROS 2：主从间要低时延，机器人侧要标准接口。
    - 为什么先用 P-P：位置信号干净，仿真接触力有噪声；P-F 留到接触任务阶段做对比。
    - 为什么阻抗控制不再加 PD：阻抗就是任务空间 PD；为什么不用 PID：积分饱和不安全。
    - 为什么要离合：Falcon 工作空间只有约 10 cm；重新接合时取上一次目标位置作锚点，避免跳动。
4.  **控制原理**（用三个公式）：映射公式、P-P 力公式、阻抗控制公式，再配"一个控制周期里发生什么"的 6 步。
5.  **安全设计**：10 N 限力、双端看门狗、软启动、工作空间限制。
6.  **当前进展**：按阶段 1 的子任务清单展示完成情况；如果已有 UDP 基线数据，展示 1 kHz 下的时延和吞吐量；最好放一段 Falcon 操纵 Gazebo 机械臂的视频。
7.  **时延实验设计**：延迟档位、指标、标准动作、预期产出。
8.  **风险**：重点讲真 Panda 软件兼容性和对应方案，说明协议分层设计已经为此做了准备。
9.  **后续计划**（用路线图）：阶段 2–5。强调长期目标是用 Follower 的力更新虚拟环境（数字孪生），对应 Kickoff 的"环境模型重建与更新"。

**可能被问到的问题**

- 为什么不直接用两台 Falcon（Kickoff 原方案）？→ 讲义 9 引入了 Panda；机械臂更接近真实遥操作场景；先用 Gazebo 仿真保证安全。
- 桥接节点会不会增加时延？→ 会，所以单独测量；太大就把 UDP 接收写进控制器插件。
- P-P 自由空间的拖拽感怎么办？→ 调 Kp 和力缩放；阶段 3 的 P-F 就是为了解决这个问题，会做对比实验。
- 仿真和真机不一致怎么办？→ 工作空间取共同范围；真机阶段重新调参；协议和 Leader 不变。

## 待确认事项

- [ ] 实验室 Panda 的系统版本（System Image），用来确定真机阶段的 libfranka 版本。
- [ ] Falcon 驱动排错时要复制的文件名和目标路径。
- [ ] 向导师索取：P-P 控制架构参考代码、TDPA 代码；从 LKN 云盘下载讲义 6 Task 1–3 骨架和驱动包。
- [ ] 验证当前 franka_ros2 源码版本里，笛卡尔阻抗控制器能在 Gazebo 里激活。
- [ ] 实测 Falcon 坐标轴方向，确定映射旋转 R。
- [ ] 中期汇报的日期，用来倒推阶段 1 的进度。
- [ ] Q9 触觉路线（CHAI3D 算力还是全部在 Gazebo），以及 Q10–Q12，在阶段 3 开始前定下。
