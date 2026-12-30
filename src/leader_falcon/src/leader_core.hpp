// leader_core.hpp —— Leader 的控制逻辑（不含 I/O，便于单元测试）
//
// 每个 1 kHz 周期调用一次 step()：
//   输入：Falcon 位置 x_m、按键 B0、最新 Follower 状态（可能没有）、当前时刻
//   输出：命令包内容（离合、目标位姿、目标速度）+ 发给 Falcon 的力
//
// 实现方案里的：
//   * 离合状态机 + 工作空间映射  p_target = p_anchor + s·R·(x_m - x_m(t0))
//   * 锚点：默认取上一次目标；与实际位置差 > anchor_reset_dist 时改取实际位置，并在 anchor_blend_s 内平滑过渡
//   * P-P 力反馈  F = Kp(x̂_s - x_m) + Kd(v̂_s - v_m)，x̂_s = x_m(t0) + (1/s)Rᵀ(p_s - p_anchor)
//   * P-F 力反馈  F = kf·Rᵀ·f_ext(低通 + 死区) - b·v_m，f_ext = 环境作用在末端上的力（基座系）
//     力源失效（fs.f_valid = false）：力清零、强制松开，恢复后需松开再按 B0
//   * 安全：10 N 硬限力、通信看门狗（清零力 + 强制松开离合，需重新按 B0）、软启动、松开时不出力
//   * 设备读取失败（device_ok = false）或循环卡顿（loop_stalled = true）：力清零；
//     接合中则强制松开，恢复后需松开再按 B0（力重新软启动）
#pragma once

#include <cstdint>
#include <string>

#include "teleop_common/vec.hpp"

namespace teleop {

// 硬约束：任何配置都不能超过这个值（方案“安全设计”）
constexpr double kHardForceLimitN = 10.0;

struct LeaderParams {
  double scale = 2.0;               // 位置缩放 s
  Mat3 R = Mat3::identity();        // Falcon 坐标系 -> 机器人基座系
  double kp = 100.0;                // P-P 刚度 (N/m，设备空间)
  double kd = 2.0;                  // P-P 阻尼 (N·s/m)
  double free_damping = 0.0;        // 离合松开时的小阻尼 (N·s/m)，0 = 完全不出力
  double force_limit = kHardForceLimitN;  // 只能 <= 10 N
  double soft_start_s = 0.2;        // 软启动时长
  double watchdog_s = 0.05;         // 超过这么久没收到状态包 -> 力清零
  double anchor_reset_dist = 0.02;  // 上次目标与实际位置差超过它，锚点改取实际位置
  double anchor_blend_s = 0.2;      // 锚点切换的平滑过渡时长
  double vel_filter_hz = 50.0;      // Falcon 速度一阶低通截止频率（用差分估计速度时）
  bool use_fixed_quat = false;      // true：用 fixed_quat；false：用第一个状态包里的实际姿态
  double fixed_quat[4] = {1, 0, 0, 0};  // (x, y, z, w)，Franka 默认末端朝下约为 (1,0,0,0)
  uint8_t mode = 0;                 // 0 = P-P，1 = P-F
  double pf_gain = 0.3;             // P-F 力缩放 kf（Falcon 力 / 末端外力）
  double pf_damping = 2.0;          // P-F 稳定用阻尼 b (N·s/m，设备空间)
  double pf_filter_hz = 30.0;       // f_ext 一阶低通截止频率
  double pf_deadband = 1.0;         // f_ext 死区 (N，按模长、连续)，滤掉自由空间的估计残差

  bool tdpa = false;                // 时域无源控制（PO/PC，主端单端口）：有时延 / 接触振荡时开启
  double tdpa_max_damping = 20.0;   // PC 注入阻尼上限 (N·s/m)，太大时 1 kHz 采样下自身会抖

  // 校验并修正参数；返回错误信息（空串 = OK）
  std::string validate();
};

struct FollowerState {
  bool valid = false;
  Vec3 p, v, f;          // f：环境作用在末端上的力 (N，基座系)
  bool f_valid = false;  // f 新鲜可用（状态包 kStatusForceValid）
  double q[4] = {0, 0, 0, 1};
  uint32_t status = 0;
};

struct LeaderInput {
  double t = 0;           // 单调时钟 (s)
  Vec3 x_m;               // Falcon 位置 (m，设备坐标系)
  bool has_vel = false;   // 设备是否直接给速度
  Vec3 v_m;               // Falcon 速度（has_vel 时有效）
  bool button = false;    // B0
  bool device_ok = true;  // 本周期设备读取成功；false 时 x_m 是上一帧的有效值
  bool loop_stalled = false;  // 距上一周期超过 stall 阈值（程序/虚拟机卡顿）；处理同 device_ok = false
  FollowerState fs;       // 最新 Follower 状态（零阶保持）
  double fs_age = 1e9;    // 距上次收到状态包的时间 (s)
};

enum class LeaderPhase : uint8_t {
  WaitFirstState = 0,  // 还没收到 Follower 状态，不发命令
  Released = 1,        // 离合松开，目标保持
  Engaged = 2,         // 跟随中
  CommLost = 3,        // 看门狗触发：力为 0，目标保持；恢复后需松开再按 B0
};

struct LeaderOutput {
  bool send_command = false;  // WaitFirstState 时不发
  uint8_t clutch = 0;
  Vec3 p_target;
  double q_target[4] = {0, 0, 0, 1};
  Vec3 v_target;
  Vec3 force_raw;             // 限力前
  Vec3 force;                 // 最终输出到 Falcon
  bool force_saturated = false;
  double ramp = 0;            // 软启动系数 0..1
  LeaderPhase phase = LeaderPhase::WaitFirstState;
  Vec3 x_s_hat;               // Follower 位置映射回设备坐标系（调试用）
  Vec3 f_env;                 // P-F：低通 + 死区后的外力（基座系，N）
  bool force_source_lost = false;  // P-F 且力源无效
  bool fault = false;              // 因断流、力源失效、卡顿或设备故障而松开（写进命令包，从端据此区分玩家松手）
  double tdpa_energy = 0;     // 无源观测器：操作者端口累计吸收的能量 (J)，< 0 表示系统在产生能量
  double tdpa_damping = 0;    // 本周期 PC 注入的阻尼 (N·s/m)
};

class LeaderCore {
 public:
  explicit LeaderCore(const LeaderParams& p) : p_(p) {}
  LeaderOutput step(const LeaderInput& in);
  LeaderPhase phase() const { return phase_; }
  const LeaderParams& params() const { return p_; }

  // 连续死区：模长 <= db 时为 0，否则模长减去 db、方向不变
  static Vec3 deadband(const Vec3& f, double db);
  // 限力：模长超过 limit 时等比缩小，方向不变；NaN/Inf -> 0
  static Vec3 saturate(const Vec3& f, double limit, bool* saturated = nullptr);

 private:
  void engage(const LeaderInput& in);
  Vec3 anchorAt(double t) const;

  LeaderParams p_;
  LeaderPhase phase_ = LeaderPhase::WaitFirstState;
  bool button_prev_ = false;
  bool need_release_ = false;  // CommLost 后必须先松开 B0

  Vec3 x_m0_;                 // 接合时 Falcon 起点
  Vec3 anchor_from_, anchor_to_;
  double anchor_t0_ = 0;      // 锚点平滑过渡起点
  Vec3 last_target_;
  double quat_[4] = {0, 0, 0, 1};
  double ramp_t0_ = 0;

  // TDPA
  Vec3 applyTdpa(const Vec3& f, const Vec3& v, double t, LeaderOutput& out);
  double energy_ = 0, t_e_ = 0;
  Vec3 f_prev_;

  // P-F 外力滤波
  bool have_f_ = false;
  Vec3 f_filt_;
  double t_f_ = 0;

  // 速度估计
  bool have_prev_ = false;
  Vec3 x_prev_, v_filt_;
  double t_prev_ = 0;
};

}  // namespace teleop
