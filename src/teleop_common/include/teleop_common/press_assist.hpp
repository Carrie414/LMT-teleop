// teleop_common/press_assist.hpp —— 从端“逐级加力”模块（mock_follower、桥接节点、follower_panda 共用）
//
// 玩家只负责选格、接触和抬起；接触之后的加力、停止和卸载全部在这里、在从端控制循环内完成。
// 用法：每个控制周期调用一次 update()，把返回值当作阻抗控制器的末端目标。
//
//   Free ──接近板面──> Approach ──力 ≥ 1 N──> Settle ──连续稳定 0.15 s──> Load ──任一停止条件──> Unload ──> WaitHand ──> Free
//                                               │ 1.5 s 稳不住：抬起 5 mm，放慢重试一次
//
// 要点：
//   * 接触后手柄继续往下推不会增加压力；手柄上移超过阈值、松开离合、断流或力源失效都会立即转入卸载
//   * 力短暂低于 release_force 是弹跳，不算抬起；持续 lost_s 才算离开
//   * 加载、卸载期间水平位置冻结，不会被手带着横向滑
//   * 抬起后停在 lift 高度，等手柄也抬到这个高度才恢复跟随，避免跳动
//   * 板面近似水平：按压方向固定为基座 -z，环境对末端的力向上为正（与 Franka 的约定一致）
//   * 不分配内存，不加锁，可以放在实时回调里
//
// 单位：对外接口用 m、N、s；参数按方案用 mm、N、N/mm、s。
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>

#include "teleop_common/config.hpp"
#include "teleop_common/protocol.hpp"
#include "teleop_common/vec.hpp"

namespace teleop {

enum class PressState : uint8_t { Free = 0, Approach = 1, Settle = 2, Load = 3, Unload = 4, WaitHand = 5 };

// 停止原因。数值写进监视包，与 tactile_explorer/press.py 的 Stop 一致，改动时两边一起改
enum class PressStop : uint8_t {
  None = 0,
  Hard = 1,          // 连续两级刚度 ≥ k_hard
  Depth = 2,         // 压入到 max_depth
  MaxForce = 3,      // 最后一级测完
  Timeout = 4,       // 加载超时
  Unsettled = 5,     // 重试后仍一直弹跳
  OperatorLift = 6,  // 玩家抬手或松开离合
  LostContact = 7,   // 加载中离开板面
  ForceAbort = 8,    // 力超过保护值
  ForceInvalid = 9,  // 力源失效
  CommLost = 10,     // 主端断流
};

constexpr int kPressLevels = 5;  // 1 N 零点 + 2、3、4、5 N

struct PressAssistParams {
  bool enabled = false;
  double surface_z = 0.0;        // 板面高度，基座系 (m)
  double contact_force = 1.0;    // 判定接触，也是零点那一级的力 (N)
  double release_force = 0.5;    // 低于它为离开或弹跳 (N)
  double force_step = 1.0;       // 每级增加的力 (N)
  double force_tol = 0.2;        // 到位误差 (N)
  double hold_s = 0.15;          // 每级保持时间
  double average_s = 0.10;       // 取保持段最后这么长做平均
  double max_depth = 8.0;        // 从零点起的最大压入 (mm)
  double load_timeout_s = 6.0;
  double abort_force = 8.0;      // 保护中止 (N)
  double k_hard = 3.0;           // 硬下限 (N/mm)，与探索程序的 k_hard_min 保持一致
  double c0 = 0.0;               // 系统自身柔度 (mm/N)，厚钢块标定得到
  double near_mm = 4.0;          // 离板面多近开始慢速
  double near_speed = 5.0;       // 慢速下压 (mm/s)
  double retry_speed = 2.5;      // 重试时的下压速度 (mm/s)
  double load_speed = 30.0;      // 加载时目标移动的速度上限 (mm/s)
  double load_gain = 40.0;       // 力误差 -> 目标速度 (mm/s/N)
  double settle_s = 0.15;        // 连续稳定多久算接触稳定
  double settle_timeout_s = 1.5;
  double lost_s = 0.25;          // 持续低于 release_force 多久算离开
  double unload_s = 0.3;
  double lift_mm = 10.0;         // 测完自动抬起的高度
  double lift_speed = 50.0;      // (mm/s)
  double abort_lift_mm = 10.0;   // 末端目标上移多少算“抬手”；= 手柄 5 mm × scale 2
  double search_mm = 20.0;       // 目标最多低于板面多少；没有板时不会一直往下
  double max_lead_mm = 60.0;     // 目标最多领先实际位置多少
  double max_speed = 0.5;        // 自由移动时的目标限速 (m/s)

  static PressAssistParams fromConfig(const Config& c, double surface_z, bool enabled, double max_speed) {
    PressAssistParams p;
    p.enabled = c.getBool("assist", enabled);
    p.surface_z = c.getDouble("assist_surface_z", surface_z);
    p.max_speed = max_speed;
    auto rd = [&](const char* k, double& v) { v = c.getDouble(std::string("assist_") + k, v); };
    rd("contact_force", p.contact_force);
    rd("release_force", p.release_force);
    rd("force_step", p.force_step);
    rd("force_tol", p.force_tol);
    rd("hold_s", p.hold_s);
    rd("average_s", p.average_s);
    rd("max_depth", p.max_depth);
    rd("load_timeout_s", p.load_timeout_s);
    rd("abort_force", p.abort_force);
    rd("k_hard", p.k_hard);
    rd("c0", p.c0);
    rd("near_mm", p.near_mm);
    rd("near_speed", p.near_speed);
    rd("retry_speed", p.retry_speed);
    rd("load_speed", p.load_speed);
    rd("load_gain", p.load_gain);
    rd("settle_s", p.settle_s);
    rd("settle_timeout_s", p.settle_timeout_s);
    rd("lost_s", p.lost_s);
    rd("unload_s", p.unload_s);
    rd("lift_mm", p.lift_mm);
    rd("lift_speed", p.lift_speed);
    rd("abort_lift_mm", p.abort_lift_mm);
    rd("search_mm", p.search_mm);
    rd("max_lead_mm", p.max_lead_mm);
    p.validate();
    return p;
  }

  void validate() const {
    auto need = [](bool ok, const char* msg) {
      if (!ok) throw std::runtime_error(std::string("逐级加力参数错误：") + msg);
    };
    need(release_force > 0 && release_force < contact_force, "需要 0 < release_force < contact_force");
    need(force_step > 0 && force_tol > 0 && force_tol < force_step / 2, "需要 0 < force_tol < force_step/2");
    need(abort_force > contact_force + force_step * (kPressLevels - 1) + force_tol, "abort_force 必须高于最后一级");
    need(average_s > 0 && average_s <= hold_s, "需要 0 < average_s <= hold_s");
    need(max_depth > 0 && k_hard > 0 && c0 >= 0, "max_depth、k_hard 必须 > 0，c0 不能为负");
    need(near_mm >= 0 && near_speed > 0 && retry_speed > 0 && load_speed > 0 && load_gain > 0, "速度和增益必须 > 0");
    need(settle_s > 0 && settle_timeout_s > settle_s && lost_s > 0 && load_timeout_s > 0, "时间参数无效");
    need(unload_s > 0 && lift_mm > 0 && lift_speed > 0 && abort_lift_mm > 0, "卸载参数必须 > 0");
    need(search_mm > 0 && max_lead_mm > 0 && max_speed > 0, "限幅参数必须 > 0");
  }
};

struct PressLevel {
  double force = 0;  // N
  double depth = 0;  // mm，相对零点；含系统自身变形
};

// 一次按压的过程和结果；press_id 在接触时 +1，done_id == press_id 表示这次按压已结束并抬起
struct PressReport {
  PressState state = PressState::Free;
  PressStop stop = PressStop::None;
  uint32_t press_id = 0;
  uint32_t done_id = 0;
  int n_levels = 0;
  int bounces = 0;
  bool retried = false;
  double target_force = 0;  // 当前这一级的目标力
  double force = 0;         // 滤波并扣除零点后的法向力 (N)
  double depth = 0;         // mm
  double peak_force = 0;
  double end_force = 0;     // 停止时的力和深度
  double end_depth = 0;
  PressLevel levels[kPressLevels];
};

class PressAssist {
 public:
  PressAssist(const PressAssistParams& p, const Vec3& start) : p_(p), out_(start) {
    if (p_.enabled) p_.validate();
  }

  bool enabled() const { return p_.enabled; }
  const PressReport& report() const { return r_; }
  bool pressing() const { return r_.state == PressState::Settle || r_.state == PressState::Load; }

  // cmd：主端目标；engaged：离合接合；fresh：命令没有过期；p：末端实际位置；fz：环境对末端的竖直力
  Vec3 update(double dt, const Vec3& cmd, bool engaged, bool fresh, bool force_valid, const Vec3& p, double fz) {
    if (!p_.enabled) return cmd;
    force_valid = force_valid && std::isfinite(fz);
    const double height = (p.z - p_.surface_z) * 1e3;
    if (force_valid) filterForce(dt, fz, height);
    switch (r_.state) {
      case PressState::Free:
      case PressState::Approach: follow(dt, cmd, engaged && fresh, force_valid, p, height); break;
      case PressState::Settle:
      case PressState::Load: press(dt, cmd, engaged, fresh, force_valid, p); break;
      case PressState::Unload: unload(dt, p); break;
      case PressState::WaitHand: waitHand(dt, cmd, engaged && fresh); break;
    }
    return out_;
  }

 private:
  static double clamp(double v, double lo, double hi) { return v < lo ? lo : (v > hi ? hi : v); }

  void filterForce(double dt, double fz, double height) {
    // 悬空时跟踪零点；读数过大说明碰到了东西，不能当零点
    const bool air = (r_.state == PressState::Free || r_.state == PressState::WaitHand) && height > kTareHeight;
    if (air && std::fabs(fz) < kMaxBias) bias_ += (fz - bias_) * std::min(1.0, dt / kTareTau);
    r_.force += (fz - bias_ - r_.force) * std::min(1.0, dt / kForceTau);
  }

  void moveXY(double dt, const Vec3& cmd) {
    const double dx = cmd.x - out_.x, dy = cmd.y - out_.y, d = std::hypot(dx, dy);
    const double s = d > p_.max_speed * dt ? p_.max_speed * dt / d : 1.0;
    out_.x += dx * s;
    out_.y += dy * s;
  }

  void follow(double dt, const Vec3& cmd, bool active, bool force_valid, const Vec3& p, double height) {
    moveXY(dt, cmd);
    const double above = (out_.z - p_.surface_z) * 1e3;
    // 越接近板面越慢，near_mm 以内固定为 near_speed
    const double down = std::min(p_.max_speed, (p_.near_speed + std::max(0.0, above - p_.near_mm) / kSlowTau) * 1e-3);
    double z = out_.z + clamp(cmd.z - out_.z, -down * dt, p_.max_speed * dt);
    double floor = p_.surface_z - p_.search_mm * 1e-3;
    if (!force_valid || !active) floor = p_.surface_z + p_.near_mm * 1e-3;  // 没有力或离合松开时不接触
    if (z < floor) z = std::max(z, std::min(out_.z, floor));
    out_.z = z;
    r_.state = above <= p_.near_mm + 0.5 && cmd.z < out_.z ? PressState::Approach : PressState::Free;
    if (active && force_valid && r_.force >= p_.contact_force && height < kContactWindow) beginPress(cmd, p);
  }

  void beginPress(const Vec3& cmd, const Vec3& p) {
    const uint32_t id = r_.press_id + 1, done = r_.done_id;
    const double f = r_.force;
    r_ = PressReport();
    r_.press_id = id;
    r_.done_id = done;
    r_.force = r_.peak_force = f;
    r_.target_force = p_.contact_force;
    r_.state = PressState::Settle;
    cmd_low_ = cmd.z;
    contact_z_ = p.z;
    startSettle(p_.near_speed * 0.5, true);
  }

  void startSettle(double speed, bool touched) {
    search_speed_ = speed;
    touched_ = touched;
    retract_ = false;
    settle_t_ = stable_t_ = lost_t_ = 0;
  }

  void press(double dt, const Vec3& cmd, bool engaged, bool fresh, bool force_valid, const Vec3& p) {
    r_.peak_force = std::max(r_.peak_force, r_.force);
    cmd_low_ = std::min(cmd_low_, cmd.z);
    if (!force_valid) return stop(PressStop::ForceInvalid, p);
    if (!fresh) return stop(PressStop::CommLost, p);
    if (r_.force >= p_.abort_force) return stop(PressStop::ForceAbort, p);
    if (!engaged || (cmd.z - cmd_low_) * 1e3 > p_.abort_lift_mm) return stop(PressStop::OperatorLift, p);
    if (r_.state == PressState::Settle) settle(dt, p);
    else load(dt, p);
  }

  void servo(double dt, double goal, const Vec3& p) {
    const double v = clamp(p_.load_gain * (goal - r_.force), -p_.load_speed, p_.load_speed);
    out_.z = std::max(out_.z - v * 1e-3 * dt, p.z - p_.max_lead_mm * 1e-3);
  }

  void settle(double dt, const Vec3& p) {
    if (retract_) {  // 稳不住：先退开 5 mm，再慢速重来
      out_.z += p_.lift_speed * 1e-3 * dt;
      if (p.z >= contact_z_ + kRetryLift) startSettle(p_.retry_speed, false);
      return;
    }
    if (r_.force < p_.release_force) {
      if (touched_ && lost_t_ == 0) ++r_.bounces;
      stable_t_ = 0;
      lost_t_ += dt;
      out_.z = std::max(out_.z - search_speed_ * 1e-3 * dt, p_.surface_z - p_.search_mm * 1e-3);
    } else {
      touched_ = true;
      lost_t_ = 0;
      stable_t_ += dt;
      servo(dt, p_.contact_force, p);
      if (stable_t_ >= p_.settle_s) {
        r_.state = PressState::Load;
        base_z_ = p.z;
        load_t_ = 0;
        startLevel();
        return;
      }
    }
    settle_t_ += dt;
    // 重试时要先走完 5 mm 才会再次接触，接触之前用更宽的时限
    if (settle_t_ < (touched_ ? p_.settle_timeout_s : kRetrySearch)) return;
    if (r_.retried) return stop(PressStop::Unsettled, p);
    r_.retried = true;
    retract_ = true;
  }

  void startLevel() {
    r_.target_force = p_.contact_force + p_.force_step * r_.n_levels;
    hold_t_ = sum_f_ = sum_z_ = lost_t_ = 0;
    count_ = 0;
  }

  void load(double dt, const Vec3& p) {
    load_t_ += dt;
    r_.depth = (base_z_ - p.z) * 1e3;
    if (r_.force < p_.release_force) {  // 加载中弹跳：本级重测，期间不移动目标
      if (lost_t_ == 0) ++r_.bounces;
      const double lost = lost_t_ + dt;
      startLevel();
      lost_t_ = lost;
      if (lost_t_ >= p_.lost_s) stop(PressStop::LostContact, p);
      return;
    }
    lost_t_ = 0;
    servo(dt, r_.target_force, p);
    if (std::fabs(r_.force - r_.target_force) <= p_.force_tol) {
      hold_t_ += dt;
      if (hold_t_ >= p_.hold_s - p_.average_s) {
        sum_f_ += r_.force;
        sum_z_ += p.z;
        ++count_;
      }
    } else {
      hold_t_ = sum_f_ = sum_z_ = 0;
      count_ = 0;
    }
    if (hold_t_ >= p_.hold_s && count_ > 0) {
      const double z = sum_z_ / count_;
      if (r_.n_levels == 0) base_z_ = z;  // 零点 = 1 N 那一级的平均高度
      r_.levels[r_.n_levels++] = {sum_f_ / count_, (base_z_ - z) * 1e3};
      if (hardEnough()) return stop(PressStop::Hard, p);
      if (r_.n_levels == kPressLevels) return stop(PressStop::MaxForce, p);
      startLevel();
    }
    if (r_.n_levels > 0 && r_.depth >= p_.max_depth) return stop(PressStop::Depth, p);
    if (load_t_ >= p_.load_timeout_s) stop(PressStop::Timeout, p);
  }

  // 最近两级都 ≥ k_hard。写成乘法，深度几乎不变（甚至略负）时也成立
  bool hardEnough() const {
    if (r_.n_levels < 3) return false;
    for (int i = r_.n_levels - 2; i < r_.n_levels; ++i) {
      const double df = r_.levels[i].force - r_.levels[i - 1].force;
      const double dx = r_.levels[i].depth - r_.levels[i - 1].depth - p_.c0 * df;
      if (df <= 0 || dx * p_.k_hard > df) return false;
    }
    return true;
  }

  void stop(PressStop why, const Vec3& p) {
    r_.stop = why;
    r_.end_force = r_.force;
    r_.end_depth = r_.state == PressState::Load ? (base_z_ - p.z) * 1e3 : 0.0;
    r_.target_force = 0;
    r_.state = PressState::Unload;
    unload_t_ = 0;
    unload_from_ = out_.z;
    unload_to_ = std::max(p.z, out_.z);
    lift_z_ = std::max(contact_z_, p_.surface_z) + p_.lift_mm * 1e-3;
  }

  void unload(double dt, const Vec3& p) {
    unload_t_ += dt;
    if (unload_t_ < p_.unload_s) {  // 目标平滑收回到实际位置，力随之降到 0，不瞬间撤力
      out_.z = unload_from_ + (unload_to_ - unload_from_) * (unload_t_ / p_.unload_s);
      return;
    }
    out_.z = std::min(lift_z_, out_.z + p_.lift_speed * 1e-3 * dt);
    if (out_.z >= lift_z_ && p.z >= lift_z_ - 0.4 * p_.lift_mm * 1e-3) {
      r_.state = PressState::WaitHand;
      r_.done_id = r_.press_id;
    }
  }

  void waitHand(double dt, const Vec3& cmd, bool active) {
    if (!active) return;
    moveXY(dt, cmd);
    if (cmd.z >= lift_z_ - 1e-3) r_.state = PressState::Free;
  }

  static constexpr double kForceTau = 0.01;       // 力低通 (s)
  static constexpr double kTareTau = 0.3;         // 零点跟踪 (s)
  static constexpr double kTareHeight = 3.0;      // 高于板面多少才更新零点 (mm)
  static constexpr double kMaxBias = 2.0;         // N
  static constexpr double kContactWindow = 10.0;  // 实际高度低于它才认作碰到板 (mm)
  static constexpr double kSlowTau = 0.2;         // 接近时的减速时间常数 (s)
  static constexpr double kRetryLift = 0.005;     // m
  static constexpr double kRetrySearch = 6.0;     // s

  PressAssistParams p_;
  PressReport r_;
  Vec3 out_;
  double bias_ = 0;
  double cmd_low_ = 0, contact_z_ = 0, base_z_ = 0, lift_z_ = 0;
  double search_speed_ = 0, settle_t_ = 0, stable_t_ = 0, lost_t_ = 0;
  bool touched_ = false, retract_ = false;
  double load_t_ = 0, hold_t_ = 0, sum_f_ = 0, sum_z_ = 0;
  int count_ = 0;
  double unload_t_ = 0, unload_from_ = 0, unload_to_ = 0;
};

inline void fillPress(MonitorPacket& m, const PressReport& r) {
  static_assert(sizeof(m.press_level_force) / sizeof(float) == kPressLevels, "监视包的级数与 kPressLevels 不一致");
  m.press_id = r.press_id;
  m.press_done_id = r.done_id;
  m.press_state = static_cast<uint8_t>(r.state);
  m.press_stop = static_cast<uint8_t>(r.stop);
  m.press_levels = static_cast<uint8_t>(r.n_levels);
  m.press_bounces = static_cast<uint8_t>(std::min(r.bounces, 255));
  m.press_target = static_cast<float>(r.target_force);
  m.press_force = static_cast<float>(r.force);
  m.press_depth = static_cast<float>(r.depth);
  m.press_peak = static_cast<float>(r.peak_force);
  m.press_end_force = static_cast<float>(r.end_force);
  m.press_end_depth = static_cast<float>(r.end_depth);
  for (int i = 0; i < kPressLevels; ++i) {
    m.press_level_force[i] = static_cast<float>(r.levels[i].force);
    m.press_level_depth[i] = static_cast<float>(r.levels[i].depth);
  }
}

}  // namespace teleop
