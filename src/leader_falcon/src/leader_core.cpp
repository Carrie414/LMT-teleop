#include "leader_core.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>

namespace teleop {

std::string LeaderParams::validate() {
  std::ostringstream err;
  if (!(force_limit > 0)) err << "force_limit must be > 0; ";
  if (force_limit > kHardForceLimitN) force_limit = kHardForceLimitN;  // 只能调低
  if (!(scale > 0)) err << "scale must be > 0; ";
  if (kp < 0 || kd < 0 || free_damping < 0) err << "gains must be >= 0; ";
  if (!R.isOrthonormal(1e-3)) err << "axis_map is not an orthonormal matrix; ";
  if (!(watchdog_s > 0)) err << "watchdog must be > 0; ";
  if (soft_start_s < 0 || anchor_blend_s < 0) err << "durations must be >= 0; ";
  double qn = std::sqrt(fixed_quat[0] * fixed_quat[0] + fixed_quat[1] * fixed_quat[1] +
                        fixed_quat[2] * fixed_quat[2] + fixed_quat[3] * fixed_quat[3]);
  if (use_fixed_quat) {
    if (qn < 1e-6) err << "fixed_quat has zero norm; ";
    else for (double& q : fixed_quat) q /= qn;
  }
  if (mode != 0) err << "only mode 0 (P-P) is implemented in stage 1-2; ";
  return err.str();
}

Vec3 LeaderCore::saturate(const Vec3& f, double limit, bool* saturated) {
  if (saturated) *saturated = false;
  if (!f.finite()) {
    if (saturated) *saturated = true;
    return Vec3();
  }
  limit = std::min(limit, kHardForceLimitN);
  double n = f.norm();
  if (n > limit) {
    if (saturated) *saturated = true;
    return f * (limit / n);
  }
  return f;
}

Vec3 LeaderCore::anchorAt(double t) const {
  if (p_.anchor_blend_s <= 0) return anchor_to_;
  double a = std::clamp((t - anchor_t0_) / p_.anchor_blend_s, 0.0, 1.0);
  return anchor_from_ + (anchor_to_ - anchor_from_) * a;
}

void LeaderCore::engage(const LeaderInput& in) {
  x_m0_ = in.x_m;
  // 锚点：默认取上一次目标（不跳、不回退）；和实际位置差太多（多半碰到东西）就改取实际位置，平滑过渡
  anchor_from_ = last_target_;
  if (in.fs.valid && (last_target_ - in.fs.p).norm() > p_.anchor_reset_dist) {
    anchor_to_ = in.fs.p;
  } else {
    anchor_to_ = last_target_;
  }
  anchor_t0_ = in.t;
  ramp_t0_ = in.t;
  phase_ = LeaderPhase::Engaged;
}

LeaderOutput LeaderCore::step(const LeaderInput& in) {
  LeaderOutput out;

  // ---- Falcon 速度 ----
  Vec3 v_m;
  if (in.has_vel) {
    v_m = in.v_m;
  } else {
    if (have_prev_ && in.t > t_prev_) {
      double dt = in.t - t_prev_;
      Vec3 v_raw = (in.x_m - x_prev_) / dt;
      double alpha = 1.0 - std::exp(-2.0 * M_PI * p_.vel_filter_hz * dt);
      v_filt_ = v_filt_ + (v_raw - v_filt_) * alpha;
    }
    v_m = v_filt_;
    x_prev_ = in.x_m;
    t_prev_ = in.t;
    have_prev_ = true;
  }

  const bool comm_ok = in.fs.valid && in.fs_age <= p_.watchdog_s;
  if (!in.button) need_release_ = false;

  // 设备读取失败：位置不可信（调用方给的是上一帧的值），不能继续跟随。
  // 循环卡顿：卡顿期间手柄可能已经移动很远、Follower 状态也是旧的，同样不能直接接着跟随。
  // 接合中就强制松开（目标保持在上一个值），恢复后必须松开再按 B0，力从 0 重新软启动。
  const bool unsafe = !in.device_ok || in.loop_stalled;
  if (unsafe) {
    if (phase_ == LeaderPhase::Engaged) phase_ = LeaderPhase::Released;
    need_release_ = true;
  }

  // ---- 状态机 ----
  switch (phase_) {
    case LeaderPhase::WaitFirstState:
      if (in.fs.valid && comm_ok) {
        last_target_ = in.fs.p;  // 初始锚点 = Panda 当前末端位置
        if (p_.use_fixed_quat) std::copy(p_.fixed_quat, p_.fixed_quat + 4, quat_);
        else std::copy(in.fs.q, in.fs.q + 4, quat_);
        phase_ = LeaderPhase::Released;
        need_release_ = in.button;  // 启动时 B0 已按着也不自动跟随
      }
      break;
    case LeaderPhase::Released:
      if (!comm_ok) phase_ = LeaderPhase::CommLost;
      else if (in.button && !need_release_) engage(in);
      break;
    case LeaderPhase::Engaged:
      if (!comm_ok) {
        phase_ = LeaderPhase::CommLost;
        need_release_ = true;
      } else if (!in.button) {
        phase_ = LeaderPhase::Released;
      }
      break;
    case LeaderPhase::CommLost:
      if (in.button) need_release_ = true;
      if (comm_ok) phase_ = LeaderPhase::Released;  // 要重新按 B0 才会再跟随
      break;
  }
  button_prev_ = in.button;
  out.phase = phase_;

  if (phase_ == LeaderPhase::WaitFirstState) {
    out.send_command = false;
    return out;  // 力为 0
  }

  out.send_command = true;
  std::copy(quat_, quat_ + 4, out.q_target);
  const double s = p_.scale;
  const Mat3 Rt = p_.R.transpose();

  if (phase_ == LeaderPhase::Engaged) {
    const Vec3 anchor = anchorAt(in.t);
    out.clutch = 1;
    out.p_target = anchor + p_.R * (in.x_m - x_m0_) * s;
    out.v_target = p_.R * v_m * s;
    last_target_ = out.p_target;

    // P-P：把 Follower 实际位置/速度反映射回设备坐标系，再做 PD
    const Vec3 x_s_hat = x_m0_ + Rt * (in.fs.p - anchor) / s;
    const Vec3 v_s_hat = Rt * in.fs.v / s;
    out.x_s_hat = x_s_hat;
    Vec3 f = (x_s_hat - in.x_m) * p_.kp + (v_s_hat - v_m) * p_.kd;

    out.ramp = p_.soft_start_s > 0 ? std::clamp((in.t - ramp_t0_) / p_.soft_start_s, 0.0, 1.0) : 1.0;
    out.force_raw = f * out.ramp;
  } else {
    out.clutch = 0;
    out.p_target = last_target_;  // 松开 / 断联：目标保持
    out.v_target = Vec3();
    out.ramp = 0;
    if (phase_ == LeaderPhase::Released && !unsafe) out.force_raw = v_m * (-p_.free_damping);
    else out.force_raw = Vec3();  // CommLost / 设备读取失败 / 卡顿：力立刻清零
  }

  out.force = saturate(out.force_raw, p_.force_limit, &out.force_saturated);
  return out;
}

}  // namespace teleop
