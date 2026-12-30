#include "leader_core.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>

namespace teleop {

std::string LeaderParams::validate() {
  std::ostringstream err;
  if (!(force_limit > 0)) err << "force_limit 必须 > 0；";
  if (force_limit > kHardForceLimitN) force_limit = kHardForceLimitN;  // 只能调低
  if (!(scale > 0)) err << "scale 必须 > 0；";
  if (kp < 0 || kd < 0 || free_damping < 0) err << "kp / kd / free_damping 必须 >= 0；";
  if (!R.isOrthonormal(1e-3)) err << "axis_map 不是正交矩阵；";
  if (!(watchdog_s > 0)) err << "watchdog_ms 必须 > 0；";
  if (soft_start_s < 0 || anchor_blend_s < 0) err << "时长参数必须 >= 0；";
  double qn = std::sqrt(fixed_quat[0] * fixed_quat[0] + fixed_quat[1] * fixed_quat[1] +
                        fixed_quat[2] * fixed_quat[2] + fixed_quat[3] * fixed_quat[3]);
  if (use_fixed_quat) {
    if (qn < 1e-6) err << "fixed_quat 不能全为 0；";
    else for (double& q : fixed_quat) q /= qn;
  }
  if (mode > 1) err << "mode 只能是 0（P-P）或 1（P-F）；";
  if (!(pf_gain >= 0) || !(pf_damping >= 0) || !(pf_deadband >= 0)) err << "pf_gain / pf_damping / pf_deadband 必须 >= 0；";
  if (!(tdpa_max_damping >= 0)) err << "tdpa_max_damping 必须 >= 0；";
  if (!(pf_filter_hz > 0)) err << "pf_filter_hz 必须 > 0；";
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

Vec3 LeaderCore::deadband(const Vec3& f, double db) {
  const double n = f.norm();
  if (!(n > db)) return Vec3();
  return f * ((n - db) / n);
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
  energy_ = 0;  // 每次接合重新开始累计
  f_prev_ = Vec3();
  t_e_ = in.t;
  phase_ = LeaderPhase::Engaged;
}

// 主端单端口 TDPA。
//   PO：E += -F_prev·v·dt，F_prev 是上一周期真正输出给手的力，v 是手柄速度。
//       手克服阻力做功时 E 增加；设备反过来推手时 E 减少。
//   PC：E < 0 说明闭环（时延、采样）在凭空产生能量，本周期注入阻尼 α = -E / (|v|²·dt) 把它耗散掉，
//       α 有上限，没耗散完的部分留到后面的周期。
Vec3 LeaderCore::applyTdpa(const Vec3& f, const Vec3& v, double t, LeaderOutput& out) {
  const double dt = t - t_e_;
  t_e_ = t;
  Vec3 f_out = f;
  if (dt > 0) {
    energy_ -= f_prev_.dot(v) * dt;
    const double v2 = v.dot(v);
    if (energy_ < 0 && v2 > 1e-8) {
      out.tdpa_damping = std::min(-energy_ / (v2 * dt), p_.tdpa_max_damping);
      f_out = f - v * out.tdpa_damping;
    }
  }
  out.tdpa_energy = energy_;
  return f_out;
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

  // ---- P-F 外力：低通 ----
  const bool pf = p_.mode == 1;
  const bool force_ok = in.fs.valid && in.fs.f_valid && in.fs.f.finite();
  if (pf && force_ok) {
    if (have_f_ && in.t > t_f_) {
      const double a = 1.0 - std::exp(-2.0 * M_PI * p_.pf_filter_hz * (in.t - t_f_));
      f_filt_ = f_filt_ + (in.fs.f - f_filt_) * a;
    } else if (!have_f_) {
      f_filt_ = in.fs.f;
    }
    have_f_ = true;
    t_f_ = in.t;
    out.f_env = deadband(f_filt_, p_.pf_deadband);
  } else {
    have_f_ = false;  // 力源恢复后重新开始滤波，不混入旧值
    f_filt_ = Vec3();
  }
  out.force_source_lost = pf && in.fs.valid && !force_ok;

  const bool comm_ok = in.fs.valid && in.fs_age <= p_.watchdog_s;
  if (!in.button) need_release_ = false;

  // 设备读取失败：位置不可信（调用方给的是上一帧的值），不能继续跟随。
  // 循环卡顿：卡顿期间手柄可能已经移动很远、Follower 状态也是旧的，同样不能直接接着跟随。
  // 接合中就强制松开（目标保持在上一个值），恢复后必须松开再按 B0，力从 0 重新软启动。
  // P-F 力源失效：操作者会在没有接触反馈的情况下继续压，同样强制松开（P-P 不依赖 f_ext，不受影响）。
  const bool unsafe = !in.device_ok || in.loop_stalled || out.force_source_lost;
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
  out.fault = unsafe || phase_ == LeaderPhase::CommLost || need_release_;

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

    // Follower 实际位置/速度反映射回设备坐标系
    const Vec3 x_s_hat = x_m0_ + Rt * (in.fs.p - anchor) / s;
    const Vec3 v_s_hat = Rt * in.fs.v / s;
    out.x_s_hat = x_s_hat;
    // P-P：PD；P-F：直接渲染外力，加小阻尼。不叠加 P-P 弹簧，自由空间没有拖拽感
    Vec3 f = pf ? Rt * out.f_env * p_.pf_gain - v_m * p_.pf_damping
                : (x_s_hat - in.x_m) * p_.kp + (v_s_hat - v_m) * p_.kd;

    out.ramp = p_.soft_start_s > 0 ? std::clamp((in.t - ramp_t0_) / p_.soft_start_s, 0.0, 1.0) : 1.0;
    out.force_raw = f * out.ramp;
    if (p_.tdpa) out.force_raw = applyTdpa(out.force_raw, v_m, in.t, out);
  } else {
    out.clutch = 0;
    out.p_target = last_target_;  // 松开 / 断联：目标保持
    out.v_target = Vec3();
    out.ramp = 0;
    if (phase_ == LeaderPhase::Released && !unsafe) out.force_raw = v_m * (-p_.free_damping);
    else out.force_raw = Vec3();  // CommLost / 设备读取失败 / 卡顿：力立刻清零
  }

  out.force = saturate(out.force_raw, p_.force_limit, &out.force_saturated);
  f_prev_ = out.force;
  return out;
}

}  // namespace teleop
