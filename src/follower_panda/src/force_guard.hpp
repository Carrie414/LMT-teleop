// force_guard.hpp —— 真机从端的外力零偏、外力检查和停止原因（不依赖 libfranka，可单独测试）
//   实时回调里用到的函数都不分配内存、不加锁、不做文件操作。
#pragma once

#include <Eigen/Dense>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>

#include "teleop_common/protocol.hpp"

namespace teleop {

// ---- 静止时取外力零偏 ----
enum class BiasError : uint8_t { None, TooFewSamples, NonFiniteSample, Overflow };

inline const char* biasErrorText(BiasError e) {
  switch (e) {
    case BiasError::None: return "正常";
    case BiasError::TooFewSamples: return "采样不足";
    case BiasError::NonFiniteSample: return "样本含 NaN 或无穷";
    case BiasError::Overflow: return "累加或均值溢出";
  }
  return "未知";
}

class ForceBias {
 public:
  explicit ForceBias(int required) : required_(required) {}

  // 返回 true 表示还要继续采样；出错后立即结束，之后的样本不能清除错误
  bool add(const Eigen::Vector3d& raw) {
    if (error_ != BiasError::None || samples_ >= required_) return false;
    if (!raw.allFinite()) {
      error_ = BiasError::NonFiniteSample;
      return false;
    }
    sum_ += raw;
    ++samples_;
    if (!sum_.allFinite()) error_ = BiasError::Overflow;
    return error_ == BiasError::None && samples_ < required_;
  }

  // 只有返回 None 时 mean 才被写入
  BiasError finish(Eigen::Vector3d& mean) const {
    if (error_ != BiasError::None) return error_;
    if (samples_ < required_ || samples_ <= 0) return BiasError::TooFewSamples;
    const Eigen::Vector3d m = sum_ / samples_;
    if (!std::isfinite(m.norm())) return BiasError::Overflow;  // 分量有限时模长也可能溢出
    mean = m;
    return BiasError::None;
  }
  int samples() const { return samples_; }

 private:
  int required_, samples_ = 0;
  Eigen::Vector3d sum_ = Eigen::Vector3d::Zero();
  BiasError error_ = BiasError::None;
};

// ---- 控制期间的停止判断 ----
enum class StopReason : uint8_t { None, BadForce, Overload, BadMotion };

struct ForceSample {
  Eigen::Vector3d force = Eigen::Vector3d::Zero();  // 补偿后的外力；reason == BadForce 时不可使用
  double norm = 0;
  StopReason reason = StopReason::None;
};

// 与有没有配置 wrench_sign 无关：符号未知时 sign = 1，检查照样执行
inline ForceSample checkForce(const Eigen::Vector3d& raw, const Eigen::Vector3d& bias, double sign, double force_stop) {
  ForceSample r;
  r.force = sign * (raw - bias);
  r.norm = r.force.norm();
  if (!raw.allFinite() || !r.force.allFinite() || !std::isfinite(r.norm)) r.reason = StopReason::BadForce;
  else if (r.norm > force_stop) r.reason = StopReason::Overload;
  return r;
}

// 只记第一个停止原因，之后的正常数据或其他故障都不能改写；重新启动程序才会清除
class StopLatch {
 public:
  void trip(StopReason r) {
    StopReason none = StopReason::None;
    if (r != StopReason::None) reason_.compare_exchange_strong(none, r);
  }
  StopReason reason() const { return reason_.load(); }
  bool stopped() const { return reason() != StopReason::None; }

 private:
  std::atomic<StopReason> reason_{StopReason::None};
  static_assert(std::atomic<StopReason>::is_always_lock_free, "实时回调里不能用带锁的原子量");
};

inline int stopExitCode(StopReason r) {
  return r == StopReason::None ? 0 : r == StopReason::Overload ? 5 : 4;
}

inline uint32_t followerStatus(bool lost, bool clipped, bool sign_known, StopReason stop) {
  uint32_t s = 0;
  if (stop == StopReason::None) s |= kStatusOk;
  if (lost) s |= kStatusWatchdog;
  if (clipped) s |= kStatusTargetClipped;
  if (sign_known && stop == StopReason::None) s |= kStatusForceValid;
  return s;
}

// 首周期异常时，初始化姿态仅供定位，不能声明已有有效关节快照。
inline void fillMonitorJoints(MonitorPacket& packet, const double* joints, bool have_snapshot) {
  const Eigen::Map<const Eigen::Matrix<double, 7, 1>> q(joints);
  packet.joints_valid = have_snapshot && q.allFinite();
  if (packet.joints_valid)
    std::copy_n(joints, 7, packet.joints);
  else
    std::fill_n(packet.joints, 7, 0.0);
}

}  // namespace teleop
