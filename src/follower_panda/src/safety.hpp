// safety.hpp —— 真机从端的目标处理（不依赖 libfranka，可单独测试）
//   裁剪到工作空间盒 -> 限制目标领先实际位置的距离（= 限制接触力）-> 限速
#pragma once

#include <Eigen/Dense>
#include <algorithm>

namespace teleop {

struct TargetLimits {
  Eigen::Vector3d box_min{0.30, -0.25, 0.08}, box_max{0.65, 0.25, 0.55};
  double max_speed = 0.10;   // 目标限速 (m/s)
  double max_lead = 0.05;    // 目标最多领先实际位置多远 (m)；静态接触力上限约为 刚度 × max_lead
};

class TargetFilter {
 public:
  TargetFilter(const TargetLimits& l, const Eigen::Vector3d& start) : l_(l), current_(start) {}

  // goal：收到的目标；actual：末端实际位置；hold = true：不再跟随（断联 / 急停），目标停在当前值
  const Eigen::Vector3d& step(const Eigen::Vector3d& goal, const Eigen::Vector3d& actual, double dt, bool hold) {
    clipped_ = false;
    Eigen::Vector3d g = (hold || !goal.allFinite()) ? current_ : goal;
    const Eigen::Vector3d c = g.cwiseMax(l_.box_min).cwiseMin(l_.box_max);
    clipped_ = (c - g).norm() > 1e-9;
    g = c;
    const Eigen::Vector3d lead = g - actual;
    if (lead.norm() > l_.max_lead) g = actual + lead * (l_.max_lead / lead.norm());
    Eigen::Vector3d d = g - current_;
    const double max_step = l_.max_speed * dt;
    if (d.norm() > max_step) d *= max_step / d.norm();
    current_ += d;
    return current_;
  }
  void reset(const Eigen::Vector3d& p) { current_ = p; }
  const Eigen::Vector3d& current() const { return current_; }
  bool clipped() const { return clipped_; }
  bool inside(const Eigen::Vector3d& p) const {
    return p.allFinite() && (p.array() >= l_.box_min.array()).all() && (p.array() <= l_.box_max.array()).all();
  }

 private:
  TargetLimits l_;
  Eigen::Vector3d current_;
  bool clipped_ = false;
};

template <int N>
Eigen::Matrix<double, N, 1> limitRate(const Eigen::Matrix<double, N, 1>& wanted,
                                      const Eigen::Matrix<double, N, 1>& previous, double max_delta) {
  Eigen::Matrix<double, N, 1> out;
  for (int i = 0; i < N; ++i) out(i) = previous(i) + std::clamp(wanted(i) - previous(i), -max_delta, max_delta);
  return out;
}

}  // namespace teleop
