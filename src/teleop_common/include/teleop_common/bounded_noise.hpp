// teleop_common/bounded_noise.hpp —— 仿真用的有界测量噪声：正态分布，超出 ±bound 倍标准差的截到边界
//
// 每个读数每个周期只在一处加一次。种子固定时序列可以复现。与布局、物性的随机序列无关（那两样由 scene.py 决定）。
#pragma once

#include <algorithm>
#include <random>

namespace teleop {

class BoundedNoise {
 public:
  explicit BoundedNoise(unsigned seed, double bound_sigma = 3.0) : rng_(seed), bound_(bound_sigma) {}
  double operator()(double std_dev) { return std_dev * std::clamp(gauss_(rng_), -bound_, bound_); }

 private:
  std::mt19937 rng_;
  std::normal_distribution<double> gauss_{0.0, 1.0};
  double bound_;
};

}  // namespace teleop
