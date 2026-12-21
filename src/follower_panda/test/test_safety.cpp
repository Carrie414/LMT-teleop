#include <cmath>
#include <cstdio>
#include <limits>

#include "safety.hpp"

using namespace teleop;
static int failures = 0;
#define CHECK(c) do { if (!(c)) { std::printf("FAIL %d: %s\n", __LINE__, #c); ++failures; } } while (0)

int main() {
  TargetLimits l;
  const Eigen::Vector3d p0(0.45, 0, 0.3);
  TargetFilter f(l, p0);
  // 限速：1 ms 最多走 max_speed × dt
  Eigen::Vector3d prev = p0;
  for (int i = 0; i < 2000; ++i) {
    const Eigen::Vector3d t = f.step({0.9, 0.9, -1.0}, f.current(), 1e-3, false);
    CHECK((t - prev).norm() <= l.max_speed * 1e-3 + 1e-12);
    CHECK(f.inside(t));  // 任何时候都不离开工作空间盒
    prev = t;
  }
  CHECK(f.clipped());
  // 机械臂被挡住：目标最多领先 max_lead
  f.reset(p0);
  for (int i = 0; i < 5000; ++i) f.step({0.45, 0, 0.1}, p0, 1e-3, false);
  CHECK(std::fabs((f.current() - p0).norm() - l.max_lead) < 1e-9);
  // 断联：目标不动；非有限值：目标不动
  const Eigen::Vector3d held = f.current();
  f.step({0.6, 0.2, 0.5}, p0, 1e-3, true);
  CHECK((f.current() - held).norm() < 1e-12);
  f.step({std::numeric_limits<double>::quiet_NaN(), 0, 0}, p0, 1e-3, false);
  CHECK((f.current() - held).norm() < 1e-12);
  Eigen::Matrix<double, 2, 1> w(5, -5), z(0, 0.5);
  const auto r = limitRate<2>(w, z, 1.0);
  CHECK(r(0) == 1.0 && r(1) == -0.5);
  if (!failures) std::printf("follower_panda safety: all tests passed\n");
  return failures ? 1 : 0;
}
