// mock_device.cpp —— 无 Falcon 时的模拟设备
//
// 手柄按脚本运动（正弦 / 圆 / 静止），B0 按固定节奏按下松开，用来：
//   * 方案子任务 1.5：用“模拟 Leader（发正弦目标）”测试 Follower 链路
//   * 在没有 Falcon 的机器上跑通整条链路、做阶段 2 的时延实验（标准动作完全可重复）
#include <cmath>
#include <cstdio>

#include "haptic_device.hpp"

namespace teleop {

class MockDevice : public HapticDevice {
 public:
  explicit MockDevice(const Config& c) {
    motion_ = c.getString("mock_motion", "sine");     // sine | circle | still
    axis_ = c.getInt("mock_axis", 1);                  // sine 的运动轴 0/1/2（设备坐标系）
    amp_ = c.getDouble("mock_amplitude", 0.02);        // m
    freq_ = c.getDouble("mock_freq", 0.25);            // Hz
    press_at_ = c.getDouble("mock_press_at", 1.0);     // s：第一次按下 B0 的时刻
    hold_ = c.getDouble("mock_hold", 1e9);             // s：每次按住多久（默认一直按）
    gap_ = c.getDouble("mock_gap", 1.0);               // s：松开多久
  }
  bool open() override { return true; }
  void close() override {}
  std::string name() const override { return "mock(" + motion_ + ")"; }

  bool getPosition(double t, Vec3& p) override {
    double tm = t - press_at_;  // 从第一次按下开始运动，按下瞬间位置连续
    if (tm < 0 || motion_ == "still") tm = 0;
    double w = 2 * M_PI * freq_;
    p = Vec3();
    if (motion_ == "sine") {
      double s = amp_ * std::sin(w * tm);
      if (axis_ == 0) p.x = s;
      else if (axis_ == 1) p.y = s;
      else p.z = s;
    } else if (motion_ == "circle") {
      p.y = amp_ * std::sin(w * tm);
      p.z = amp_ * (1 - std::cos(w * tm));
    }
    return true;
  }

  bool getButton(double t, int index) override {
    if (index != 0 || t < press_at_) return false;
    double period = hold_ + gap_;
    double ph = std::fmod(t - press_at_, period);
    return ph < hold_;
  }

  bool setForce(const Vec3& f) override {
    last_force_ = f;
    return true;
  }

 private:
  std::string motion_;
  int axis_;
  double amp_, freq_, press_at_, hold_, gap_;
  Vec3 last_force_;
};

#ifdef LEADER_WITH_DHD
std::unique_ptr<HapticDevice> makeDhdDevice(const Config& cfg);
#endif

std::unique_ptr<HapticDevice> makeHapticDevice(const Config& cfg) {
  std::string dev = cfg.getString("device", "falcon");
  if (dev == "mock") return std::make_unique<MockDevice>(cfg);
#ifdef LEADER_WITH_DHD
  if (dev == "falcon") return makeDhdDevice(cfg);
#else
  if (dev == "falcon") {
    std::fprintf(stderr,
                 "[leader] this binary was built WITHOUT the DHD SDK. Rebuild with -DDHD_ROOT=<path> "
                 "or run with --device=mock\n");
    return nullptr;
  }
#endif
  std::fprintf(stderr, "[leader] unknown device '%s' (falcon | mock)\n", dev.c_str());
  return nullptr;
}

}  // namespace teleop
