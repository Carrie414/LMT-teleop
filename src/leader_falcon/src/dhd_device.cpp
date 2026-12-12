// dhd_device.cpp —— Novint Falcon，经 Force Dimension DHD SDK（CHAI3D 自带版本）
// 只有 CMake 找到 DHD SDK 时才编译（定义 LEADER_WITH_DHD）
#include <dhdc.h>

#include <cstdio>

#include "dhd_watchdog.hpp"
#include "haptic_device.hpp"
#include "leader_core.hpp"  // kHardForceLimitN

namespace teleop {

class DhdDevice : public HapticDevice {
 public:
  explicit DhdDevice(const Config& c) {
    use_dev_vel_ = c.getBool("use_device_velocity", true);
    device_index_ = c.getInt("dhd_device_index", -1);
    hw_watchdog_ms_ = c.getDouble("hw_watchdog_ms", 20.0);
    require_hw_watchdog_ = c.getBool("require_hw_watchdog", true);
  }
  ~DhdDevice() override { close(); }

  bool open() override {
    id_ = device_index_ >= 0 ? dhdOpenID(static_cast<char>(device_index_)) : dhdOpen();
    if (id_ < 0) {
      err_ = dhdErrorGetLastStr();
      return false;
    }
    name_ = dhdGetSystemName(static_cast<char>(id_));
    // 先输出零力，再设硬件看门狗，最后才使能力输出
    dhdSetForce(0.0, 0.0, 0.0, static_cast<char>(id_));
    const std::string wd_err = enableDhdWatchdog(hw_watchdog_ms_, static_cast<char>(id_));
    if (hw_watchdog_ms_ <= 0) {
      std::fprintf(stderr, "[leader] WARNING: hardware force watchdog disabled (hw_watchdog_ms <= 0)\n");
    } else if (!wd_err.empty()) {
      if (require_hw_watchdog_) {
        err_ = "hardware force watchdog unavailable: " + wd_err +
               ". If the program stalls, the Falcon keeps the last force. Set require_hw_watchdog=false "
               "only if you accept that risk.";
        dhdClose(static_cast<char>(id_));
        id_ = -1;
        return false;
      }
      std::fprintf(stderr, "[leader] WARNING: hardware force watchdog unavailable (%s); continuing because "
                           "require_hw_watchdog=false\n", wd_err.c_str());
    } else {
      std::printf("[leader] hardware force watchdog: %.1f ms\n", hw_watchdog_ms_);
    }
    dhdEnableForce(DHD_ON, static_cast<char>(id_));
    return true;
  }

  void close() override {
    if (id_ >= 0) {
      dhdSetForce(0.0, 0.0, 0.0, static_cast<char>(id_));
      dhdClose(static_cast<char>(id_));
      id_ = -1;
    }
  }

  std::string name() const override { return std::string("DHD:") + (name_ ? name_ : "?"); }

  bool getPosition(double, Vec3& p) override {
    if (dhdGetPosition(&p.x, &p.y, &p.z, static_cast<char>(id_)) < 0) {
      err_ = dhdErrorGetLastStr();
      return false;
    }
    return true;
  }

  bool getVelocity(Vec3& v) override {
    if (!use_dev_vel_) return false;
    if (dhdGetLinearVelocity(&v.x, &v.y, &v.z, static_cast<char>(id_)) < 0) return false;
    return true;
  }

  bool getButton(double, int index) override {
    return dhdGetButton(index, static_cast<char>(id_)) == DHD_ON;
  }

  bool setForce(const Vec3& f) override {
    // 最后一道保险：即使上层出错，也不把超过 10 N 的力发给设备
    Vec3 g = LeaderCore::saturate(f, kHardForceLimitN);
    int r = dhdSetForce(g.x, g.y, g.z, static_cast<char>(id_));
    if (r < 0) {  // DHD_MOTOR_SATURATED (>0) 不算错误
      err_ = dhdErrorGetLastStr();
      return false;
    }
    return true;
  }

  std::string lastError() const override { return err_; }

 private:
  int id_ = -1;
  int device_index_ = -1;
  bool use_dev_vel_ = true;
  double hw_watchdog_ms_ = 20.0;
  bool require_hw_watchdog_ = true;
  const char* name_ = nullptr;
  std::string err_;
};

std::unique_ptr<HapticDevice> makeDhdDevice(const Config& cfg) {
  return std::make_unique<DhdDevice>(cfg);
}

}  // namespace teleop
