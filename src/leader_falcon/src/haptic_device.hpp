// haptic_device.hpp —— 触觉设备抽象：真 Falcon（DHD SDK）或无设备时的 mock
#pragma once

#include <memory>
#include <string>

#include "teleop_common/config.hpp"
#include "teleop_common/vec.hpp"

namespace teleop {

class HapticDevice {
 public:
  virtual ~HapticDevice() = default;
  virtual bool open() = 0;
  virtual void close() = 0;
  virtual std::string name() const = 0;
  // t：程序启动后的秒数（mock 用来生成轨迹）
  virtual bool getPosition(double t, Vec3& p) = 0;
  // 设备能直接给速度时返回 true
  virtual bool getVelocity(Vec3& v) { (void)v; return false; }
  virtual bool getButton(double t, int index) = 0;
  // 力必须已经过 10 N 限力；返回 false 表示设备报错
  virtual bool setForce(const Vec3& f) = 0;
  virtual std::string lastError() const { return ""; }
};

// device = "falcon"（需要编译时找到 DHD SDK）或 "mock"
std::unique_ptr<HapticDevice> makeHapticDevice(const Config& cfg);

}  // namespace teleop
