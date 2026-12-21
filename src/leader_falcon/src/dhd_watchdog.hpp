// 设置设备硬件看门狗需要 DHD 的 Expert Mode；只在这一步初始化时短暂开启。
#pragma once

#include <dhdc.h>
#include <algorithm>
#include <cmath>
#include <string>

namespace teleop {

inline std::string enableDhdWatchdog(double ms, char id) {
  if (ms <= 0) return "";
#ifdef LEADER_DHD_HAS_WATCHDOG
  const int ticks = std::clamp(
      static_cast<int>(std::lround(ms * 1000.0 / 125.0)), 1, 255);

  if (dhdEnableExpertMode() < 0)
    return std::string("dhdEnableExpertMode failed: ") + dhdErrorGetLastStr();

  const int result = dhdSetWatchdog(static_cast<unsigned char>(ticks), id);
  // 先保存错误信息，后面的 SDK 调用可能会覆盖它
  std::string error;
  if (result < 0)
    error = std::string("dhdSetWatchdog failed: ") + dhdErrorGetLastStr();

  const int disable_result = dhdDisableExpertMode();
  if (disable_result < 0) {
    const std::string disable_error =
        std::string("dhdDisableExpertMode failed: ") + dhdErrorGetLastStr();
    if (!error.empty()) error += "; ";
    error += disable_error;
  }
  return error;
#else
  (void)id;
  return "这个 DHD SDK 没有 dhdSetWatchdog()";
#endif
}

}  // namespace teleop
