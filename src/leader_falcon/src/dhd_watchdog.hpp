// Device watchdog setup requires the DHD Expert SDK.
// Keep Expert Mode limited to this initialization operation.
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
  // Capture this error before another SDK call can change it.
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
  return "this DHD SDK has no dhdSetWatchdog()";
#endif
}

}  // namespace teleop
