// teleop_common/platform.hpp —— 运行环境识别（WSL / 虚拟机 / 树莓派 / 实体机）
//
// 目的：同一份代码和配置在每个人的机器上都能直接用，不需要手动改参数。
// 目前只用来决定 spin_us（控制循环每周期最后的忙等时间）：
//   WSL / 虚拟机：0（忙等会和 Gazebo 抢 CPU，曾导致长时间卡顿）
//   单核 / 双核机器：0
//   其他（实体机、四核树莓派）：100，降低周期抖动
#pragma once

#include <algorithm>
#include <cctype>
#include <fstream>
#include <sstream>
#include <string>
#include <thread>

#include "teleop_common/config.hpp"

namespace teleop {

enum class Platform { Native, Wsl, VirtualMachine, RaspberryPi };

inline std::string readWholeFile(const char* path) {
  std::ifstream f(path);
  std::ostringstream os;
  if (f) os << f.rdbuf();
  return os.str();
}

// 根据系统文件内容判断；和读文件分开，便于单元测试
inline Platform classifyPlatform(const std::string& proc_version, const std::string& cpuinfo,
                                 const std::string& device_model) {
  if (device_model.find("Raspberry Pi") != std::string::npos) return Platform::RaspberryPi;
  std::string v = proc_version;
  std::transform(v.begin(), v.end(), v.begin(), [](unsigned char c) { return std::tolower(c); });
  // WSL2 的 cpuinfo 里也有 hypervisor，所以要先判断 WSL
  if (v.find("microsoft") != std::string::npos) return Platform::Wsl;
  if (cpuinfo.find("hypervisor") != std::string::npos) return Platform::VirtualMachine;
  return Platform::Native;
}

inline Platform detectPlatform() {
  return classifyPlatform(readWholeFile("/proc/version"), readWholeFile("/proc/cpuinfo"),
                          readWholeFile("/proc/device-tree/model"));
}

inline const char* platformName(Platform p) {
  switch (p) {
    case Platform::Wsl: return "WSL";
    case Platform::VirtualMachine: return "虚拟机";
    case Platform::RaspberryPi: return "树莓派";
    case Platform::Native: return "实体机";
  }
  return "未知";
}

inline int autoSpinUs(Platform p, unsigned cores) {
  if (p == Platform::Wsl || p == Platform::VirtualMachine || cores < 4) return 0;
  return 100;
}

// 整数版：负数 = 自动
inline int resolveSpinUs(int configured) {
  return configured >= 0 ? configured : autoSpinUs(detectPlatform(), std::thread::hardware_concurrency());
}

// 配置文件版：spin_us = auto 或不写 = 自动；写数字 = 用这个值
inline int resolveSpinUs(const Config& c) {
  return resolveSpinUs(c.getString("spin_us", "auto") == "auto" ? -1 : c.getInt("spin_us", -1));
}

}  // namespace teleop
