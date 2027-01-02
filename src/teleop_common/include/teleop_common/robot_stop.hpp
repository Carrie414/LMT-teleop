// teleop_common/robot_stop.hpp —— 机械臂碰撞保护、急停或控制故障后，通知探索程序终止本局
//
// 从端程序停下后不再发正常的监视包，探索程序无法区分“网络断了”和“机械臂停了”，所以退出前专门发这个通知。
// 只是通知，不参与保护：机械臂此时已经由控制柜或控制回调停住。
#pragma once

#include <chrono>
#include <string>
#include <thread>

#include "teleop_common/press_assist.hpp"
#include "teleop_common/protocol.hpp"
#include "teleop_common/time_utils.hpp"
#include "teleop_common/udp.hpp"

namespace teleop {

// last：最后一次有效的位置等数据。UDP 可能丢包，所以 0.2 s 内重复发 40 次
inline void sendRobotStop(const std::string& monitor_ip, uint16_t port, MonitorPacket last) {
  if (monitor_ip.empty()) return;
  UdpEndpoint tx("0.0.0.0", 0, monitor_ip, port);
  last.press_stop = static_cast<uint8_t>(PressStop::RobotStop);
  last.status &= ~(kStatusOk | kStatusForceValid);
  for (uint32_t i = 0; i < 40; ++i) {
    // 序号从很大的值开始，不会被当成乱序旧包；从端重启后从 1 开始，也会被接受
    fillHeader(last.h, PacketType::Monitor, 0x80000000u + i, wallNs(), 0, 0, 0);
    tx.send(&last, sizeof(last));
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
}

}  // namespace teleop
