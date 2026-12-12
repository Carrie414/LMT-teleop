// teleop_common/udp.hpp —— 同步 UDP 端点
//
// 默认后端：Boost.Asio（方案指定）。编译时 -DTELEOP_UDP_BACKEND=POSIX 可切到纯 POSIX socket，
// 两者接口和行为一致，用于没有 Boost 的机器。
//
// 线程约定：一个 UdpEndpoint 只在一个线程里用。收发分开的程序（Leader、桥接节点）
// 各用一个发送端点和一个接收端点，正好对应协议里“每个方向一个端口”。
#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>

namespace teleop {

class UdpEndpoint {
 public:
  // bind_ip:bind_port 本端监听地址（"0.0.0.0" 表示所有网卡）
  // remote_ip:remote_port 默认发送目标；remote_ip 为空则在收到第一个包后回发给对方地址
  UdpEndpoint(const std::string& bind_ip, uint16_t bind_port, const std::string& remote_ip,
              uint16_t remote_port);
  ~UdpEndpoint();
  UdpEndpoint(const UdpEndpoint&) = delete;
  UdpEndpoint& operator=(const UdpEndpoint&) = delete;

  // 发送到默认目标；失败返回 false（不抛异常，1 kHz 循环里不能因为一次失败就退出）
  bool send(const void* data, size_t len);

  // 阻塞接收，最多等 timeout_ms 毫秒。返回字节数；超时返回 0；出错返回 -1
  // 如果构造时 remote_ip 为空，会记住发送方地址作为回发目标
  int receive(void* buf, size_t cap, int timeout_ms);

  // 修改默认发送目标（例如桥接节点从收到的第一个命令包里得知 Leader 的 IP）
  bool setRemote(const std::string& remote_ip, uint16_t remote_port);

  bool hasRemote() const;
  std::string lastSender() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace teleop
