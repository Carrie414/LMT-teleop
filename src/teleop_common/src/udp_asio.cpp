// Boost.Asio 后端（默认）
#include "teleop_common/udp.hpp"

#include <poll.h>

#include <boost/asio.hpp>
#include <iostream>
#include <stdexcept>
#include <string>
#include <mutex>

namespace teleop {

namespace asio = boost::asio;
using asio::ip::udp;

struct UdpEndpoint::Impl {
  asio::io_context io;
  udp::socket socket{io};
  udp::endpoint remote;
  bool has_remote = false;
  bool learn_remote = false;
  uint16_t learn_port = 0;
  udp::endpoint last_sender;
  mutable std::mutex mtx;  // 只保护 remote / last_sender 的读写
};

UdpEndpoint::UdpEndpoint(const std::string& bind_ip, uint16_t bind_port,
                         const std::string& remote_ip, uint16_t remote_port)
    : impl_(std::make_unique<Impl>()) {
  udp::endpoint local(asio::ip::make_address(bind_ip.empty() ? "0.0.0.0" : bind_ip), bind_port);
  impl_->socket.open(udp::v4());
  // 不设 reuse_address：UDP 上它允许两个进程绑定同一端口，旧进程没关时会静默抢走一部分包。
  // 不设的话端口被占用会直接 bind 失败，问题一眼可见。（UDP 没有 TIME_WAIT，重启不需要它。）
  // 加大收发缓冲，1 kHz 时短暂卡顿也不至于在内核里丢包
  impl_->socket.set_option(asio::socket_base::receive_buffer_size(1 << 20));
  impl_->socket.set_option(asio::socket_base::send_buffer_size(1 << 20));
  boost::system::error_code bind_ec;
  impl_->socket.bind(local, bind_ec);
  if (bind_ec)
    throw std::runtime_error("bind() failed：端口 " + std::to_string(bind_port) + "，" + bind_ec.message() +
                             "。可能被占用，用此命令查找旧进程：ss -ulpn | grep " +
                             std::to_string(bind_port));
  if (!remote_ip.empty()) {
    impl_->remote = udp::endpoint(asio::ip::make_address(remote_ip), remote_port);
    impl_->has_remote = true;
  } else {
    impl_->learn_remote = true;
    impl_->learn_port = remote_port;
  }
}

UdpEndpoint::~UdpEndpoint() {
  boost::system::error_code ec;
  impl_->socket.close(ec);
}

bool UdpEndpoint::setRemote(const std::string& remote_ip, uint16_t remote_port) {
  boost::system::error_code ec;
  auto addr = asio::ip::make_address(remote_ip, ec);
  if (ec) return false;
  std::lock_guard<std::mutex> lk(impl_->mtx);
  impl_->remote = udp::endpoint(addr, remote_port);
  impl_->has_remote = true;
  impl_->learn_remote = false;
  return true;
}

bool UdpEndpoint::send(const void* data, size_t len) {
  udp::endpoint dst;
  {
    std::lock_guard<std::mutex> lk(impl_->mtx);
    if (!impl_->has_remote) return false;
    dst = impl_->remote;
  }
  boost::system::error_code ec;
  size_t n = impl_->socket.send_to(asio::buffer(data, len), dst, 0, ec);
  return !ec && n == len;
}

int UdpEndpoint::receive(void* buf, size_t cap, int timeout_ms) {
  // Asio 的同步 receive 会在内部无限期 poll，所以超时自己用 poll() 做
  pollfd pfd{};
  pfd.fd = impl_->socket.native_handle();
  pfd.events = POLLIN;
  int pr = ::poll(&pfd, 1, timeout_ms);
  if (pr == 0) return 0;
  if (pr < 0) return -1;
  udp::endpoint sender;
  boost::system::error_code ec;
  size_t n = impl_->socket.receive_from(asio::buffer(buf, cap), sender, 0, ec);
  if (ec) return -1;
  std::lock_guard<std::mutex> lk(impl_->mtx);
  impl_->last_sender = sender;
  if (impl_->learn_remote && !impl_->has_remote) {
    impl_->remote = udp::endpoint(sender.address(), impl_->learn_port ? impl_->learn_port : sender.port());
    impl_->has_remote = true;
  }
  return static_cast<int>(n);
}

bool UdpEndpoint::hasRemote() const {
  std::lock_guard<std::mutex> lk(impl_->mtx);
  return impl_->has_remote;
}

std::string UdpEndpoint::lastSender() const {
  std::lock_guard<std::mutex> lk(impl_->mtx);
  return impl_->last_sender.address().to_string();
}

uint16_t UdpEndpoint::lastSenderPort() const {
  std::lock_guard<std::mutex> lk(impl_->mtx);
  return impl_->last_sender.port();
}

}  // namespace teleop
