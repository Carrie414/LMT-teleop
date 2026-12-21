// 纯 POSIX socket 后端（-DTELEOP_UDP_BACKEND=POSIX），行为与 Asio 后端一致
#include "teleop_common/udp.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <mutex>
#include <stdexcept>

namespace teleop {

struct UdpEndpoint::Impl {
  int fd = -1;
  sockaddr_in remote{};
  bool has_remote = false;
  bool learn_remote = false;
  uint16_t learn_port = 0;
  sockaddr_in last_sender{};
  mutable std::mutex mtx;
};

static bool makeAddr(const std::string& ip, uint16_t port, sockaddr_in& out) {
  out = sockaddr_in{};
  out.sin_family = AF_INET;
  out.sin_port = htons(port);
  return ::inet_pton(AF_INET, ip.c_str(), &out.sin_addr) == 1;
}

UdpEndpoint::UdpEndpoint(const std::string& bind_ip, uint16_t bind_port,
                         const std::string& remote_ip, uint16_t remote_port)
    : impl_(std::make_unique<Impl>()) {
  impl_->fd = ::socket(AF_INET, SOCK_DGRAM, 0);
  if (impl_->fd < 0) throw std::runtime_error("socket() failed：无法创建 UDP 套接字");
  // 不设 SO_REUSEADDR：UDP 上它允许两个进程绑定同一端口，旧进程没关时会静默抢走一部分包。
  // 不设的话端口被占用会直接 bind 失败，问题一眼可见。（UDP 没有 TIME_WAIT，重启不需要它。）
  int buf = 1 << 20;
  ::setsockopt(impl_->fd, SOL_SOCKET, SO_RCVBUF, &buf, sizeof(buf));
  ::setsockopt(impl_->fd, SOL_SOCKET, SO_SNDBUF, &buf, sizeof(buf));
  sockaddr_in local{};
  if (!makeAddr(bind_ip.empty() ? "0.0.0.0" : bind_ip, bind_port, local))
    throw std::runtime_error("本地 IP 格式错误：" + bind_ip);
  if (::bind(impl_->fd, reinterpret_cast<sockaddr*>(&local), sizeof(local)) < 0) {
    ::close(impl_->fd);
    throw std::runtime_error("bind() failed：端口 " + std::to_string(bind_port) +
                             " 可能被占用，用此命令查找旧进程：ss -ulpn | grep " +
                             std::to_string(bind_port));
  }
  if (!remote_ip.empty()) {
    if (!makeAddr(remote_ip, remote_port, impl_->remote))
      throw std::runtime_error("对方 IP 格式错误：" + remote_ip);
    impl_->has_remote = true;
  } else {
    impl_->learn_remote = true;
    impl_->learn_port = remote_port;
  }
}

UdpEndpoint::~UdpEndpoint() {
  if (impl_->fd >= 0) ::close(impl_->fd);
}

bool UdpEndpoint::setRemote(const std::string& remote_ip, uint16_t remote_port) {
  sockaddr_in a{};
  if (!makeAddr(remote_ip, remote_port, a)) return false;
  std::lock_guard<std::mutex> lk(impl_->mtx);
  impl_->remote = a;
  impl_->has_remote = true;
  impl_->learn_remote = false;
  return true;
}

bool UdpEndpoint::send(const void* data, size_t len) {
  sockaddr_in dst{};
  {
    std::lock_guard<std::mutex> lk(impl_->mtx);
    if (!impl_->has_remote) return false;
    dst = impl_->remote;
  }
  ssize_t n = ::sendto(impl_->fd, data, len, 0, reinterpret_cast<sockaddr*>(&dst), sizeof(dst));
  return n == static_cast<ssize_t>(len);
}

int UdpEndpoint::receive(void* buf, size_t cap, int timeout_ms) {
  pollfd pfd{};
  pfd.fd = impl_->fd;
  pfd.events = POLLIN;
  int pr = ::poll(&pfd, 1, timeout_ms);
  if (pr == 0) return 0;
  if (pr < 0) return -1;
  sockaddr_in sender{};
  socklen_t sl = sizeof(sender);
  ssize_t n = ::recvfrom(impl_->fd, buf, cap, 0, reinterpret_cast<sockaddr*>(&sender), &sl);
  if (n < 0) return -1;
  std::lock_guard<std::mutex> lk(impl_->mtx);
  impl_->last_sender = sender;
  if (impl_->learn_remote && !impl_->has_remote) {
    impl_->remote = sender;
    if (impl_->learn_port) impl_->remote.sin_port = htons(impl_->learn_port);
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
  char s[INET_ADDRSTRLEN] = {0};
  ::inet_ntop(AF_INET, &impl_->last_sender.sin_addr, s, sizeof(s));
  return s;
}

uint16_t UdpEndpoint::lastSenderPort() const {
  std::lock_guard<std::mutex> lk(impl_->mtx);
  return ntohs(impl_->last_sender.sin_port);
}

}  // namespace teleop
