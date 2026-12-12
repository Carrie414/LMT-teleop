// teleop_common/time_utils.hpp —— 时间戳与固定频率循环
#pragma once

#include <chrono>
#include <cstdint>
#include <thread>

namespace teleop {

// 包里的时间戳：CLOCK_REALTIME（跨机器时可配合 chrony/PTP 计算单向时延）
inline uint64_t wallNs() {
  return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                   std::chrono::system_clock::now().time_since_epoch())
                                   .count());
}

// 控制循环计时：单调时钟，不受 NTP 调整影响
inline uint64_t monoNs() {
  return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                   std::chrono::steady_clock::now().time_since_epoch())
                                   .count());
}

// 两个单调时间戳之差（秒），later 早于 earlier 时返回 0。
// 用于“距上一个包过了多久”：接收线程可能在本线程读取 now 之后才写入更新的时间戳，
// 直接做无符号减法会下溢成一个巨大的值，误触发看门狗。
inline double ageSec(uint64_t now_ns, uint64_t then_ns) {
  return now_ns > then_ns ? static_cast<double>(now_ns - then_ns) * 1e-9 : 0.0;
}

// 绝对时刻调度的固定频率循环。sleep_until 的最后 spin_us 微秒用忙等，抖动更小。
class RateLoop {
 public:
  explicit RateLoop(double hz, int spin_us = 0)
      : period_(std::chrono::nanoseconds(static_cast<int64_t>(1e9 / hz))),
        spin_(std::chrono::microseconds(spin_us)),
        next_(std::chrono::steady_clock::now() + period_) {}

  // 等到下一个周期；返回 true 表示本周期按时，false 表示已经超时（overrun）
  bool sleep() {
    using clock = std::chrono::steady_clock;
    auto now = clock::now();
    bool on_time = now <= next_;
    if (on_time) {
      if (next_ - now > spin_) std::this_thread::sleep_until(next_ - spin_);
      while (clock::now() < next_) {
      }
      next_ += period_;
    } else {
      ++overruns_;
      // 落后太多就重新对齐，避免连续补跑
      if (now - next_ > 10 * period_) next_ = now + period_;
      else next_ += period_;
    }
    return on_time;
  }

  uint64_t overruns() const { return overruns_; }
  double periodSec() const { return std::chrono::duration<double>(period_).count(); }

 private:
  std::chrono::nanoseconds period_;
  std::chrono::nanoseconds spin_;
  std::chrono::steady_clock::time_point next_;
  uint64_t overruns_ = 0;
};

}  // namespace teleop
