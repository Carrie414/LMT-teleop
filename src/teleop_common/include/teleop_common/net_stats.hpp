// teleop_common/net_stats.hpp —— 序号跟踪（丢包/乱序/重复）、吞吐量和 RTT 统计
#pragma once

#include <cmath>
#include <cstdint>
#include <limits>

namespace teleop {

// 接收规则：只接受序号比当前最新更大的包；更小或相等的视为乱序/重复，丢弃并计数。
// 会话检测：对端重启后序号从 1 重新开始。如果距上一个包超过 reset_gap，或序号倒退超过
// kBigJump，就认为是新会话，统计清零并接受这个包（newSession() 返回 true 一次）。
class SeqTracker {
 public:
  static constexpr uint32_t kBigJump = 30000;

  explicit SeqTracker(uint64_t reset_gap_ns = 500'000'000ULL) : reset_gap_ns_(reset_gap_ns) {}

  // 返回 true 表示这个包是新的，应该使用。t_ns：接收时刻（任意单调时钟），0 = 不做间隔检测
  bool accept(uint32_t seq, uint64_t t_ns = 0) {
    if (have_) {
      bool gap = t_ns && last_t_ns_ && t_ns - last_t_ns_ > reset_gap_ns_;
      bool restart = static_cast<int32_t>(seq - latest_) < -static_cast<int32_t>(kBigJump);
      if (gap || restart) {
        total_lost_ += lost_;
        resetCounters();
        new_session_ = true;
      }
    }
    ++received_;
    ++total_received_;
    if (!have_) ++sessions_;
    if (!have_) {
      have_ = true;
      first_ = latest_ = seq;
      last_t_ns_ = t_ns;
      return true;
    }
    if (seq == latest_) {
      ++duplicates_;
      return false;
    }
    if (static_cast<int32_t>(seq - latest_) < 0) {  // 处理 uint32 回绕
      ++out_of_order_;
      return false;
    }
    lost_ += (seq - latest_ - 1);  // 跳过的序号先记为丢失
    latest_ = seq;
    last_t_ns_ = t_ns;
    return true;
  }

  // 读取并清除“新会话”标志
  bool newSession() {
    bool r = new_session_;
    new_session_ = false;
    return r;
  }

  bool have() const { return have_; }
  uint32_t latest() const { return latest_; }
  uint64_t received() const { return received_; }
  uint64_t lost() const { return lost_; }  // 上界：乱序晚到的包也先被记为丢失
  uint64_t outOfOrder() const { return out_of_order_; }
  uint64_t duplicates() const { return duplicates_; }
  // 以上计数只覆盖当前会话（间隔超过 reset_gap 或序号大幅倒退就清零）。
  // 下面三个是整个运行期间的累计值，不会清零，用于程序结束时的汇总。
  uint64_t totalReceived() const { return total_received_; }
  uint64_t totalLost() const { return total_lost_ + lost_; }
  uint64_t sessions() const { return sessions_; }
  double lossRate() const {
    if (!have_) return 0.0;
    double expected = static_cast<double>(latest_ - first_) + 1.0;
    double got = expected - static_cast<double>(lost_);
    return expected > 0 ? 1.0 - got / expected : 0.0;
  }

 private:
  void resetCounters() {
    have_ = false;
    first_ = latest_ = 0;
    received_ = lost_ = out_of_order_ = duplicates_ = 0;
    last_t_ns_ = 0;
  }
  uint64_t reset_gap_ns_;
  bool have_ = false, new_session_ = false;
  uint32_t first_ = 0, latest_ = 0;
  uint64_t last_t_ns_ = 0;
  uint64_t received_ = 0, lost_ = 0, out_of_order_ = 0, duplicates_ = 0;
  uint64_t total_received_ = 0, total_lost_ = 0, sessions_ = 0;
};

// 在线均值 / 标准差 / 最值（Welford）
class RunningStats {
 public:
  void add(double x) {
    ++n_;
    double d = x - mean_;
    mean_ += d / static_cast<double>(n_);
    m2_ += d * (x - mean_);
    if (x < min_) min_ = x;
    if (x > max_) max_ = x;
  }
  void reset() { *this = RunningStats(); }
  uint64_t count() const { return n_; }
  double mean() const { return n_ ? mean_ : 0.0; }
  double stddev() const { return n_ > 1 ? std::sqrt(m2_ / static_cast<double>(n_ - 1)) : 0.0; }
  double min() const { return n_ ? min_ : 0.0; }
  double max() const { return n_ ? max_ : 0.0; }

 private:
  uint64_t n_ = 0;
  double mean_ = 0, m2_ = 0;
  double min_ = std::numeric_limits<double>::infinity();
  double max_ = -std::numeric_limits<double>::infinity();
};

}  // namespace teleop
