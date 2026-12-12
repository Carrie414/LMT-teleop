// teleop_common/async_logger.hpp —— 1 kHz 循环用的异步 CSV 日志
//
// 控制线程只往无锁单生产者/单消费者环形队列里 push 一个 POD 行，后台线程写文件。
// 队列满时丢弃新行并计数，绝不阻塞控制循环。
//
// Row 需要提供：
//   static const char* header();                 // CSV 表头（不含换行）
//   void write(std::ostream& os) const;          // 写一行（不含换行）
#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <fstream>
#include <string>
#include <thread>
#include <vector>

namespace teleop {

template <typename Row>
class AsyncCsvLogger {
 public:
  explicit AsyncCsvLogger(size_t capacity_pow2 = 1 << 16) : buf_(capacity_pow2), mask_(capacity_pow2 - 1) {}
  ~AsyncCsvLogger() { close(); }

  bool open(const std::string& path) {
    file_.open(path);
    if (!file_) return false;
    file_ << Row::header() << "\n";
    running_ = true;
    worker_ = std::thread([this] { run(); });
    return true;
  }

  bool isOpen() const { return running_.load(); }

  // 控制线程调用（单生产者）
  bool push(const Row& r) {
    if (!running_.load(std::memory_order_relaxed)) return false;
    const size_t head = head_.load(std::memory_order_relaxed);
    const size_t next = (head + 1) & mask_;
    if (next == tail_.load(std::memory_order_acquire)) {
      dropped_.fetch_add(1, std::memory_order_relaxed);
      return false;
    }
    buf_[head] = r;
    head_.store(next, std::memory_order_release);
    return true;
  }

  void close() {
    if (!running_.exchange(false)) return;
    if (worker_.joinable()) worker_.join();
    drain();
    file_.flush();
    file_.close();
  }

  uint64_t dropped() const { return dropped_.load(); }

 private:
  void drain() {
    size_t tail = tail_.load(std::memory_order_relaxed);
    while (tail != head_.load(std::memory_order_acquire)) {
      buf_[tail].write(file_);
      file_ << '\n';
      tail = (tail + 1) & mask_;
      tail_.store(tail, std::memory_order_release);
    }
  }
  void run() {
    while (running_.load()) {
      drain();
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
  }

  std::vector<Row> buf_;
  const size_t mask_;
  std::atomic<size_t> head_{0}, tail_{0};
  std::atomic<bool> running_{false};
  std::atomic<uint64_t> dropped_{0};
  std::ofstream file_;
  std::thread worker_;
};

}  // namespace teleop
