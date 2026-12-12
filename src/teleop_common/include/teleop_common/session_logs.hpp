// teleop_common/session_logs.hpp —— Follower 侧按“Leader 会话”分段写日志
//
// 桥接节点 / mock_follower 往往一直开着，而 Leader 每次实验重启一次。每检测到一个新会话
// （见 SeqTracker::newSession），就在 <root>/session_<YYYYmmdd_HHMMSS_mmm>/ 下开一组新日志。
// tools/analysis 按时间重叠把 Leader 的一次运行和对应的 Follower 会话配对。
//
// 线程：SessionDirs 由接收线程调用 newSession()；每个 SessionLogger 只由一个生产者线程 push，
//       它自己发现会话号变了就切换文件，所以不同线程的日志之间不需要额外同步。
#pragma once

#include <chrono>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <mutex>
#include <string>
#include <utility>

#include "teleop_common/async_logger.hpp"

namespace teleop {

class SessionDirs {
 public:
  explicit SessionDirs(std::string root) : root_(std::move(root)) {}

  // 开始一个新会话目录，返回会话号（从 1 开始）
  uint32_t newSession() {
    using namespace std::chrono;
    auto now = system_clock::now();
    std::time_t tt = system_clock::to_time_t(now);
    int ms = static_cast<int>(duration_cast<milliseconds>(now.time_since_epoch()).count() % 1000);
    char b[64];
    std::strftime(b, sizeof(b), "session_%Y%m%d_%H%M%S", std::localtime(&tt));
    char full[80];
    std::snprintf(full, sizeof(full), "%s_%03d", b, ms);
    std::filesystem::path dir = std::filesystem::path(root_) / full;
    std::filesystem::create_directories(dir);
    std::lock_guard<std::mutex> lk(m_);
    dir_ = dir.string();
    return ++id_;
  }

  std::pair<uint32_t, std::string> current() {
    std::lock_guard<std::mutex> lk(m_);
    return {id_, dir_};
  }

  const std::string& root() const { return root_; }

 private:
  std::string root_;
  std::mutex m_;
  uint32_t id_ = 0;
  std::string dir_;
};

template <typename Row>
class SessionLogger {
 public:
  SessionLogger(SessionDirs* dirs, std::string filename) : dirs_(dirs), fname_(std::move(filename)) {}
  ~SessionLogger() { close(); }

  void push(const Row& r) {
    if (!dirs_) return;
    auto cur = dirs_->current();
    if (cur.first == 0) return;  // 还没有会话
    if (cur.first != id_) {
      log_.close();
      log_.open(cur.second + "/" + fname_);
      id_ = cur.first;
    }
    log_.push(r);
  }
  void close() { log_.close(); }
  uint64_t dropped() const { return log_.dropped(); }

 private:
  SessionDirs* dirs_;
  std::string fname_;
  uint32_t id_ = 0;
  AsyncCsvLogger<Row> log_;
};

}  // namespace teleop
