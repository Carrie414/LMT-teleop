// udp_baseline.cpp —— 讲义 5 的 1 kHz 双向通信任务 / 阶段 2 的通信基线
//
//   一端（Follower 机器）：udp_baseline --role=echo
//   另一端（Leader 机器）：udp_baseline --role=client --remote_ip=<echo 机器 IP> --duration_s=60 --tag=lan_0ms
//
// client 按 rate_hz 发命令包（120 B），echo 端收到后立即回一个状态包（144 B，回显序号和时间戳）。
// client 每秒打印 平均/标准差/最大 RTT、吞吐量、丢包率，并把每个包写进 <log_dir>/<tag>/leader_net.csv，
// 可以直接用 tools/analysis/analyze_run.py 分析。不接机器人，只测网络 + 协议栈。
#include <atomic>
#include <mutex>
#include <csignal>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <thread>

#include "teleop_common/async_logger.hpp"
#include "teleop_common/config.hpp"
#include "teleop_common/log_rows.hpp"
#include "teleop_common/net_stats.hpp"
#include "teleop_common/protocol.hpp"
#include "teleop_common/time_utils.hpp"
#include "teleop_common/udp.hpp"

using namespace teleop;

static std::atomic<bool> g_run{true};
static void onSignal(int) { g_run = false; }

static int runEcho(const Config& cfg) {
  const int cmd_port = cfg.getInt("cmd_port", 50001);
  const int state_port = cfg.getInt("state_port", 50002);
  UdpEndpoint rx("0.0.0.0", static_cast<uint16_t>(cmd_port), "", 0);
  UdpEndpoint tx("0.0.0.0", 0, cfg.getString("leader_ip", ""), static_cast<uint16_t>(state_port));
  std::printf("[baseline/echo] listening on :%d, echoing to <sender>:%d\n", cmd_port, state_port);
  SeqTracker tr;
  uint32_t seq = 0;
  uint64_t last = monoNs(), win = 0;
  char buf[512];
  while (g_run) {
    int n = rx.receive(buf, sizeof(buf), 100);
    if (n > 0) {
      uint64_t rx_mono = monoNs();
      CommandPacket cp;
      if (parsePacket(buf, static_cast<size_t>(n), PacketType::Command, cp)) {
        tr.accept(cp.h.seq, rx_mono);
        ++win;
        if (!tx.hasRemote()) tx.setRemote(rx.lastSender(), static_cast<uint16_t>(state_port));
        StatePacket sp{};
        fillHeader(sp.h, PacketType::State, ++seq, wallNs(), cp.h.seq, cp.h.t_send_ns,
                   static_cast<uint32_t>(ageSec(monoNs(), rx_mono) * 1e6));
        sp.status = kStatusOk;
        tx.send(&sp, sizeof(sp));
      }
    }
    if (monoNs() - last >= 1'000'000'000ULL) {
      std::printf("[baseline/echo] rx=%llu pkt/s loss=%.2f%% ooo=%llu\n", (unsigned long long)win,
                  100 * tr.lossRate(), (unsigned long long)tr.outOfOrder());
      std::fflush(stdout);
      win = 0;
      last = monoNs();
    }
  }
  return 0;
}

static int runClient(const Config& cfg) {
  const std::string remote = cfg.getString("remote_ip", "127.0.0.1");
  const int cmd_port = cfg.getInt("cmd_port", 50001);
  const int state_port = cfg.getInt("state_port", 50002);
  const double rate = cfg.getDouble("rate_hz", 1000.0);
  const double duration = cfg.getDouble("duration_s", 10.0);
  UdpEndpoint tx("0.0.0.0", 0, remote, static_cast<uint16_t>(cmd_port));
  UdpEndpoint rx("0.0.0.0", static_cast<uint16_t>(state_port), "", 0);

  AsyncCsvLogger<NetLogRow> log;
  std::string tag = cfg.getString("tag", "");
  if (tag.empty()) {
    char b[32];
    std::time_t now = std::time(nullptr);
    std::strftime(b, sizeof(b), "baseline_%Y%m%d_%H%M%S", std::localtime(&now));
    tag = b;
  }
  auto dir = std::filesystem::path(cfg.getString("log_dir", "logs")) / tag;
  std::filesystem::create_directories(dir);
  log.open((dir / "leader_net.csv").string());

  std::atomic<uint64_t> rx_count{0}, rx_bytes{0};
  SeqTracker tr;
  RunningStats win_rtt, all_rtt;
  std::mutex mtx;
  std::thread rx_thread([&] {
    char buf[512];
    while (g_run) {
      int n = rx.receive(buf, sizeof(buf), 100);
      if (n <= 0) continue;
      uint64_t t_rx = wallNs();
      StatePacket sp;
      if (!parsePacket(buf, static_cast<size_t>(n), PacketType::State, sp)) continue;
      int64_t rtt = NetLogRow::rttNs(t_rx, sp.h);
      bool acc;
      {
        std::lock_guard<std::mutex> lk(mtx);
        acc = tr.accept(sp.h.seq, monoNs());
        if (rtt >= 0) {
          win_rtt.add(rtt * 1e-6);
          all_rtt.add(rtt * 1e-6);
        }
      }
      rx_count++;
      rx_bytes += static_cast<uint64_t>(n);
      log.push(NetLogRow::make(t_rx, sp.h, acc, static_cast<size_t>(n)));
    }
  });

  std::printf("[baseline/client] %s:%d at %.0f Hz for %.0f s, log %s\n", remote.c_str(), cmd_port, rate,
              duration, dir.string().c_str());
  RateLoop loop(rate, cfg.getInt("spin_us", 100));  // 基线测量默认保留 100 us 忙等，可用 --spin_us=0 关闭
  uint32_t seq = 0;
  const uint64_t t0 = monoNs();
  uint64_t last = t0, last_rx = 0, last_bytes = 0;
  while (g_run && (monoNs() - t0) * 1e-9 < duration) {
    CommandPacket cp{};
    fillHeader(cp.h, PacketType::Command, ++seq, wallNs(), 0, 0, 0);
    cp.flags = kCmdFlagNoTarget;
    tx.send(&cp, sizeof(cp));
    uint64_t now = monoNs();
    if (now - last >= 1'000'000'000ULL) {
      double dt = (now - last) * 1e-9;
      uint64_t c = rx_count, b = rx_bytes;
      std::lock_guard<std::mutex> lk(mtx);
      std::printf("[baseline/client] RTT mean=%.3f std=%.3f max=%.3f ms | rx %.0f pkt/s %.1f kbit/s | "
                  "loss=%.2f%% | overruns=%llu\n",
                  win_rtt.mean(), win_rtt.stddev(), win_rtt.max(), (c - last_rx) / dt,
                  (b - last_bytes) * 8 / dt / 1e3, 100 * tr.lossRate(),
                  (unsigned long long)loop.overruns());
      std::fflush(stdout);
      win_rtt.reset();
      last_rx = c;
      last_bytes = b;
      last = now;
    }
    loop.sleep();
  }
  const double T = (monoNs() - t0) * 1e-9;
  std::this_thread::sleep_for(std::chrono::milliseconds(300));  // 等最后的回包
  g_run = false;
  rx_thread.join();
  log.close();
  std::printf("[baseline/client] SUMMARY sent=%u recv=%llu loss=%.3f%% RTT mean=%.3f std=%.3f min=%.3f "
              "max=%.3f ms, one-way ~ %.3f ms, throughput rx=%.0f pkt/s\n",
              seq, (unsigned long long)rx_count.load(), 100 * tr.lossRate(), all_rtt.mean(),
              all_rtt.stddev(), all_rtt.min(), all_rtt.max(), all_rtt.mean() / 2, rx_count / T);
  return 0;
}

int main(int argc, char** argv) {
  Config cfg;
  try {
    cfg.parseArgs(argc, argv);
  } catch (const std::exception& e) {
    std::fprintf(stderr, "%s\n", e.what());
    return 2;
  }
  std::signal(SIGINT, onSignal);
  std::signal(SIGTERM, onSignal);
  std::string role = cfg.getString("role", "");
  if (role == "echo") return runEcho(cfg);
  if (role == "client") return runClient(cfg);
  std::fprintf(stderr, "usage: udp_baseline --role=echo|client [--remote_ip=..] [--rate_hz=1000] "
                       "[--duration_s=10] [--tag=..] [--log_dir=logs]\n");
  return 2;
}
