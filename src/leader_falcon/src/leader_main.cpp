// leader_main.cpp —— Leader 程序（Falcon 端，不依赖 ROS）
//
// 线程：
//   触觉循环 1 kHz：读 Falcon → LeaderCore（离合/映射/P-P 或 P-F/安全）→ 输出力 → 发命令包 → 写日志
//   UDP 接收：阻塞接收状态包，按序号丢弃过时包，更新“最新 Follower 状态”（mutex 保护）
//   日志：AsyncCsvLogger 后台线程写 CSV
//
// 用法：
//   leader_falcon --config=config/leader_stage1_local.conf [--key=value ...]
//   leader_falcon --config=... --device=mock          # 无 Falcon，正弦轨迹（子任务 1.5 / 时延实验）
#include <atomic>
#include <csignal>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <mutex>
#include <thread>

#include "haptic_device.hpp"
#include "leader_core.hpp"
#include "teleop_common/async_logger.hpp"
#include "teleop_common/config.hpp"
#include "teleop_common/log_rows.hpp"
#include "teleop_common/net_stats.hpp"
#include "teleop_common/platform.hpp"
#include "teleop_common/protocol.hpp"
#include "teleop_common/time_utils.hpp"
#include "teleop_common/udp.hpp"

using namespace teleop;

namespace {

std::atomic<bool> g_run{true};
void onSignal(int) { g_run = false; }

struct LeaderLogRow {
  uint64_t t_ns;       // 系统时钟（和包里的时间戳一致，可跨机器对齐）
  uint8_t phase, button, clutch, saturated, overrun, stalled;
  double x_m[3], p_target[3], p_s[3], v_s[3], force[3];
  uint32_t cmd_seq, state_seq;
  double fs_age_ms, ramp, rtt_ms;
  uint64_t t_mono_ns;  // 单调时钟（不受系统时间调整影响，用来判断循环是否停顿）
  double loop_dt_ms;   // 距上一周期开始的时间
  double f_ext[3], f_env[3];  // 收到的外力 / 低通+死区后的外力（基座系；P-P 时 f_env 为 0）
  uint8_t f_valid;
  double tdpa_energy, tdpa_damping;

  static const char* header() {
    return "t_ns,phase,button,clutch,saturated,overrun,xm_x,xm_y,xm_z,pt_x,pt_y,pt_z,"
           "ps_x,ps_y,ps_z,vs_x,vs_y,vs_z,f_x,f_y,f_z,cmd_seq,state_seq,fs_age_ms,ramp,rtt_ms,"
           "t_mono_ns,loop_dt_ms,stalled,fe_x,fe_y,fe_z,fenv_x,fenv_y,fenv_z,f_valid,tdpa_energy,tdpa_damping";
  }
  void write(std::ostream& os) const {
    os << t_ns << ',' << int(phase) << ',' << int(button) << ',' << int(clutch) << ','
       << int(saturated) << ',' << int(overrun);
    for (double d : x_m) os << ',' << d;
    for (double d : p_target) os << ',' << d;
    for (double d : p_s) os << ',' << d;
    for (double d : v_s) os << ',' << d;
    for (double d : force) os << ',' << d;
    os << ',' << cmd_seq << ',' << state_seq << ',' << fs_age_ms << ',' << ramp << ',' << rtt_ms;
    os << ',' << t_mono_ns << ',' << loop_dt_ms << ',' << int(stalled);
    for (double d : f_ext) os << ',' << d;
    for (double d : f_env) os << ',' << d;
    os << ',' << int(f_valid) << ',' << tdpa_energy << ',' << tdpa_damping;
  }
};

void printUsage() {
  std::printf(
      "用法：leader_falcon --config=<配置文件> [--key=value ...]\n"
      "  配置文件里的任何一项都可以在命令行覆盖，例如：\n"
      "    leader_falcon --config=src/leader_falcon/config/leader_stage1_local.conf --device=mock\n"
      "  常用参数：device=falcon|mock  mode=0(P-P)|1(P-F)  duration_s  kp  kd  pf_gain  pf_damping  force_limit  watchdog_ms  stall_ms\n"
      "               hw_watchdog_ms  require_hw_watchdog  spin_us  tag  log_dir\n"
      "  --help / -h：打印本说明后退出，不打开任何设备。\n");
}

// 接收线程与触觉循环共享的数据
struct SharedState {
  std::mutex mtx;
  FollowerState fs;
  uint64_t rx_mono_ns = 0;     // 最近一个新状态包的接收时刻（单调时钟）
  uint32_t seq = 0;            // 它的序号
  uint64_t t_send_ns = 0;      // 它的发送时间戳（用于回显）
  double last_rtt_ms = -1;
  SeqTracker tracker;
  RunningStats rtt_window;     // 每秒打印一次后清空
  uint64_t rx_bytes = 0, rx_count_window = 0;
};

LeaderParams paramsFromConfig(const Config& c) {
  LeaderParams p;
  p.scale = c.getDouble("scale", p.scale);
  auto am = c.getVector("axis_map", {-1, 0, 0, 0, -1, 0, 0, 0, 1});
  if (am.size() != 9) throw std::runtime_error("axis_map 需要 9 个数（行优先）");
  p.R = Mat3::fromRowMajor(am.data());
  p.kp = c.getDouble("kp", p.kp);
  p.kd = c.getDouble("kd", p.kd);
  p.free_damping = c.getDouble("free_damping", p.free_damping);
  p.force_limit = c.getDouble("force_limit", p.force_limit);
  p.soft_start_s = c.getDouble("soft_start_ms", p.soft_start_s * 1e3) / 1e3;
  p.watchdog_s = c.getDouble("watchdog_ms", p.watchdog_s * 1e3) / 1e3;
  p.anchor_reset_dist = c.getDouble("anchor_reset_dist", p.anchor_reset_dist);
  p.anchor_blend_s = c.getDouble("anchor_blend_ms", p.anchor_blend_s * 1e3) / 1e3;
  p.vel_filter_hz = c.getDouble("vel_filter_hz", p.vel_filter_hz);
  if (c.has("fixed_quat")) {
    auto q = c.getVector("fixed_quat", {});
    if (q.size() != 4) throw std::runtime_error("fixed_quat 需要 4 个数 (x y z w)");
    p.use_fixed_quat = true;
    for (int i = 0; i < 4; ++i) p.fixed_quat[i] = q[i];
  }
  const int mode = c.getInt("mode", 0);
  if (mode != 0 && mode != 1) throw std::runtime_error("mode 只能是 0（P-P）或 1（P-F）");
  p.mode = static_cast<uint8_t>(mode);
  p.pf_gain = c.getDouble("pf_gain", p.pf_gain);
  p.pf_damping = c.getDouble("pf_damping", p.pf_damping);
  p.pf_filter_hz = c.getDouble("pf_filter_hz", p.pf_filter_hz);
  p.pf_deadband = c.getDouble("pf_deadband", p.pf_deadband);
  p.tdpa = c.getBool("tdpa", p.tdpa);
  p.tdpa_max_damping = c.getDouble("tdpa_max_damping", p.tdpa_max_damping);
  return p;
}

std::string makeRunDir(const Config& c) {
  std::string base = c.getString("log_dir", "logs");
  std::string tag = c.getString("tag", "");
  if (tag.empty()) {
    char buf[32];
    std::time_t now = std::time(nullptr);
    std::strftime(buf, sizeof(buf), "%Y%m%d_%H%M%S", std::localtime(&now));
    tag = buf;
  }
  std::filesystem::path dir = std::filesystem::path(base) / tag;
  std::filesystem::create_directories(dir);
  return dir.string();
}

const char* phaseName(LeaderPhase p) {
  switch (p) {
    case LeaderPhase::WaitFirstState: return "WAIT_STATE";
    case LeaderPhase::Released: return "RELEASED";
    case LeaderPhase::Engaged: return "ENGAGED";
    case LeaderPhase::CommLost: return "COMM_LOST";
  }
  return "?";
}

}  // namespace

int main(int argc, char** argv) {
  // --help 必须在打开设备之前处理（以前它被当成普通参数 help=1，程序会继续打开 Falcon）
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (a == "--help" || a == "-h" || a.rfind("--help=", 0) == 0) {
      printUsage();
      return 0;
    }
  }

  Config cfg;
  try {
    cfg.parseArgs(argc, argv);
  } catch (const std::exception& e) {
    std::fprintf(stderr, "[leader] %s\n", e.what());
    return 2;
  }

  LeaderParams params;
  try {
    params = paramsFromConfig(cfg);
  } catch (const std::exception& e) {
    std::fprintf(stderr, "[leader] 配置错误：%s\n", e.what());
    return 2;
  }
  std::string perr = params.validate();
  if (!perr.empty()) {
    std::fprintf(stderr, "[leader] 参数无效：%s\n", perr.c_str());
    return 2;
  }

  const std::string remote_ip = cfg.getString("remote_ip", "127.0.0.1");
  const int cmd_port = cfg.getInt("cmd_port", 50001);
  const int state_port = cfg.getInt("state_port", 50002);
  const double rate_hz = cfg.getDouble("rate_hz", 1000.0);
  const double duration_s = cfg.getDouble("duration_s", 0.0);  // 0 = 一直跑
  const bool log_enabled = cfg.getBool("log", true);
  // 两个周期之间超过 stall_ms 视为卡顿：本周期力清零、强制松开离合，并在 stderr 报告
  const double stall_s = cfg.getDouble("stall_ms", 50.0) / 1e3;

  std::printf("[leader] 当前配置：\n%s", cfg.dump().c_str());
  std::printf("[leader] 力反馈模式：%s%s\n", params.mode == 1 ? "P-F" : "P-P", params.tdpa ? " + TDPA" : "");
  std::printf("[leader] 力上限 = %.2f N（代码硬上限 %.1f N）\n", params.force_limit, kHardForceLimitN);

  std::signal(SIGINT, onSignal);
  std::signal(SIGTERM, onSignal);

  // ---- 设备 ----
  auto dev = makeHapticDevice(cfg);
  if (!dev) return 3;
  if (!dev->open()) {
    std::fprintf(stderr, "[leader] 无法打开触觉设备：%s\n", dev->lastError().c_str());
    return 3;
  }
  std::printf("[leader] 设备：%s\n", dev->name().c_str());

  // ---- UDP ----
  // remote_ip = auto：单端口模式。等电脑端（设了 leader_ip）先发状态包，再把命令发回它的来源地址和端口。
  //                   电脑用 WSL、虚拟机 NAT、桥接网卡或原生 Ubuntu 都适用，这边不用知道电脑的 IP。
  // remote_ip = <IP>：发送端点（临时端口 -> Follower:cmd_port）和接收端点（state_port）分开，和以前一样。
  const bool auto_peer = remote_ip == "auto";
  std::unique_ptr<UdpEndpoint> tx, rx;
  try {
    if (!auto_peer)
      tx = std::make_unique<UdpEndpoint>("0.0.0.0", 0, remote_ip, static_cast<uint16_t>(cmd_port));
    rx = std::make_unique<UdpEndpoint>(cfg.getString("bind_ip", "0.0.0.0"),
                                       static_cast<uint16_t>(state_port), "", 0);
  } catch (const std::exception& e) {
    std::fprintf(stderr, "[leader] UDP 初始化失败：%s\n", e.what());
    dev->close();
    return 4;
  }
  if (auto_peer)
    std::printf("[leader] 在端口 %d 等待电脑端连接（电脑端要把 leader_ip 设为本机 IP）\n", state_port);
  else
    std::printf("[leader] 命令发往 %s:%d，在端口 %d 接收状态\n", remote_ip.c_str(), cmd_port, state_port);
  UdpEndpoint& cmd_out = auto_peer ? *rx : *tx;

  // ---- 日志 ----
  AsyncCsvLogger<LeaderLogRow> ctl_log;
  AsyncCsvLogger<NetLogRow> net_log;
  std::string run_dir;
  if (log_enabled) {
    run_dir = makeRunDir(cfg);
    ctl_log.open(run_dir + "/leader_control.csv");
    net_log.open(run_dir + "/leader_net.csv");
    std::ofstream(run_dir + "/leader_config.txt") << cfg.dump();
    std::printf("[leader] 日志目录：%s\n", run_dir.c_str());
  }

  SharedState shared;

  // ---- UDP 接收线程 ----
  std::thread rx_thread([&] {
    char buf[512];
    std::string peer_ip;  // 单端口模式下当前的电脑端地址
    uint16_t peer_port = 0;
    uint64_t peer_mono = 0;
    while (g_run) {
      int n = rx->receive(buf, sizeof(buf), 100);
      if (n <= 0) continue;
      const uint64_t t_rx = wallNs();
      StatePacket sp;
      if (!parsePacket(buf, static_cast<size_t>(n), PacketType::State, sp)) continue;
      if (auto_peer) {
        const std::string ip = rx->lastSender();
        const uint16_t port = rx->lastSenderPort();
        const uint64_t now = monoNs();
        if (ip != peer_ip || port != peer_port) {
          // 已有电脑端还在发包时，忽略其他来源，避免两台电脑同时控制同一个 Leader。
          // 原来的电脑端停发 0.5 s 后才允许切换（WSL / 虚拟机重启后 NAT 端口会变）。
          if (peer_port != 0 && ageSec(now, peer_mono) < 0.5) continue;
          rx->setRemote(ip, port);
          peer_ip = ip;
          peer_port = port;
          std::printf("[leader] 已连接电脑端 %s:%u\n", ip.c_str(), static_cast<unsigned>(port));
          std::fflush(stdout);
        }
        peer_mono = now;
      }
      bool accepted;
      int64_t rtt_ns = NetLogRow::rttNs(t_rx, sp.h);
      {
        std::lock_guard<std::mutex> lk(shared.mtx);
        accepted = shared.tracker.accept(sp.h.seq, monoNs());
        shared.rx_bytes += static_cast<uint64_t>(n);
        ++shared.rx_count_window;
        if (accepted) {
          shared.fs.valid = true;
          shared.fs.p = Vec3::from(sp.p_actual);
          shared.fs.v = Vec3::from(sp.v_actual);
          shared.fs.f = Vec3::from(sp.f_ext);
          shared.fs.f_valid = (sp.status & kStatusForceValid) != 0;
          std::copy(sp.q_actual, sp.q_actual + 4, shared.fs.q);
          shared.fs.status = sp.status;
          shared.rx_mono_ns = monoNs();
          shared.seq = sp.h.seq;
          shared.t_send_ns = sp.h.t_send_ns;
          if (rtt_ns >= 0) {
            shared.last_rtt_ms = rtt_ns * 1e-6;
            shared.rtt_window.add(rtt_ns * 1e-6);
          }
        }
      }
      if (net_log.isOpen()) net_log.push(NetLogRow::make(t_rx, sp.h, accepted, static_cast<size_t>(n)));
    }
  });

  // ---- 触觉循环 ----
  LeaderCore core(params);
  const int spin_us = resolveSpinUs(cfg);  // auto：WSL / 虚拟机为 0，实体机和四核树莓派为 100
  std::printf("[leader] 运行环境：%s，%zu 位，%u 核，spin_us=%d\n", platformName(detectPlatform()),
              sizeof(void*) * 8, std::thread::hardware_concurrency(), spin_us);
  RateLoop loop(rate_hz, spin_us);
  const uint64_t t0 = monoNs();
  uint32_t cmd_seq = 0;
  uint64_t last_print = t0;
  uint64_t loops_window = 0, sat_window = 0;
  bool overrun = false;
  bool force_lost_prev = false;
  int dev_errors = 0;          // 连续读取失败次数（成功一次就清零）
  constexpr int kMaxDevErrors = 100;  // 1 kHz 下约 100 ms 连续失败 -> 退出（退出前清零力）
  Vec3 last_x_m;               // 上一帧有效的设备位置
  bool have_x_m = false;
  uint64_t prev_mono = 0;      // 上一周期开始时刻
  uint64_t stall_count = 0;
  double max_loop_dt_ms = 0;

  while (g_run) {
    const uint64_t now_mono = monoNs();
    const double t = (now_mono - t0) * 1e-9;
    const double loop_dt = prev_mono ? ageSec(now_mono, prev_mono) : 0.0;
    prev_mono = now_mono;
    if (loop_dt * 1e3 > max_loop_dt_ms) max_loop_dt_ms = loop_dt * 1e3;
    const bool stalled = stall_s > 0 && loop_dt > stall_s;
    if (stalled) {
      ++stall_count;
      // 先清零力，再报告。卡顿多半是虚拟机/系统没有调度本进程，期间软件无法干预，
      // 只能靠设备硬件看门狗（hw_watchdog_ms）断力。
      dev->setForce(Vec3());
      std::fprintf(stderr, "[leader] WARNING 警告：控制循环卡顿 (stalled) %.1f ms，t=%.3fs"
                           "（阈值 %.0f ms）-> 力已清零，离合已松开\n",
                   loop_dt * 1e3, t, stall_s * 1e3);
    }
    // 时长判断放在卡顿检测之后：长时间卡顿后到期退出时，上面的警告已经打印出来
    if (duration_s > 0 && t >= duration_s) break;

    LeaderInput in;
    in.t = t;
    in.loop_stalled = stalled;
    // 读失败时不能用 (0,0,0)：接合中会让目标跳 s·|x_m0|。沿用上一帧的有效位置，
    // 并告诉 LeaderCore（device_ok = false）：力清零、强制松开离合。
    Vec3 x_read;
    in.device_ok = dev->getPosition(t, x_read) && x_read.finite();
    if (in.device_ok) {
      last_x_m = x_read;
      have_x_m = true;
      dev_errors = 0;
    } else {
      if (dev_errors == 0)
        std::fprintf(stderr, "[leader] 设备读取失败 (failed)：%s\n", dev->lastError().c_str());
      if (++dev_errors > kMaxDevErrors) {
        std::fprintf(stderr, "[leader] 设备连续 %d 个周期读取失败，程序退出\n",
                     dev_errors);
        break;
      }
    }
    in.x_m = have_x_m ? last_x_m : Vec3();
    if (in.device_ok) {
      in.has_vel = dev->getVelocity(in.v_m);
    } else {
      in.has_vel = true;  // 读失败时速度按 0 处理，不用可能无效的设备速度
      in.v_m = Vec3();
    }
    in.button = dev->getButton(t, 0);

    uint32_t echo_seq;
    uint64_t echo_t, rx_mono;
    double rtt_ms;
    {
      std::lock_guard<std::mutex> lk(shared.mtx);
      in.fs = shared.fs;  // 零阶保持
      rx_mono = shared.rx_mono_ns;
      in.fs_age = shared.fs.valid ? ageSec(now_mono, rx_mono) : 1e9;
      echo_seq = shared.seq;
      echo_t = shared.t_send_ns;
      rtt_ms = shared.last_rtt_ms;
    }

    LeaderOutput out = core.step(in);
    if (out.force_source_lost != force_lost_prev) {
      std::fprintf(stderr, out.force_source_lost
                               ? "[leader] WARNING 警告：P-F 力源无效，t=%.3fs -> 力已清零，离合已松开\n"
                               : "[leader] P-F 力源恢复，t=%.3fs（松开再按 B0 才会跟随）\n", t);
      force_lost_prev = out.force_source_lost;
    }

    if (!dev->setForce(out.force)) {
      std::fprintf(stderr, "[leader] 力输出失败 (failed)：%s\n", dev->lastError().c_str());
    }

    // 命令包（等待第一个状态包期间也发“空目标”包，让 Follower 知道 Leader 地址、开始测 RTT）
    CommandPacket cp{};
    const uint64_t t_send = wallNs();
    uint32_t echo_delay_us =
        echo_t ? static_cast<uint32_t>(ageSec(monoNs(), rx_mono) * 1e6) : 0;
    fillHeader(cp.h, PacketType::Command, ++cmd_seq, t_send, echo_seq, echo_t, echo_delay_us);
    cp.mode = params.mode;
    cp.clutch = out.clutch;
    cp.flags = static_cast<uint16_t>((out.send_command ? 0 : kCmdFlagNoTarget) | (out.fault ? kCmdFlagFault : 0));
    out.p_target.to(cp.p_target);
    std::copy(out.q_target, out.q_target + 4, cp.q_target);
    out.v_target.to(cp.v_target);
    cmd_out.send(&cp, sizeof(cp));  // 单端口模式下还没连上电脑端时不会发出

    if (ctl_log.isOpen()) {
      LeaderLogRow r{};
      r.t_ns = t_send;
      r.phase = static_cast<uint8_t>(out.phase);
      r.button = in.button;
      r.clutch = out.clutch;
      r.saturated = out.force_saturated;
      r.overrun = overrun;
      in.x_m.to(r.x_m);
      out.p_target.to(r.p_target);
      in.fs.p.to(r.p_s);
      in.fs.v.to(r.v_s);
      out.force.to(r.force);
      r.cmd_seq = cmd_seq;
      r.state_seq = echo_seq;
      r.fs_age_ms = in.fs_age < 1e8 ? in.fs_age * 1e3 : -1;
      r.ramp = out.ramp;
      r.rtt_ms = rtt_ms;
      r.t_mono_ns = now_mono;
      r.loop_dt_ms = loop_dt * 1e3;
      r.stalled = stalled;
      in.fs.f.to(r.f_ext);
      out.f_env.to(r.f_env);
      r.f_valid = in.fs.f_valid;
      r.tdpa_energy = out.tdpa_energy;
      r.tdpa_damping = out.tdpa_damping;
      ctl_log.push(r);
    }

    ++loops_window;
    if (out.force_saturated) ++sat_window;

    // 每秒打印一次状态
    if (now_mono - last_print >= 1'000'000'000ULL) {
      double dt = (now_mono - last_print) * 1e-9;
      // 只在锁内复制统计量；打印放到锁外。以前在锁内 printf/fflush，终端输出一卡，
      // 接收线程也会卡在这把锁上，两个线程同时停。
      double rx_hz, loss_pct, rtt_mean, rtt_std, rtt_max;
      unsigned long long ooo;
      {
        std::lock_guard<std::mutex> lk(shared.mtx);
        rx_hz = shared.rx_count_window / dt;
        loss_pct = 100.0 * shared.tracker.lossRate();
        ooo = shared.tracker.outOfOrder();
        rtt_mean = shared.rtt_window.mean();
        rtt_std = shared.rtt_window.stddev();
        rtt_max = shared.rtt_window.max();
        shared.rtt_window.reset();
        shared.rx_count_window = 0;
      }
      std::printf(
          "[leader] t=%6.1fs %-10s 循环=%5.0fHz 超时=%llu 卡顿=%llu | 收包=%5.0fHz 丢包=%.2f%% 乱序=%llu | "
          "RTT 平均=%.3f 标准差=%.3f 最大=%.3f ms | 力=%.2fN 限幅=%llu | f_ext=(%.2f %.2f %.2f)%s\n",
          t, phaseName(out.phase), loops_window / dt, (unsigned long long)loop.overruns(),
          (unsigned long long)stall_count, rx_hz, loss_pct, ooo, rtt_mean, rtt_std, rtt_max, out.force.norm(),
          (unsigned long long)sat_window, in.fs.f.x, in.fs.f.y, in.fs.f.z,
          in.fs.f_valid ? "" : " 无效");
      std::fflush(stdout);
      loops_window = 0;
      sat_window = 0;
      last_print = now_mono;
    }

    overrun = !loop.sleep();
  }

  // ---- 退出：先清零力 ----
  dev->setForce(Vec3());
  dev->close();
  g_run = false;
  rx_thread.join();
  ctl_log.close();
  net_log.close();
  {
    std::lock_guard<std::mutex> lk(shared.mtx);
    // received / lost 是整个运行的累计值。收包间隔超过 0.5 s 时统计会分成新的“会话”
    // （sessions > 1 说明中途断过流或卡顿过），last_session_* 只是最后一个会话的计数。
    std::printf("[leader] done. sent=%u received=%llu lost=%llu sessions=%llu "
                "(last_session_received=%llu ooo=%llu dup=%llu) log_drops=%llu\n",
                cmd_seq, (unsigned long long)shared.tracker.totalReceived(),
                (unsigned long long)shared.tracker.totalLost(),
                (unsigned long long)shared.tracker.sessions(),
                (unsigned long long)shared.tracker.received(),
                (unsigned long long)shared.tracker.outOfOrder(),
                (unsigned long long)shared.tracker.duplicates(),
                (unsigned long long)(ctl_log.dropped() + net_log.dropped()));
    std::printf("[leader] timing: run=%.3fs overruns=%llu stalls(>%.0fms)=%llu max_loop_dt=%.1fms\n",
                (monoNs() - t0) * 1e-9, (unsigned long long)loop.overruns(), stall_s * 1e3,
                (unsigned long long)stall_count, max_loop_dt_ms);
  }
  if (!run_dir.empty()) std::printf("[leader] 日志：%s\n", run_dir.c_str());
  return 0;
}
