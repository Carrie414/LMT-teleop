// mock_follower.cpp —— 不依赖 ROS / Gazebo 的模拟 Follower
//
// 用途：
//   * 在 Gazebo 还没跑通时，先把 Leader 程序、协议、离合、P-P 力反馈调通
//   * 阶段 2 时延实验里，单独测“网络 + Leader”部分（排除 Gazebo 实时因子和 ROS 调度的影响），作对照组
//
// 模型：末端是一个质量 m 的点，受笛卡尔阻抗 K(p_t - p) - D·v 驱动（和真控制器同一形式），
//       可选一面虚拟墙（z < wall_z 时产生向上的接触力），用来体验 P-P 的“摸到东西”。
//       或 --board_map=…：5×5 三材料实验板（见 board_sim.hpp），配合 tactile_explorer 跑完整探索流程。
//       目标处理与真控制器一致：工作空间盒裁剪 + 限速；看门狗超时保持最后目标。
//       有实验板时默认启用逐级加力（press_assist.hpp）；--assist=false 恢复为手直接控制下压。
//
// --sim_noise_mm / --sim_noise_n / --sim_bias_n / --sim_c0：给位姿和外力读数加噪声、零偏和系统变形 (mm/N)，
//       噪声截到 ±--sim_noise_bound 倍标准差（默认 3）。用来检查刚度测量在接近真机的读数下是否仍然可靠。默认全为 0，只留极小的抖动（真实读数不会一位不变）。
//
// --sim_fault=force_spike|force_lost|force_frozen|pose_frozen|pose_jump|comm_lost|monitor_lost|robot_stop：第 --sim_fault_press 次按压加载时注入一次故障，
//       持续 --sim_fault_s 秒（robot_stop 模拟碰撞保护或急停：发出通知后退出）。用来测试中止和恢复。
//       --sim_fault_air=true：改为在这次按压之前、探头悬空移动时注入。
//
// --emu_delay_ms=D：在 mock_follower 内部模拟单向 D ms 的网络延迟（两个方向各 D ms）。
//       只用于单机预演和测试工具链；阶段 2 的正式数据要用 tc netem 在真实网络上做。
//
// --leader_ip=<树莓派 IP>：由本机先连树莓派（单端口模式），WSL / 虚拟机 NAT 下也能用。
//
// --monitor_ip=127.0.0.1：另外以 200 Hz 发送监视包，给 udp_monitor 节点（数字孪生 / 探索推荐）用。
//
// 用法：mock_follower [--key=value ...]   主要参数见下方 getXxx 默认值
#include <algorithm>
#include <atomic>
#include <cmath>
#include <deque>
#include <csignal>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "teleop_common/async_logger.hpp"
#include "teleop_common/board_sim.hpp"
#include "teleop_common/bounded_noise.hpp"
#include "teleop_common/config.hpp"
#include "teleop_common/log_rows.hpp"
#include "teleop_common/net_stats.hpp"
#include "teleop_common/platform.hpp"
#include "teleop_common/press_assist.hpp"
#include "teleop_common/protocol.hpp"
#include "teleop_common/robot_stop.hpp"
#include "teleop_common/session_logs.hpp"
#include "teleop_common/time_utils.hpp"
#include "teleop_common/udp.hpp"
#include "teleop_common/vec.hpp"

using namespace teleop;

static std::atomic<bool> g_run{true};
static void onSignal(int) { g_run = false; }

struct PendingCmd {
  uint64_t release_mono_ns;
  CommandPacket cp;
};

struct LatestCmd {
  std::mutex mtx;
  std::deque<PendingCmd> pending;  // 模拟延迟：到 release 时刻才“到达”
  bool have = false;
  CommandPacket cp{};
  uint64_t rx_mono_ns = 0;
  SeqTracker tracker;
  uint64_t rx_window = 0;
};

static double clampd(double v, double lo, double hi) { return v < lo ? lo : (v > hi ? hi : v); }

int main(int argc, char** argv) {
  Config cfg;
  try {
    cfg.parseArgs(argc, argv);
  } catch (const std::exception& e) {
    std::fprintf(stderr, "[mock_follower] %s\n", e.what());
    return 2;
  }
  const int cmd_port = cfg.getInt("cmd_port", 50001);
  const int state_port = cfg.getInt("state_port", 50002);
  const std::string leader_ip = cfg.getString("leader_ip", "");  // 空 = 从第一个命令包学习
  const double rate_hz = cfg.getDouble("rate_hz", 1000.0);
  const double K = cfg.getDouble("stiffness", 800.0);                    // N/m
  const double D = cfg.getDouble("damping", 2.0 * std::sqrt(800.0 * 3.0));  // N·s/m（m=3 kg 临界阻尼）
  const double mass = cfg.getDouble("mass", 3.0);                         // kg（末端等效质量）
  const double vmax = cfg.getDouble("max_target_speed", 0.5);             // m/s 目标限速
  const double watchdog_s = cfg.getDouble("watchdog_ms", 100.0) / 1e3;
  const bool wall_on = cfg.getBool("wall", false);
  const bool force_valid = cfg.getBool("force_valid", true);  // false：模拟力源失效，测试 P-F 的保护
  const double wall_z = cfg.getDouble("wall_z", 0.40);
  const double wall_k = cfg.getDouble("wall_k", 3000.0);
  const double duration_s = cfg.getDouble("duration_s", 0.0);
  const uint64_t emu_delay_ns = static_cast<uint64_t>(cfg.getDouble("emu_delay_ms", 0.0) * 1e6);
  auto lo = cfg.getVector("workspace_min", {0.25, -0.40, 0.05});
  auto hi = cfg.getVector("workspace_max", {0.75, 0.40, 0.80});
  auto p0v = cfg.getVector("initial_position", {0.307, 0.0, 0.487});
  Vec3 p = Vec3::from(p0v.data()), v;
  double q_actual[4] = {1, 0, 0, 0};
  Vec3 target = p;      // 限速后的有效目标
  Vec3 raw_target = p;  // 收到的目标

  std::unique_ptr<BoardSim> board;
  std::unique_ptr<PressAssist> assist;
  std::unique_ptr<UdpEndpoint> monitor;
  const std::string monitor_ip = cfg.getString("monitor_ip", "");
  try {
    board = std::make_unique<BoardSim>(cfg);
    assist = std::make_unique<PressAssist>(
        PressAssistParams::fromConfig(cfg, board->surfaceZ(), board->enabled(), vmax), p);
    if (!monitor_ip.empty())
      monitor = std::make_unique<UdpEndpoint>("0.0.0.0", 0, monitor_ip,
                                              static_cast<uint16_t>(cfg.getInt("monitor_port", 50003)));
  } catch (const std::exception& e) {
    std::fprintf(stderr, "[mock_follower] %s\n", e.what());
    return 2;
  }
  const double noise_z = cfg.getDouble("sim_noise_mm", 0.0) * 1e-3, noise_f = cfg.getDouble("sim_noise_n", 0.0);
  const double bias_f = cfg.getDouble("sim_bias_n", 0.0), sim_c0 = cfg.getDouble("sim_c0", 0.0) * 1e-3;
  BoundedNoise noise(static_cast<unsigned>(cfg.getInt("sim_seed", 1)), cfg.getDouble("sim_noise_bound", 3.0));
  Vec3 f_meas, p_meas = p;  // 上一周期的读数，和真机一样有一个周期的滞后
  const std::string fault = cfg.getString("sim_fault", "");
  const std::vector<std::string> kinds{"", "force_spike", "force_lost", "force_frozen", "pose_frozen", "pose_jump",
                                       "comm_lost", "monitor_lost", "robot_stop"};
  if (std::find(kinds.begin(), kinds.end(), fault) == kinds.end()) {
    std::fprintf(stderr, "[mock_follower] sim_fault 不能是 %s，可选项见文件开头\n", fault.c_str());
    return 2;
  }
  const uint32_t fault_press = static_cast<uint32_t>(cfg.getInt("sim_fault_press", 2));
  const bool fault_air = cfg.getBool("sim_fault_air", false);
  const double fault_s = cfg.getDouble("sim_fault_s", 2.0);
  double fault_t = -1;  // < 0：还没有触发
  int exit_code = 0;
  uint32_t monitor_seq = 0;
  uint64_t last_monitor = 0;

  std::signal(SIGINT, onSignal);
  std::signal(SIGTERM, onSignal);

  UdpEndpoint rx("0.0.0.0", static_cast<uint16_t>(cmd_port), "", 0);
  UdpEndpoint tx_separate("0.0.0.0", 0, "", static_cast<uint16_t>(state_port));
  // 指定了 leader_ip：收发共用 cmd_port 这一个端口，NAT 映射才能让树莓派的包回到这里
  if (!leader_ip.empty() && !rx.setRemote(leader_ip, static_cast<uint16_t>(state_port))) {
    std::fprintf(stderr, "[mock_follower] leader_ip 格式错误：%s\n", leader_ip.c_str());
    return 2;
  }
  UdpEndpoint& tx = leader_ip.empty() ? tx_separate : rx;
  std::printf("[mock_follower] 监听端口 %d，状态发往 %s:%d，K=%.0f D=%.1f m=%.1f 虚拟墙=%s 模拟延迟=%.1f ms\n",
              cmd_port, leader_ip.empty() ? "<自动识别>" : leader_ip.c_str(), state_port, K, D, mass,
              wall_on ? "开" : "关", emu_delay_ns * 1e-6);

  // 日志：<log_dir>/<tag>/session_<时间>/follower_{net,track}.csv，每个 Leader 会话一组
  const bool log_on = cfg.getBool("log", true);
  std::string tag = cfg.getString("tag", "");
  if (tag.empty()) {
    char b[32];
    std::time_t now = std::time(nullptr);
    std::strftime(b, sizeof(b), "mock_%Y%m%d_%H%M%S", std::localtime(&now));
    tag = b;
  }
  const auto root = std::filesystem::path(cfg.getString("log_dir", "logs")) / tag;
  SessionDirs sessions(root.string());
  SessionLogger<NetLogRow> net_log(log_on ? &sessions : nullptr, "follower_net.csv");
  SessionLogger<FollowerLogRow> trk_log(log_on ? &sessions : nullptr, "follower_track.csv");
  if (log_on) {
    std::filesystem::create_directories(root);
    std::ofstream((root / "follower_config.txt").string()) << cfg.dump();
    std::printf("[mock_follower] 日志目录：%s/session_*\n", root.string().c_str());
  }

  LatestCmd latest;
  std::thread rx_thread([&] {
    char buf[512];
    while (g_run) {
      int n = rx.receive(buf, sizeof(buf), 100);
      if (n <= 0) continue;
      uint64_t t_rx = wallNs();
      CommandPacket cp;
      if (!parsePacket(buf, static_cast<size_t>(n), PacketType::Command, cp)) continue;
      bool acc;
      {
        std::lock_guard<std::mutex> lk(latest.mtx);
        const bool first = !latest.tracker.have();
        acc = latest.tracker.accept(cp.h.seq, monoNs());
        if (first || latest.tracker.newSession()) {
          sessions.newSession();
          std::printf("[mock_follower] 新的 Leader 会话\n");
        }
        ++latest.rx_window;
        if (acc) latest.pending.push_back({monoNs() + emu_delay_ns, cp});
      }
      if (acc && !tx.hasRemote()) tx.setRemote(rx.lastSender(), static_cast<uint16_t>(state_port));
      net_log.push(NetLogRow::make(t_rx, cp.h, acc, static_cast<size_t>(n)));
    }
  });

  // 忙等会持续占用 CPU；虚拟机里和 Gazebo 抢 CPU，默认关闭（spin_us=0）
  RateLoop loop(rate_hz, resolveSpinUs(cfg));
  const double dt = 1.0 / rate_hz;
  uint32_t seq = 0;
  std::deque<std::pair<uint64_t, StatePacket>> out_queue;  // 模拟延迟的发送队列
  const uint64_t t0 = monoNs();
  uint64_t last_print = t0;

  while (g_run) {
    const uint64_t now = monoNs();
    if (duration_s > 0 && (now - t0) * 1e-9 >= duration_s) break;
    if (fault_t >= 0) fault_t += dt;
    else if (!fault.empty() &&
             (fault_air ? assist->report().done_id + 1 == fault_press && assist->report().state == PressState::Free
                        : assist->report().press_id == fault_press && assist->report().state == PressState::Load &&
                              assist->report().n_levels > 0)) {
      fault_t = 0;
      if (fault == "robot_stop") {
        MonitorPacket mp{};
        p_meas.to(mp.p_actual);
        std::copy(q_actual, q_actual + 4, mp.q_actual);
        mp.status = kStatusSimulated;
        fillPress(mp, assist->report());
        sendRobotStop(monitor_ip, static_cast<uint16_t>(cfg.getInt("monitor_port", 50003)), mp);
        std::printf("[mock_follower] 模拟碰撞保护 / 急停，退出\n");
        exit_code = 4;
        break;
      }
    }
    const bool faulty = fault_t >= 0 && fault_t < fault_s;
    const bool force_ok = force_valid && !(faulty && fault == "force_lost");
    uint32_t status = kStatusOk | kStatusSimulated;
    if (force_ok) status |= kStatusForceValid;
    CommandPacket cp{};
    bool have;
    uint64_t rx_mono;
    {
      std::lock_guard<std::mutex> lk(latest.mtx);
      while (!latest.pending.empty() && latest.pending.front().release_mono_ns <= now) {
        latest.cp = latest.pending.front().cp;
        latest.rx_mono_ns = latest.pending.front().release_mono_ns;
        latest.have = true;
        latest.pending.pop_front();
      }
      have = latest.have;
      cp = latest.cp;
      rx_mono = latest.rx_mono_ns;
    }
    const bool fresh = have && ageSec(now, rx_mono) <= watchdog_s && !(faulty && fault == "comm_lost");
    if (have && !fresh) status |= kStatusWatchdog;
    if (fresh && !(cp.flags & kCmdFlagNoTarget)) raw_target = Vec3::from(cp.p_target);

    // 工作空间裁剪
    Vec3 clipped(clampd(raw_target.x, lo[0], hi[0]), clampd(raw_target.y, lo[1], hi[1]),
                 clampd(raw_target.z, lo[2], hi[2]));
    if ((clipped - raw_target).norm() > 1e-9) status |= kStatusTargetClipped;
    clipped = assist->update(dt, clipped, cp.clutch != 0, fresh, force_ok, p_meas, f_meas.z,
                             (cp.flags & kCmdFlagFault) != 0);
    // 限速
    Vec3 step = clipped - target;
    double maxstep = vmax * dt;
    if (step.norm() > maxstep) {
      step = step * (maxstep / step.norm());
      status |= kStatusRateLimited;
    }
    target += step;

    // 点质量 + 阻抗 + 虚拟墙（半隐式欧拉）
    Vec3 f_contact;
    if (wall_on && p.z < wall_z) f_contact.z = wall_k * (wall_z - p.z) - 20.0 * std::min(v.z, 0.0);
    f_contact += board->force(p, v);
    Vec3 acc = ((target - p) * K - v * D + f_contact) / mass;
    v += acc * dt;
    p += v * dt;
    const Vec3 f_before = f_meas, p_before = p_meas;
    f_meas = f_contact;
    f_meas.z += noise(1e-6);
    if (board->enabled()) f_meas.z += bias_f + noise(noise_f);
    if (faulty && fault == "force_spike") f_meas.z += 12.0;
    p_meas = p;
    p_meas.z += -f_contact.z * sim_c0 + noise(noise_z + 1e-9);
    if (faulty && fault == "force_frozen") f_meas = f_before;
    if (faulty && fault == "pose_frozen") p_meas = p_before;
    if (faulty && fault == "pose_jump" && fault_t < 0.01) p_meas.z -= 0.02;

    StatePacket sp{};
    uint32_t echo_delay_us = have ? static_cast<uint32_t>(ageSec(monoNs(), rx_mono) * 1e6) : 0;
    fillHeader(sp.h, PacketType::State, ++seq, wallNs(), have ? cp.h.seq : 0,
               have ? cp.h.t_send_ns : 0, echo_delay_us);
    p_meas.to(sp.p_actual);
    std::copy(q_actual, q_actual + 4, sp.q_actual);
    v.to(sp.v_actual);
    // 外力估计的符号约定与 Franka 一致：表示环境作用在末端上的力
    f_meas.to(sp.f_ext);
    sp.status = status;
    out_queue.push_back({now + emu_delay_ns, sp});
    while (!out_queue.empty() && out_queue.front().first <= monoNs()) {
      if (tx.hasRemote()) tx.send(&out_queue.front().second, sizeof(StatePacket));
      out_queue.pop_front();
    }

    if (monitor && !(faulty && fault == "monitor_lost") && now - last_monitor >= 5'000'000ULL) {
      last_monitor = now;
      MonitorPacket mp{};
      fillHeader(mp.h, PacketType::Monitor, ++monitor_seq, wallNs(), 0, 0, 0);
      p_meas.to(mp.p_actual);
      std::copy(q_actual, q_actual + 4, mp.q_actual);
      v.to(mp.v_actual);
      f_meas.to(mp.f_ext);
      mp.status = status;
      fillPress(mp, assist->report());
      monitor->send(&mp, sizeof(mp));
    }

    if (have) {
      FollowerLogRow r{};
      r.t_ns = sp.h.t_send_ns;
      r.cmd_seq = cp.h.seq;
      r.clutch = cp.clutch;
      raw_target.to(r.p_target);
      p_meas.to(r.p_actual);
      v.to(r.v_actual);
      f_meas.to(r.f_ext);
      r.status = status;
      trk_log.push(r);
    }

    if (now - last_print >= 1'000'000'000ULL) {
      std::lock_guard<std::mutex> lk(latest.mtx);
      std::printf("[mock_follower] 收包=%4lluHz 丢包=%.2f%% %s 位置=(%.3f %.3f %.3f) 误差=%.4f m%s\n",
                  (unsigned long long)latest.rx_window, 100.0 * latest.tracker.lossRate(),
                  !have ? "等待Leader" : (fresh ? (cp.clutch ? "跟随中" : "已松开") : "命令超时"),
                  p.x, p.y, p.z, (raw_target - p).norm(), f_contact.z > 0 ? " 接触中" : "");
      std::fflush(stdout);
      latest.rx_window = 0;
      last_print = now;
    }
    loop.sleep();
  }

  g_run = false;
  rx_thread.join();
  net_log.close();
  trk_log.close();
  std::printf("[mock_follower] 已退出。\n");
  return exit_code;
}
