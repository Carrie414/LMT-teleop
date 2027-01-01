// follower_panda.cpp —— 真机 Panda 从端（libfranka 0.9.x，不依赖 ROS）
//
//   Leader --命令包--> 1 kHz 笛卡尔阻抗控制 --状态包--> Leader
//                                          --监视包（200 Hz）--> udp_monitor（ROS 2 探索 / RViz）
//
// 逐级加力（assist = true）：接近、稳定、分级加载、停止和卸载都在 1 kHz 回调里由 press_assist.hpp 完成，
// 主端或网络断开时本地卸载并抬起。启动前用 press_config.hpp 检查全部参数，缺项、单位错误或没有确认人就拒绝启动。
//
// 控制律与 Gazebo 控制器相同：τ = Jᵀ(-K·e - D·ẋ) + τ_null + C(q, q̇)，重力由控制柜补偿。
//
// 线程：libfranka 实时回调只用 try_lock 读写共享数据，拿不到锁就沿用上一周期的值，不会阻塞。
//
// 独立保护层（不依赖逐级加力）：工作空间盒、目标限速、目标领先距离、force_stop、控制柜碰撞检测。
//
// 停止：急停按钮、Ctrl+C、外力超过 force_stop、libfranka 报错（包括碰撞保护）。停止后程序退出，不会自动恢复；
//       退出前通知探索程序终止本局（robot_stop.hpp）。
#include <array>
#include <atomic>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <iostream>
#include <memory>
#include <mutex>
#include <thread>

#include <Eigen/Dense>
#include <franka/exception.h>
#include <franka/model.h>
#include <franka/robot.h>

#include "press_config.hpp"
#include "safety.hpp"
#include "teleop_common/async_logger.hpp"
#include "teleop_common/config.hpp"
#include "teleop_common/log_rows.hpp"
#include "teleop_common/net_stats.hpp"
#include "teleop_common/press_assist.hpp"
#include "teleop_common/protocol.hpp"
#include "teleop_common/robot_stop.hpp"
#include "teleop_common/time_utils.hpp"
#include "teleop_common/udp.hpp"

using namespace teleop;
using Vector7d = Eigen::Matrix<double, 7, 1>;

static std::atomic<bool> g_run{true};
static void onSignal(int) { g_run = false; }

struct Command {
  std::mutex mtx;
  bool have_target = false;
  Eigen::Vector3d target = Eigen::Vector3d::Zero();
  bool clutch = false, fault = false;  // 离合接合；主端因自身故障松开
  uint32_t seq = 0;
  uint64_t t_send_ns = 0, rx_mono_ns = 0;
  SeqTracker tracker;
};

struct Snapshot {
  std::mutex mtx;
  bool valid = false;
  double p[3] = {0}, q[4] = {0, 0, 0, 1}, v[3] = {0}, f[3] = {0}, joints[7] = {0};
  double raw[6] = {0};
  PressReport press;
  uint32_t status = 0;
  uint64_t t_mono_ns = 0;
};

static Vec3 toVec3(const Eigen::Vector3d& v) { return Vec3(v.x(), v.y(), v.z()); }

static Eigen::Vector3d vec3(const Config& c, const char* key, const Eigen::Vector3d& def) {
  const auto v = c.getVector(key, {def.x(), def.y(), def.z()});
  if (v.size() != 3) throw std::runtime_error(std::string(key) + " 需要 3 个数");
  return Eigen::Vector3d(v[0], v[1], v[2]);
}

// 环境作用在末端上的力（基座系）。现在来自关节力矩传感器加模型估算；以后换成外置力传感器时，
// 只替换这个函数：返回基座系、已去零偏、方向为“环境作用在末端上”的力，以及这一周期的读数是否有效。
struct ForceReading {
  Eigen::Vector3d f;
  bool valid;
};

static ForceReading readForce(const franka::RobotState& s, const Eigen::Vector3d& bias, double sign, bool sign_known) {
  const Eigen::Vector3d raw(s.O_F_ext_hat_K[0], s.O_F_ext_hat_K[1], s.O_F_ext_hat_K[2]);
  const Eigen::Vector3d f = sign * (raw - bias);
  return {f, sign_known && f.allFinite()};
}

int main(int argc, char** argv) {
  Config cfg;
  TargetLimits limits;
  try {
    cfg.parseArgs(argc, argv);
    limits.box_min = vec3(cfg, "workspace_min", limits.box_min);
    limits.box_max = vec3(cfg, "workspace_max", limits.box_max);
  } catch (const std::exception& e) {
    std::fprintf(stderr, "[panda] 配置错误：%s\n用法：follower_panda --config=<panda.conf> [--key=value ...]\n", e.what());
    return 2;
  }
  const std::string robot_ip = cfg.getString("robot_ip", "");
  const std::string leader_ip = cfg.getString("leader_ip", "");
  const std::string monitor_ip = cfg.getString("monitor_ip", "");
  const double K = cfg.getDouble("stiffness", 200), D = cfg.getDouble("damping", 30);
  const double Kr = cfg.getDouble("rot_stiffness", 15), Dr = cfg.getDouble("rot_damping", 2);
  const double Kn = cfg.getDouble("null_stiffness", 1);
  const double force_stop = cfg.getDouble("force_stop", 25);
  const double watchdog_s = cfg.getDouble("watchdog_ms", 100) / 1e3;
  const double tau_col = cfg.getDouble("collision_torque", 20), f_col = cfg.getDouble("collision_force", 25);
  const bool sign_known = cfg.has("wrench_sign");
  const double sign = cfg.getDouble("wrench_sign", 1.0);
  limits.max_speed = cfg.getDouble("max_speed", limits.max_speed);
  limits.max_lead = cfg.getDouble("max_lead", limits.max_lead);

  // 硬上限：配置写错时也不会让机械臂用很大的力或速度运动
  std::string err;
  if (robot_ip.empty() || leader_ip.empty()) err = "必须设置 robot_ip 和 leader_ip";
  else if (!(K > 0 && K <= 1000 && D >= 0 && D <= 100)) err = "stiffness 应在 (0, 1000]，damping 应在 [0, 100]";
  else if (!(Kr >= 0 && Kr <= 50 && Dr >= 0 && Dr <= 10 && Kn >= 0 && Kn <= 20)) err = "旋转 / 零空间增益超出范围";
  else if (!(limits.max_speed > 0 && limits.max_speed <= 0.3)) err = "max_speed 应在 (0, 0.3] m/s";
  else if (!(limits.max_lead > 0 && K * limits.max_lead <= 30)) err = "stiffness × max_lead 不能超过 30 N";
  else if (!(force_stop > 0 && force_stop <= 60)) err = "force_stop 应在 (0, 60] N";
  else if (!(tau_col > 0 && tau_col <= 60 && f_col > 0 && f_col <= 60)) err = "碰撞阈值应在 (0, 60]";
  else if ((limits.box_min.array() >= limits.box_max.array()).any()) err = "工作空间盒无效";
  else if (sign != 1.0 && sign != -1.0) err = "wrench_sign 只能是 1 或 -1";
  if (!err.empty()) {
    std::fprintf(stderr, "[panda] 参数无效：%s\n", err.c_str());
    return 2;
  }

  PressAssistParams press_params;
  try {  // 在连接机械臂之前检查：不通过就不会使能
    press_params = loadPandaPress(cfg, {limits.box_min.z(), limits.box_max.z(), K, limits.max_lead, limits.max_speed,
                                        force_stop, f_col});
    if (cfg.getString("force_source", "panda_estimate") != "panda_estimate")
      throw std::runtime_error("force_source 目前只支持 panda_estimate；外置力传感器的接口见 readForce()，驱动还没有写");
  } catch (const std::exception& e) {
    std::fprintf(stderr, "[panda] %s\n", e.what());
    return 2;
  }

  std::signal(SIGINT, onSignal);
  std::signal(SIGTERM, onSignal);
  std::printf("[panda] 当前配置：\n%s", cfg.dump().c_str());
  if (!sign_known) std::printf("[panda] WARNING 警告：没有设置 wrench_sign，外力只显示、不允许 P-F 使用\n");

  std::printf("[panda] 逐级加力：%s\n",
              press_params.enabled ? ("启用，参数版本 " + cfg.getString("assist_param_version", "") + "，确认人 " +
                                      cfg.getString("assist_confirmed_by", "")).c_str()
                                   : "关闭（assist = false），只能普通遥操作");

  Command cmd;
  Snapshot snap;
  AsyncCsvLogger<WrenchLogRow> wrench_log;
  std::thread rx_thread, tx_thread;
  int code = 0;
  try {
    franka::Robot robot(robot_ip);
    robot.setCollisionBehavior({{tau_col, tau_col, tau_col, tau_col, tau_col, tau_col, tau_col}},
                               {{tau_col, tau_col, tau_col, tau_col, tau_col, tau_col, tau_col}},
                               {{f_col, f_col, f_col, f_col, f_col, f_col}},
                               {{f_col, f_col, f_col, f_col, f_col, f_col}});
    franka::Model model = robot.loadModel();

    // ---- 静止时取外力零偏 ----
    std::printf("\n[panda] 确认：工作空间已清空、急停在手边、探头悬空没有接触任何东西。按回车继续，Ctrl+C 退出。\n");
    std::fflush(stdout);
    std::cin.get();
    if (!g_run || !std::cin) return 0;
    Eigen::Vector3d bias = Eigen::Vector3d::Zero();
    int samples = 0;
    franka::RobotState init;
    robot.read([&](const franka::RobotState& s) {
      bias += Eigen::Vector3d(s.O_F_ext_hat_K[0], s.O_F_ext_hat_K[1], s.O_F_ext_hat_K[2]);
      init = s;
      return ++samples < 500 && g_run;
    });
    if (!g_run) return 0;
    bias /= samples;

    const Eigen::Affine3d T0(Eigen::Matrix4d::Map(init.O_T_EE.data()));
    TargetFilter filter(limits, T0.translation());
    if (!filter.inside(T0.translation())) {
      std::fprintf(stderr, "[panda] 末端 (%.3f %.3f %.3f) 不在工作空间盒内，拒绝启动。请先手动移到盒内。\n",
                   T0.translation().x(), T0.translation().y(), T0.translation().z());
      return 3;
    }
    std::printf("[panda] 外力零偏 (%.2f %.2f %.2f) N，末端 (%.3f %.3f %.3f) m，开始控制\n", bias.x(), bias.y(),
                bias.z(), T0.translation().x(), T0.translation().y(), T0.translation().z());
    const std::string wrench_file = cfg.getString("wrench_log", "");
    if (!wrench_file.empty() && !wrench_log.open(wrench_file))
      throw std::runtime_error("打不开外力记录文件 " + wrench_file);

    // ---- UDP：单端口模式，由本机先连 Leader（和 Gazebo / mock 相同） ----
    UdpEndpoint link("0.0.0.0", static_cast<uint16_t>(cfg.getInt("cmd_port", 50001)), leader_ip,
                     static_cast<uint16_t>(cfg.getInt("state_port", 50002)));
    std::unique_ptr<UdpEndpoint> monitor;
    if (!monitor_ip.empty())
      monitor = std::make_unique<UdpEndpoint>("0.0.0.0", 0, monitor_ip,
                                              static_cast<uint16_t>(cfg.getInt("monitor_port", 50003)));
    // 线程引用了上面的局部变量：无论正常结束还是抛异常，都要先停线程再析构
    struct Joiner {
      std::thread &a, &b;
      ~Joiner() {
        g_run = false;
        if (a.joinable()) a.join();
        if (b.joinable()) b.join();
      }
    } joiner{rx_thread, tx_thread};

    rx_thread = std::thread([&] {
      char buf[512];
      while (g_run) {
        const int n = link.receive(buf, sizeof(buf), 100);
        CommandPacket cp;
        if (n <= 0 || !parsePacket(buf, static_cast<size_t>(n), PacketType::Command, cp)) continue;
        if (link.lastSender() != leader_ip) continue;  // 只接受指定的 Leader
        std::lock_guard<std::mutex> lk(cmd.mtx);
        if (!cmd.tracker.accept(cp.h.seq, monoNs())) continue;
        cmd.seq = cp.h.seq;
        cmd.t_send_ns = cp.h.t_send_ns;
        cmd.rx_mono_ns = monoNs();
        cmd.clutch = cp.clutch != 0;
        cmd.fault = (cp.flags & kCmdFlagFault) != 0;
        if (!(cp.flags & kCmdFlagNoTarget)) {
          const Eigen::Vector3d t(cp.p_target[0], cp.p_target[1], cp.p_target[2]);
          if (t.allFinite()) {
            cmd.target = t;
            cmd.have_target = true;
          }
        }
      }
    });

    tx_thread = std::thread([&] {
      RateLoop loop(1000.0, 0);
      uint32_t seq = 0, mseq = 0;
      while (g_run) {
        StatePacket sp{};
        MonitorPacket mp{};
        WrenchLogRow row{};
        bool valid;
        {
          std::lock_guard<std::mutex> lk(snap.mtx);
          // 控制回调停了就不再发状态：Leader 的看门狗会清零力
          valid = snap.valid && ageSec(monoNs(), snap.t_mono_ns) < 0.02;
          std::copy(snap.p, snap.p + 3, sp.p_actual);
          std::copy(snap.q, snap.q + 4, sp.q_actual);
          std::copy(snap.v, snap.v + 3, sp.v_actual);
          std::copy(snap.f, snap.f + 3, sp.f_ext);
          std::copy(snap.joints, snap.joints + 7, mp.joints);
          fillPress(mp, snap.press);
          sp.status = snap.status;
          row.t_mono_ns = snap.t_mono_ns;
          std::copy(snap.raw, snap.raw + 6, row.raw);
        }
        uint32_t eseq;
        uint64_t et, erx;
        {
          std::lock_guard<std::mutex> lk(cmd.mtx);
          eseq = cmd.seq;
          et = cmd.t_send_ns;
          erx = cmd.rx_mono_ns;
        }
        if (valid) {
          fillHeader(sp.h, PacketType::State, ++seq, wallNs(), eseq, et,
                     et ? static_cast<uint32_t>(ageSec(monoNs(), erx) * 1e6) : 0);
          link.send(&sp, sizeof(sp));
          Eigen::Vector3d::Map(row.bias) = bias;
          std::copy(sp.f_ext, sp.f_ext + 3, row.f);
          row.f_normal = sp.f_ext[2];
          std::copy(sp.p_actual, sp.p_actual + 3, row.p);
          std::copy(sp.q_actual, sp.q_actual + 4, row.q);
          row.force_valid = (sp.status & kStatusForceValid) != 0;
          row.press_id = mp.press_id;
          row.press_state = mp.press_state;
          row.press_stop = mp.press_stop;
          row.press_target = mp.press_target;
          row.press_force = mp.press_force;
          row.press_depth = mp.press_depth;
          wrench_log.push(row);
          if (monitor && seq % 5 == 0) {
            fillHeader(mp.h, PacketType::Monitor, ++mseq, wallNs(), 0, 0, 0);
            std::copy(sp.p_actual, sp.p_actual + 3, mp.p_actual);
            std::copy(sp.q_actual, sp.q_actual + 4, mp.q_actual);
            std::copy(sp.v_actual, sp.v_actual + 3, mp.v_actual);
            std::copy(sp.f_ext, sp.f_ext + 3, mp.f_ext);
            mp.joints_valid = 1;
            mp.status = sp.status;
            monitor->send(&mp, sizeof(mp));
          }
        }
        loop.sleep();
      }
    });

    // ---- 1 kHz 控制 ----
    const Eigen::Quaterniond quat_d = Eigen::Quaterniond(T0.rotation()).normalized();  // 姿态保持启动时的值
    const Vector7d q_null = Vector7d::Map(init.q.data());
    Vector7d tau_prev = Vector7d::Map(init.tau_J_d.data());
    Eigen::Vector3d goal = T0.translation();
    bool have_goal = false, clutch = false, leader_fault = false;
    PressAssist assist(press_params, toVec3(T0.translation()));
    uint64_t cmd_rx = 0;
    double stop_force = 0;
    bool bad_data = false;

    robot.control([&](const franka::RobotState& s, franka::Duration period) -> franka::Torques {
      const double dt = std::min(period.toSec() > 0 ? period.toSec() : 1e-3, 0.005);
      const uint64_t now = monoNs();
      {
        std::unique_lock<std::mutex> lk(cmd.mtx, std::try_to_lock);
        if (lk.owns_lock()) {
          goal = cmd.target;
          have_goal = cmd.have_target;
          cmd_rx = cmd.rx_mono_ns;
          clutch = cmd.clutch;
          leader_fault = cmd.fault;
        }
      }
      const bool lost = !have_goal || ageSec(now, cmd_rx) > watchdog_s;

      const Eigen::Affine3d T(Eigen::Matrix4d::Map(s.O_T_EE.data()));
      const Eigen::Vector3d p = T.translation();
      Eigen::Quaterniond quat(T.rotation());
      const auto jac = model.zeroJacobian(franka::Frame::kEndEffector, s);
      const auto cor = model.coriolis(s);
      const Eigen::Map<const Eigen::Matrix<double, 6, 7>> J(jac.data());
      const Vector7d dq = Vector7d::Map(s.dq.data()), q = Vector7d::Map(s.q.data());
      const Eigen::Matrix<double, 6, 1> xdot = J * dq;
      const ForceReading force = readForce(s, bias, sign, sign_known);
      const Eigen::Vector3d f = force.f;

      // 逐级加力在本地完成：断联时它自己卸载、抬起，所以这时仍要跟随它的输出；关闭时断联就停在原地。
      // 它的输出还要经过工作空间盒、限速和领先距离限制
      const Vec3 want = assist.update(dt, toVec3(goal), clutch, !lost, force.valid, toVec3(p), f.z(), leader_fault);
      const Eigen::Vector3d p_d = filter.step({want.x, want.y, want.z}, p, dt, !assist.enabled() && lost);
      Eigen::Matrix<double, 6, 1> wrench;
      wrench.head<3>() = K * (p_d - p) - D * xdot.head<3>();
      if (quat_d.coeffs().dot(quat.coeffs()) < 0) quat.coeffs() = -quat.coeffs();
      const Eigen::AngleAxisd aa((quat.inverse() * quat_d).normalized());
      wrench.tail<3>() = Kr * (T.rotation() * (aa.angle() * aa.axis())) - Dr * xdot.tail<3>();
      const Eigen::Matrix<double, 6, 6> JJt = J * J.transpose() + 1e-4 * Eigen::Matrix<double, 6, 6>::Identity();
      const Eigen::Matrix<double, 6, 7> Jt_pinv = JJt.ldlt().solve(J);
      const Vector7d null = Kn * (q_null - q) - 2.0 * std::sqrt(Kn) * dq;
      Vector7d tau = J.transpose() * wrench + null - J.transpose() * (Jt_pinv * null) +
                     Vector7d::Map(cor.data());

      const bool bad = !tau.allFinite() || !p.allFinite();
      const bool overload = f.norm() > force_stop;
      if (bad) tau = Vector7d::Map(cor.data());
      tau = limitRate<7>(tau, tau_prev, 1.0);  // 每周期最多变化 1 N·m
      tau_prev = tau;

      {
        std::unique_lock<std::mutex> lk(snap.mtx, std::try_to_lock);
        if (lk.owns_lock()) {
          Eigen::Vector3d::Map(snap.p) = p;
          Eigen::Vector4d::Map(snap.q) = quat.coeffs();
          Eigen::Vector3d::Map(snap.v) = xdot.head<3>();
          Eigen::Vector3d::Map(snap.f) = f;
          std::copy(s.q.begin(), s.q.end(), snap.joints);
          std::copy(s.O_F_ext_hat_K.begin(), s.O_F_ext_hat_K.end(), snap.raw);
          snap.press = assist.report();
          snap.status = kStatusOk | (lost ? uint32_t(kStatusWatchdog) : 0u) | (filter.clipped() ? uint32_t(kStatusTargetClipped) : 0u) |
                        (force.valid ? uint32_t(kStatusForceValid) : 0u);
          snap.t_mono_ns = now;
          snap.valid = true;
        }
      }
      std::array<double, 7> out{};
      Vector7d::Map(out.data()) = tau;
      franka::Torques torques(out);
      if (!g_run || overload || bad) {
        if (overload) stop_force = f.norm();
        bad_data = bad;
        return franka::MotionFinished(torques);
      }
      return torques;
    });
    if (stop_force > 0) {
      std::fprintf(stderr, "[panda] 外力 %.1f N 超过 force_stop，已停止\n", stop_force);
      code = 5;
    } else if (bad_data) {
      std::fprintf(stderr, "[panda] 力矩或位置不是有效数字，已停止\n");
      code = 4;
    }
    std::printf("[panda] 控制结束\n");
  } catch (const franka::Exception& e) {
    std::fprintf(stderr, "[panda] libfranka 错误：%s\n[panda] 查明原因、在 Desk 里解除错误后再重新启动\n", e.what());
    code = 4;
  } catch (const std::exception& e) {
    std::fprintf(stderr, "[panda] 错误：%s\n", e.what());
    code = 4;
  }
  wrench_log.close();
  if (code != 0 && snap.valid) {  // 控制已经开始过才通知；此时收发线程都已结束
    MonitorPacket mp{};
    std::copy(snap.p, snap.p + 3, mp.p_actual);
    std::copy(snap.q, snap.q + 4, mp.q_actual);
    std::copy(snap.joints, snap.joints + 7, mp.joints);
    mp.joints_valid = 1;
    fillPress(mp, snap.press);
    try {
      sendRobotStop(monitor_ip, static_cast<uint16_t>(cfg.getInt("monitor_port", 50003)), mp);
    } catch (const std::exception& e) {
      std::fprintf(stderr, "[panda] 没能通知探索程序：%s\n", e.what());
    }
  }
  return code;
}
