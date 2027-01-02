// teleop_common/log_rows.hpp —— 两端共用的 CSV 行格式（tools/analysis 的 Python 脚本按这些列名读）
#pragma once

#include <cstdint>
#include <ostream>

#include "teleop_common/protocol.hpp"

namespace teleop {

// 网络日志：每收到一个包记一行（Leader 记状态包，Follower 记命令包）
struct NetLogRow {
  uint64_t t_rx_ns;        // 本端收到时刻（本端 CLOCK_REALTIME）
  uint32_t seq;            // 对端序号
  uint64_t t_send_ns;      // 对端发送时刻（对端时钟）
  uint32_t echo_seq;       // 对端回显的本端序号
  uint64_t echo_t_ns;      // 对端回显的本端发送时刻（本端时钟）
  uint32_t echo_delay_us;  // 对端停留时间
  int64_t rtt_ns;          // 纯网络往返 = t_rx - echo_t - echo_delay；无效为 -1
  uint8_t accepted;        // 1 = 新包被使用；0 = 乱序/重复被丢弃
  uint16_t bytes;

  static const char* header() {
    return "t_rx_ns,seq,t_send_ns,echo_seq,echo_t_ns,echo_delay_us,rtt_ns,accepted,bytes";
  }
  void write(std::ostream& os) const {
    os << t_rx_ns << ',' << seq << ',' << t_send_ns << ',' << echo_seq << ',' << echo_t_ns << ','
       << echo_delay_us << ',' << rtt_ns << ',' << int(accepted) << ',' << bytes;
  }

  static NetLogRow make(uint64_t t_rx_ns, const PacketHeader& h, bool accepted, size_t bytes) {
    NetLogRow r{};
    r.t_rx_ns = t_rx_ns;
    r.seq = h.seq;
    r.t_send_ns = h.t_send_ns;
    r.echo_seq = h.echo_seq;
    r.echo_t_ns = h.echo_t_ns;
    r.echo_delay_us = h.echo_delay_us;
    r.rtt_ns = rttNs(t_rx_ns, h);
    r.accepted = accepted ? 1 : 0;
    r.bytes = static_cast<uint16_t>(bytes);
    return r;
  }

  static int64_t rttNs(uint64_t t_rx_ns, const PacketHeader& h) {
    if (h.echo_t_ns == 0) return -1;
    int64_t rtt = static_cast<int64_t>(t_rx_ns) - static_cast<int64_t>(h.echo_t_ns) -
                  static_cast<int64_t>(h.echo_delay_us) * 1000;
    return rtt >= 0 ? rtt : -1;
  }
};

// Follower 侧跟踪日志（桥接节点和 mock follower 共用）：每个发送周期一行，同一时钟下对齐目标与实际
struct FollowerLogRow {
  uint64_t t_ns;         // 本端 CLOCK_REALTIME
  uint32_t cmd_seq;      // 当前使用的命令包序号
  uint8_t clutch;
  double p_target[3];    // 收到的目标（未裁剪）
  double p_actual[3];
  double v_actual[3];
  double f_ext[3];
  uint32_t status;

  static const char* header() {
    return "t_ns,cmd_seq,clutch,pt_x,pt_y,pt_z,pa_x,pa_y,pa_z,va_x,va_y,va_z,f_x,f_y,f_z,status";
  }
  void write(std::ostream& os) const {
    os << t_ns << ',' << cmd_seq << ',' << int(clutch);
    for (double d : p_target) os << ',' << d;
    for (double d : p_actual) os << ',' << d;
    for (double d : v_actual) os << ',' << d;
    for (double d : f_ext) os << ',' << d;
    os << ',' << status;
  }
};

// 真机外力记录：原始估计值、零偏、符号、法向投影和按压状态，用来事后核对坐标、符号和零点。
// 来源是 Panda 关节力矩传感器加模型估算的外力（O_F_ext_hat_K），不是末端压力阵列
struct WrenchLogRow {
  uint64_t t_mono_ns;
  double raw[6];     // O_F_ext_hat_K，基座系 (N, N·m)
  double bias[3];    // 启动时静止取的零偏 (N)
  double f[3];       // sign × (raw − bias)
  double f_normal;   // 沿板面法向（基座 z）的分量
  double p[3], q[4]; // 末端位姿，四元数为 (x, y, z, w)
  uint8_t force_valid;
  uint32_t press_id;
  uint8_t press_state, press_stop;
  double press_target, press_force, press_depth;  // N, N, mm

  static const char* header() {
    return "t_mono_ns,raw_fx,raw_fy,raw_fz,raw_tx,raw_ty,raw_tz,bias_x,bias_y,bias_z,f_x,f_y,f_z,f_normal,"
           "p_x,p_y,p_z,q_x,q_y,q_z,q_w,force_valid,press_id,press_state,press_stop,press_target,press_force,press_depth";
  }
  void write(std::ostream& os) const {
    os << t_mono_ns;
    for (double d : raw) os << ',' << d;
    for (double d : bias) os << ',' << d;
    for (double d : f) os << ',' << d;
    os << ',' << f_normal;
    for (double d : p) os << ',' << d;
    for (double d : q) os << ',' << d;
    os << ',' << int(force_valid) << ',' << press_id << ',' << int(press_state) << ',' << int(press_stop) << ','
       << press_target << ',' << press_force << ',' << press_depth;
  }
};

}  // namespace teleop
