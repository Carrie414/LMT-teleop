// teleop_common/protocol.hpp
// Leader <-> Follower UDP 协议（Leader、桥接节点、mock follower、将来的 libfranka Follower 共用）
//
// 约定：
//   * 固定长度二进制结构体，#pragma pack(4)，小端（x86 / ARM 树莓派都是小端）
//   * Leader -> Follower 命令包 CommandPacket，默认端口 50001
//   * Follower -> Leader 状态包 StatePacket，默认端口 50002
//   * 时间戳 t_send_ns：发送方的 CLOCK_REALTIME（ns）。往返时延只用 Leader 自己的时钟算：
//       RTT = t_rx(leader) - echo_t_ns - echo_delay_us*1000
//     echo_delay_us 是对端从“收到被回显的包”到“发出这个包”之间的停留时间，扣掉后就是纯网络往返。
#pragma once

#include <cstdint>
#include <cstddef>
#include <cstring>
#include <type_traits>

namespace teleop {

constexpr uint32_t kMagic = 0x4C4D5431;  // "LMT1"
constexpr uint16_t kProtocolVersion = 2;  // 2：监视包加入逐级加力的过程和结果（2026-12-30）

enum class PacketType : uint8_t { Command = 1, State = 2, Monitor = 3 };

enum class Mode : uint8_t { PP = 0, PF = 1 };

// StatePacket::status 标志位
enum StatusBits : uint32_t {
  kStatusOk = 1u << 0,             // Follower 正常运行
  kStatusWatchdog = 1u << 1,       // Follower 侧命令看门狗触发（保持最后目标）
  kStatusTargetClipped = 1u << 2,  // 目标被裁剪到工作空间盒
  kStatusRateLimited = 1u << 3,    // 目标被限速
  kStatusNoRobotState = 1u << 4,   // 桥接节点还没收到机器人状态
  kStatusSimulated = 1u << 5,      // 来自 mock follower（非 Gazebo / 真机）
  kStatusForceValid = 1u << 6,     // f_ext 是新鲜、有限的外力值（P-F 的前提；不置位时 Leader 不用 f_ext）
};

// CommandPacket::flags 标志位
enum CommandFlags : uint16_t {
  kCmdFlagNoTarget = 1u << 0,  // 目标无效（Leader 还在等第一个状态包）：Follower 只回状态、不更新目标
  kCmdFlagFault = 1u << 1,     // Leader 因断流、力源失效、卡顿或设备故障而松开离合，不是操作者松手
};

// 按 4 字节对齐：字段偏移和总长度与 pack(1) 完全相同（下面有 static_assert），线上格式不变；
// 但保证 double 至少 4 字节对齐，32 位 ARM（部分树莓派系统）读写时不会触发对齐错误。
#pragma pack(push, 4)

struct PacketHeader {
  uint32_t magic;        // kMagic
  uint16_t version;      // kProtocolVersion
  uint8_t type;          // PacketType
  uint8_t reserved;
  uint32_t seq;          // 每包 +1
  uint64_t t_send_ns;    // 发送时间戳（发送方 CLOCK_REALTIME）
  uint32_t echo_seq;     // 最近收到的对端包序号
  uint64_t echo_t_ns;    // 该对端包的 t_send_ns（原样回显）
  uint32_t echo_delay_us;// 本端从收到该对端包到发出本包的停留时间
};

struct CommandPacket {
  PacketHeader h;
  uint8_t mode;          // Mode：0 = P-P，1 = P-F
  uint8_t clutch;        // 1 = 离合接合（跟随），0 = 松开
  uint16_t flags;        // CommandFlags
  double p_target[3];    // 机器人基座系末端目标位置 (m)
  double q_target[4];    // 末端目标姿态四元数 (x, y, z, w)
  double v_target[3];    // 目标速度 (m/s)，为阻尼 / TDPA 预留
};

struct StatePacket {
  PacketHeader h;
  double p_actual[3];    // 末端实际位置 (m)
  double q_actual[4];    // 末端实际姿态 (x, y, z, w)
  double v_actual[3];    // 末端实际线速度 (m/s)
  double f_ext[3];       // 环境作用在末端上的力 (N，基座系)；仅 kStatusForceValid 置位时有效
  uint32_t status;       // StatusBits
};

// 从端 -> 显示 / 探索程序（默认端口 50003，200 Hz）。只供观察，不参与控制闭环。
// mock_follower 和真机 follower_panda 都发它，udp_monitor 节点把它转成 ROS 2 话题，
// 所以从端本身不需要 ROS，也不要求和 ROS 2 Jazzy 在同一个系统里。
struct MonitorPacket {
  PacketHeader h;
  double p_actual[3];
  double q_actual[4];
  double v_actual[3];
  double f_ext[3];       // 约定同 StatePacket
  double joints[7];      // 关节角 (rad)，joints_valid = 1 时有效
  uint32_t joints_valid;
  uint32_t status;       // StatusBits
  // 逐级加力（press_assist.hpp）。press_id 一直为 0 表示从端没有启用这个模块
  uint32_t press_id;      // 第几次接触
  uint32_t press_done_id; // == press_id 时，这次按压已结束并抬起，下面的结果有效
  uint8_t press_state;    // PressState
  uint8_t press_stop;     // PressStop
  uint8_t press_levels;   // 已测完的级数
  uint8_t press_bounces;  // 弹跳次数（超过 255 记 255）
  float press_target;     // 当前一级的目标力 (N)
  float press_force;      // 扣除零点后的法向力 (N)
  float press_depth;      // 从零点起的压入 (mm)
  float press_peak;       // 最大力 (N)
  float press_end_force;  // 停止时的力 (N) 和深度 (mm)
  float press_end_depth;
  float press_level_force[5];  // 每级的平均力 (N) 和深度 (mm)，第 0 级是零点
  float press_level_depth[5];
};

#pragma pack(pop)

static_assert(sizeof(PacketHeader) == 36, "PacketHeader size changed: bump kProtocolVersion");
static_assert(sizeof(CommandPacket) == 36 + 4 + 80, "CommandPacket size changed: bump kProtocolVersion");
static_assert(sizeof(MonitorPacket) == 36 + 104 + 56 + 8 + 76, "MonitorPacket size changed: bump kProtocolVersion");
static_assert(sizeof(StatePacket) == 36 + 104 + 4, "StatePacket size changed: bump kProtocolVersion");
static_assert(offsetof(PacketHeader, t_send_ns) == 12 && offsetof(PacketHeader, echo_t_ns) == 24,
              "PacketHeader layout changed");
static_assert(offsetof(CommandPacket, p_target) == 40 && offsetof(CommandPacket, v_target) == 96 &&
                  offsetof(StatePacket, p_actual) == 36 && offsetof(StatePacket, f_ext) == 116,
              "packet layout changed");
static_assert(std::is_trivially_copyable<CommandPacket>::value, "must be POD");
static_assert(std::is_trivially_copyable<StatePacket>::value, "must be POD");

#if defined(__BYTE_ORDER__) && (__BYTE_ORDER__ != __ORDER_LITTLE_ENDIAN__)
#error "teleop protocol assumes a little-endian host"
#endif

inline void fillHeader(PacketHeader& h, PacketType type, uint32_t seq, uint64_t t_send_ns,
                       uint32_t echo_seq, uint64_t echo_t_ns, uint32_t echo_delay_us) {
  h.magic = kMagic;
  h.version = kProtocolVersion;
  h.type = static_cast<uint8_t>(type);
  h.reserved = 0;
  h.seq = seq;
  h.t_send_ns = t_send_ns;
  h.echo_seq = echo_seq;
  h.echo_t_ns = echo_t_ns;
  h.echo_delay_us = echo_delay_us;
}

// 校验并拷出一个包；长度、magic、版本、类型任一不符都返回 false
template <typename P>
inline bool parsePacket(const void* buf, size_t len, PacketType expected, P& out) {
  if (len != sizeof(P)) return false;
  std::memcpy(&out, buf, sizeof(P));
  return out.h.magic == kMagic && out.h.version == kProtocolVersion &&
         out.h.type == static_cast<uint8_t>(expected);
}

}  // namespace teleop
