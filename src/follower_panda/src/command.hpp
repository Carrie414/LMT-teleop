#pragma once

#include <Eigen/Dense>

#include "force_guard.hpp"
#include "safety.hpp"
#include "teleop_common/press_assist.hpp"

#include "teleop_common/net_stats.hpp"
#include "teleop_common/protocol.hpp"
#include "teleop_common/time_utils.hpp"

namespace teleop {

struct CommandTarget {
  Eigen::Vector3d position = Eigen::Vector3d::Zero();
  uint64_t received_ns = 0;
  bool valid = false;
  bool clutch = false, fault = false;

  bool lost(uint64_t now, double watchdog_s) const {
    return !valid || ageSec(now, received_ns) > watchdog_s;
  }
};

struct CommandState {
  CommandTarget target;
  SeqTracker tracker;
  uint64_t t_send_ns = 0, rx_mono_ns = 0;

  void receive(const CommandPacket& cp, uint64_t now) {
    if (!tracker.accept(cp.h.seq, now)) return;
    // RTT 回显所有已接受的包，控制看门狗只使用有效目标的接收时间。
    t_send_ns = cp.h.t_send_ns;
    rx_mono_ns = now;
    const Eigen::Vector3d p(cp.p_target[0], cp.p_target[1], cp.p_target[2]);
    target.clutch = cp.clutch != 0;
    target.fault = (cp.flags & kCmdFlagFault) != 0;
    target.valid = !(cp.flags & kCmdFlagNoTarget) && !target.fault && p.allFinite();
    if (target.valid) {
      target.position = p;
      target.received_ns = now;
    }
  }
};

// 保护停止优先于按压状态机。通信失效时仍允许从端完成正在进行的卸载。
inline Eigen::Vector3d stepPandaTarget(PressAssist& assist, TargetFilter& filter, StopLatch& stop,
                                      const CommandTarget& goal, bool lost, const Eigen::Vector3d& p,
                                      const ForceSample& ext, bool sign_known, double dt) {
  stop.trip(ext.reason);
  if (!p.allFinite()) stop.trip(StopReason::BadMotion);
  if (stop.stopped()) return filter.current();

  const Vec3 want = assist.update(dt, {goal.position.x(), goal.position.y(), goal.position.z()},
                                  goal.clutch, !lost, sign_known, {p.x(), p.y(), p.z()}, ext.force.z(), goal.fault);
  return filter.step({want.x, want.y, want.z}, p, dt, !assist.enabled() && lost);
}

}  // namespace teleop
