#include <array>
#include <cmath>
#include <cstdio>
#include <limits>
#include <sstream>
#include <string>

#include "press_config.hpp"
#include "command.hpp"
#include "force_guard.hpp"
#include "safety.hpp"

using namespace teleop;
static int failures = 0;
#define CHECK(c) do { if (!(c)) { std::printf("FAIL %d: %s\n", __LINE__, #c); ++failures; } } while (0)

static void testCommandWatchdog() {
  constexpr uint64_t ms = 1'000'000;
  const Eigen::Vector3d start(0.45, 0, 0.3);
  CommandState cmd;
  CommandPacket packet{};
  packet.p_target[0] = 0.5;
  packet.p_target[2] = 0.3;
  auto send = [&](uint32_t seq, uint64_t time_ms, uint16_t flags) {
    packet.h.seq = seq;
    packet.h.t_send_ns = time_ms * ms;
    packet.flags = flags;
    cmd.receive(packet, time_ms * ms);
  };
  CHECK(cmd.target.lost(ms, 0.1));
  send(1, 1, 0);
  CHECK(!cmd.target.lost(100 * ms, 0.1));
  CHECK(cmd.target.lost(102 * ms, 0.1));

  // 空目标包仍要回显，但不能让限速器继续追赶之前的远目标。
  TargetFilter filter(TargetLimits{}, start);
  for (uint32_t i = 2; i <= 201; ++i) {
    send(i, i, kCmdFlagNoTarget);
    filter.step(cmd.target.position, start, 0.001, cmd.target.lost(i * ms, 0.1));
  }
  CHECK(cmd.tracker.latest() == 201);
  CHECK(cmd.t_send_ns == 201 * ms && cmd.rx_mono_ns == 201 * ms);
  CHECK(cmd.target.lost(201 * ms, 0.1));
  CHECK(cmd.target.received_ns == ms);
  CHECK(filter.current() == start);
  packet.clutch = 1;
  send(202, 202, 0);
  CHECK(cmd.target.clutch && !cmd.target.fault);
  CHECK(!cmd.target.lost(202 * ms, 0.1));
  packet.clutch = 0;
  send(203, 203, kCmdFlagFault);
  CHECK(!cmd.target.clutch && cmd.target.fault);
  CHECK(cmd.target.lost(203 * ms, 0.1));
  send(203, 204, 0);  // 重复包和乱序包不能恢复跟随
  send(202, 204, 0);
  CHECK(cmd.target.lost(204 * ms, 0.1));
  CHECK(cmd.tracker.latest() == 203);
  CHECK(cmd.rx_mono_ns == 203 * ms);

  uint32_t seq = 204;
  for (double x : {std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()}) {
    packet.p_target[0] = 0.48;
    send(seq, seq + 1, 0);
    CHECK(!cmd.target.lost((seq + 1) * ms, 0.1));
    packet.p_target[0] = x;
    send(seq + 1, seq + 2, 0);
    CHECK(cmd.target.lost((seq + 2) * ms, 0.1));
    CHECK(cmd.target.position.allFinite());
    seq += 2;
  }

  // 主端重启时先发空包，直到新会话提供有效目标才恢复。
  send(1, 1000, kCmdFlagNoTarget);
  CHECK(cmd.target.lost(1000 * ms, 0.1));
  packet.p_target[0] = 0.46;
  send(2, 1001, 0);
  CHECK(!cmd.target.lost(1001 * ms, 0.1));
  CHECK(cmd.target.position.x() == 0.46);
  send(2, 1099, 0);
  CHECK(cmd.target.lost(1102 * ms, 0.1));
}

static const double kNan = std::numeric_limits<double>::quiet_NaN();
static const double kInf = std::numeric_limits<double>::infinity();
static const double kMax = std::numeric_limits<double>::max();

static void testForceBias() {
  constexpr int n = 500;
  const Eigen::Vector3d good(1, -2, 3);
  const Eigen::Vector3d untouched(7, 7, 7);
  {
    ForceBias b(n);
    int calls = 1;
    while (b.add(good)) ++calls;
    Eigen::Vector3d mean = untouched;
    CHECK(calls == n && b.samples() == n);
    CHECK(b.finish(mean) == BiasError::None);
    CHECK((mean - good).norm() < 1e-9);
  }
  for (int count : {0, 1, n - 1}) {  // 采样不足
    ForceBias b(n);
    for (int i = 0; i < count; ++i) CHECK(b.add(good));
    Eigen::Vector3d mean = untouched;
    CHECK(b.finish(mean) == BiasError::TooFewSamples);
    CHECK(mean == untouched);
  }
  for (double x : {kNan, kInf, -kInf})
    for (int axis = 0; axis < 3; ++axis)
      for (int at : {0, n / 2, n - 1}) {  // 第一个、中间、最后一个样本
        ForceBias b(n);
        for (int i = 0; i < n; ++i) {
          Eigen::Vector3d s = good;
          if (i == at) s(axis) = x;
          b.add(s);  // 异常之后仍继续送正常样本：不能恢复成有效零偏
        }
        Eigen::Vector3d mean = untouched;
        CHECK(b.finish(mean) == BiasError::NonFiniteSample);
        CHECK(mean == untouched);
      }
  for (double x : {kMax, -kMax}) {  // 每个样本都有限，累加溢出
    ForceBias b(n);
    for (int i = 0; i < n; ++i) b.add({0, x, 0});
    Eigen::Vector3d mean = untouched;
    CHECK(b.finish(mean) == BiasError::Overflow);
    CHECK(mean == untouched);
  }
  {  // 均值各分量有限，模长溢出
    ForceBias b(n);
    for (int i = 0; i < n; ++i) b.add({1e200, 0, 0});
    Eigen::Vector3d mean = untouched;
    CHECK(b.finish(mean) == BiasError::Overflow);
  }
}

static void testForceStop() {
  const Eigen::Vector3d bias(1, 2, 3);
  const double limit = 25;  // 沿用 panda.conf 的现有值，只用于检查边界判断
  for (double sign : {1.0, -1.0}) {
    const ForceSample ok = checkForce(bias + Eigen::Vector3d(0, 0, 5), bias, sign, limit);
    CHECK(ok.reason == StopReason::None);
    CHECK(ok.force == Eigen::Vector3d(0, 0, sign * 5) && ok.norm == 5);
    // 超力边界：等于阈值不停，超过才停（和原来一致）
    CHECK(checkForce(bias + Eigen::Vector3d(0, 0, limit), bias, sign, limit).reason == StopReason::None);
    CHECK(checkForce(bias + Eigen::Vector3d(0, 0, limit + 1e-6), bias, sign, limit).reason == StopReason::Overload);
    CHECK(checkForce(bias + Eigen::Vector3d(15, 0, -20), bias, sign, limit).reason == StopReason::None);
    CHECK(checkForce(bias + Eigen::Vector3d(15, 0, -20.01), bias, sign, limit).reason == StopReason::Overload);
    for (int axis = 0; axis < 3; ++axis)
      for (double x : {kNan, kInf, -kInf}) {
        Eigen::Vector3d raw = bias;
        raw(axis) = x;
        CHECK(checkForce(raw, bias, sign, limit).reason == StopReason::BadForce);
        Eigen::Vector3d bad_bias = bias;
        bad_bias(axis) = x;
        CHECK(checkForce(bias, bad_bias, sign, limit).reason == StopReason::BadForce);
      }
    // 原始值和零偏都有限：相减溢出、模长溢出
    CHECK(checkForce({kMax, 0, 0}, {-kMax, 0, 0}, sign, limit).reason == StopReason::BadForce);
    CHECK(checkForce({1e200, 0, 0}, bias, sign, limit).reason == StopReason::BadForce);
  }
}

static void testStopLatch() {
  const uint32_t ok = kStatusOk | kStatusForceValid;
  CHECK(followerStatus(false, false, true, StopReason::None) == ok);
  CHECK(followerStatus(false, false, false, StopReason::None) == kStatusOk);
  CHECK(followerStatus(true, true, true, StopReason::None) == (ok | kStatusWatchdog | kStatusTargetClipped));
  for (bool sign_known : {false, true})
    for (StopReason r : {StopReason::BadForce, StopReason::Overload, StopReason::BadMotion})
      CHECK(!(followerStatus(false, false, sign_known, r) & ok));

  CHECK(stopExitCode(StopReason::None) == 0);
  CHECK(stopExitCode(StopReason::Overload) == 5);
  CHECK(stopExitCode(StopReason::BadForce) == 4);
  CHECK(stopExitCode(StopReason::BadMotion) == 4);

  // 异常一帧之后恢复正常，或者又出现超力：第一个原因保持不变
  const Eigen::Vector3d zero = Eigen::Vector3d::Zero();
  StopLatch latch;
  latch.trip(checkForce({0, 0, 1}, zero, 1, 25).reason);
  CHECK(!latch.stopped());
  latch.trip(checkForce({0, kNan, 0}, zero, 1, 25).reason);
  CHECK(latch.reason() == StopReason::BadForce);
  latch.trip(checkForce({0, 0, 1}, zero, 1, 25).reason);
  latch.trip(checkForce({0, 0, 30}, zero, 1, 25).reason);
  CHECK(latch.reason() == StopReason::BadForce);
  // 恢复只能靠重新启动程序
  StopLatch restarted;
  restarted.trip(checkForce({0, 0, 1}, zero, 1, 25).reason);
  CHECK(!restarted.stopped());
}

// 一份自洽的配置。数值只用来测试检查程序，不是推荐值，更不是许可值
static Config goodPress() {
  Config c;
  for (auto& kv : std::initializer_list<std::pair<const char*, const char*>>{
           {"assist", "true"}, {"assist_surface_z", "0.20"}, {"assist_contact_force", "1"}, {"assist_release_force", "0.5"},
           {"assist_force_step", "1"}, {"assist_max_depth", "8"}, {"assist_abort_force", "8"}, {"assist_load_timeout_s", "6"},
           {"assist_unload_timeout_s", "3"}, {"assist_near_speed", "5"}, {"assist_load_speed", "30"}, {"assist_load_gain", "40"},
           {"assist_max_lead_mm", "50"}, {"assist_k_hard", "3"}, {"assist_c0", "0.05"}, {"assist_depth_tol", "0.1"},
           {"assist_param_version", "abc"}, {"assist_confirmed_by", "test"}, {"wrench_sign", "-1"}})
    c.set(kv.first, kv.second);
  return c;
}
static const PandaPressLimits kLimits{0.08, 0.55, 200, 0.05, 0.10, 25, 25};

static std::string refused(const Config& c, const PandaPressLimits& l = kLimits) {
  try {
    loadPandaPress(c, l);
  } catch (const std::exception& e) {
    return e.what();
  }
  return "";
}

static void testPressConfig() {
  const PressAssistParams p = loadPandaPress(goodPress(), kLimits);
  CHECK(p.enabled && p.max_depth == 8 && p.max_speed == 0.10);
  CHECK(!loadPandaPress(Config(), kLimits).enabled);  // 没有写 assist：只能普通遥操作
  // 缺任何一项、带单位、单位写错、没有确认人：都拒绝，并指出是哪一项
  for (const char* k : {"assist_surface_z", "assist_contact_force", "assist_release_force", "assist_force_step", "assist_max_depth",
                        "assist_abort_force", "assist_load_timeout_s", "assist_unload_timeout_s", "assist_near_speed",
                        "assist_load_speed", "assist_load_gain", "assist_max_lead_mm", "assist_k_hard", "assist_c0", "assist_depth_tol"}) {
    Config c;  // 逐项去掉
    const Config good = goodPress();
    std::istringstream is(good.dump());
    std::string line;
    while (std::getline(is, line)) {
      const auto eq = line.find(" = ");
      const std::string key = line.substr(2, eq - 2);
      if (key != k) c.set(key, line.substr(eq + 3));
    }
    CHECK(refused(c).find(k) != std::string::npos);
    c.set(k, good.getString(k, "") + " mm");
    CHECK(refused(c).find(k) != std::string::npos);
    c.set(k, "");
    CHECK(refused(c).find(k) != std::string::npos);
  }
  const struct { const char *key, *value, *word; } bad[] = {
      {"assist_k_hard", "3000", "N/mm"},      {"assist_surface_z", "200", " m "},     {"assist_max_depth", "0.008", "mm"},
      {"assist_near_speed", "0.005", "mm/s"}, {"assist_c0", "50", "mm/N"},            {"assist_abort_force", "26", "force_stop"},
      {"assist_max_lead_mm", "60", "max_lead"}, {"assist_max_lead_mm", "20", "最后一级"}, {"assist_surface_z", "0.085", "工作空间盒"},
      {"assist_confirmed_by", "", "confirmed_by"}, {"assist_param_version", "", "param_version"}, {"assist_abort_force", "4", "abort_force"}};
  for (const auto& b : bad) {
    Config c = goodPress();
    c.set(b.key, b.value);
    const std::string why = refused(c);
    CHECK(why.find(b.word) != std::string::npos);
    if (why.find(b.word) == std::string::npos) std::printf("  %s = %s -> %s\n", b.key, b.value, why.c_str());
  }
  Config c = goodPress();
  PandaPressLimits slow = kLimits;
  slow.max_speed = 0.02;
  CHECK(refused(c, slow).find("max_speed") != std::string::npos);
}

// 点质量模型验证逐级加力、通信失效卸载和外力保护的优先级。
struct Arm {  // 点质量 + 阻抗，与 follower_panda 的控制律相同
  Eigen::Vector3d p{0.45, 0, 0.23}, v{0, 0, 0};
  double f = 0;
};

enum class Drop { None, Timeout, NoTarget, Fault, InvalidPosition, BadForce, Overload };

static PressReport runPress(double k, Drop drop, double* top, double* height) {
  const PressAssistParams params = loadPandaPress(goodPress(), kLimits);
  TargetLimits l;
  Arm a;
  TargetFilter filter(l, a.p);
  PressAssist assist(params, Vec3(a.p.x(), a.p.y(), a.p.z()));
  CommandState cmd;
  StopLatch stop;
  bool injected = false;
  *top = 0;
  for (int i = 0; i < 20000; ++i) {
    const uint64_t now = (i + 1) * 1'000'000ULL;
    if (drop != Drop::None && assist.report().n_levels >= 2) injected = true;
    if (!injected || drop != Drop::Timeout) {
      CommandPacket packet{};
      packet.h.seq = i + 1;
      packet.clutch = 1;
      packet.p_target[0] = 0.45;
      packet.p_target[2] = assist.report().state == PressState::WaitHand ? 0.23 : 0.17;
      if (injected && drop == Drop::Fault) packet.flags = kCmdFlagFault;
      if (injected && drop == Drop::NoTarget) packet.flags = kCmdFlagNoTarget;
      if (injected && drop == Drop::InvalidPosition) packet.p_target[0] = kNan;
      cmd.receive(packet, now);
    }
    const double fz = a.f + 1e-6 * (i % 5);
    Eigen::Vector3d raw(0, 0, fz);
    if (injected && drop == Drop::BadForce) raw.x() = kNan;
    if (injected && drop == Drop::Overload) raw.z() = kLimits.force_stop + 1;
    const auto sample = checkForce(raw, Eigen::Vector3d::Zero(), 1, kLimits.force_stop);
    const auto before = assist.report().state;
    const auto previous_stop = assist.report().stop;
    const Eigen::Vector3d held = filter.current();
    const Eigen::Vector3d measured(a.p.x(), a.p.y(), a.p.z() + 1e-7 * (i % 7));
    const bool lost = cmd.target.lost(now, 0.1);
    const Eigen::Vector3d t = stepPandaTarget(assist, filter, stop, cmd.target, lost, measured, sample, true, 1e-3);
    if (injected && (drop == Drop::Overload || drop == Drop::BadForce)) {
      CHECK(stop.reason() == (drop == Drop::Overload ? StopReason::Overload : StopReason::BadForce));
      CHECK(t == held && filter.current() == held);
      CHECK(before == PressState::Load);
      CHECK(assist.report().state == before && assist.report().stop == previous_stop);
      const auto next = checkForce(Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), 1, kLimits.force_stop);
      stepPandaTarget(assist, filter, stop, cmd.target, lost, measured, next, true, 1e-3);
      CHECK(assist.report().state == before && filter.current() == held);
      CHECK(stop.stopped());
      return assist.report();
    }
    CHECK(!stop.stopped());
    a.f = std::max(0.0, k * (params.surface_z - a.p.z()) * 1e3 - (a.p.z() < params.surface_z ? 20 * a.v.z() : 0.0));
    a.v += ((t - a.p) * 200 - a.v * 30 + Eigen::Vector3d(0, 0, a.f)) / 3.0 * 1e-3;
    a.p += a.v * 1e-3;
    *top = std::max(*top, a.f);
    if (assist.report().done_id == 1 && drop == Drop::None) break;
  }
  CHECK(drop == Drop::None || injected);
  CHECK(drop != Drop::BadForce && drop != Drop::Overload);
  *height = a.p.z() - params.surface_z;
  return assist.report();
}

static void testPressThroughTheFilter() {
  const struct { double k; PressStop stop; } cases[] = {{8, PressStop::Hard}, {1.8, PressStop::MaxForce}, {0.4, PressStop::Depth}};
  for (const auto& c : cases) {
    double top, height;
    const PressReport r = runPress(c.k, Drop::None, &top, &height);
    CHECK(r.stop == c.stop && r.done_id == 1 && top < 6.5);
    const PressLevel &x = r.levels[r.n_levels - 2], &y = r.levels[r.n_levels - 1];
    const double k = 1 / ((y.depth - x.depth) / (y.force - x.force));
    CHECK(std::fabs(k / c.k - 1) < 0.1);
    for (Drop fault : {Drop::Timeout, Drop::NoTarget, Drop::Fault, Drop::InvalidPosition}) {
      const auto d = runPress(c.k, fault, &top, &height);
      CHECK(d.stop == PressStop::CommLost && top < 6.5 && height > 0.004);
    }
    for (Drop fault : {Drop::BadForce, Drop::Overload}) runPress(c.k, fault, &top, &height);
  }
}

static void testStopJoints() {
  std::array<double, 7> q{1, 2, 3, 4, 5, 6, 7};
  MonitorPacket packet{};
  fillMonitorJoints(packet, q.data(), false);
  CHECK(!packet.joints_valid);
  fillMonitorJoints(packet, q.data(), true);
  CHECK(packet.joints_valid && packet.joints[6] == 7);
  q[4] = kNan;
  fillMonitorJoints(packet, q.data(), true);
  CHECK(!packet.joints_valid);
  for (double v : packet.joints) CHECK(v == 0);
}

int main() {
  testStopJoints();
  testPressConfig();
  testPressThroughTheFilter();
  testCommandWatchdog();
  testForceBias();
  testForceStop();
  testStopLatch();
  TargetLimits l;
  const Eigen::Vector3d p0(0.45, 0, 0.3);
  TargetFilter f(l, p0);
  // 限速：1 ms 最多走 max_speed × dt
  Eigen::Vector3d prev = p0;
  for (int i = 0; i < 2000; ++i) {
    const Eigen::Vector3d t = f.step({0.9, 0.9, -1.0}, f.current(), 1e-3, false);
    CHECK((t - prev).norm() <= l.max_speed * 1e-3 + 1e-12);
    CHECK(f.inside(t));  // 任何时候都不离开工作空间盒
    prev = t;
  }
  CHECK(f.clipped());
  // 机械臂被挡住：目标最多领先 max_lead
  f.reset(p0);
  for (int i = 0; i < 5000; ++i) f.step({0.45, 0, 0.1}, p0, 1e-3, false);
  CHECK(std::fabs((f.current() - p0).norm() - l.max_lead) < 1e-9);
  // 断联：目标不动；非有限值：目标不动
  const Eigen::Vector3d held = f.current();
  f.step({0.6, 0.2, 0.5}, p0, 1e-3, true);
  CHECK((f.current() - held).norm() < 1e-12);
  f.step({std::numeric_limits<double>::quiet_NaN(), 0, 0}, p0, 1e-3, false);
  CHECK((f.current() - held).norm() < 1e-12);
  Eigen::Matrix<double, 2, 1> w(5, -5), z(0, 0.5);
  const auto r = limitRate<2>(w, z, 1.0);
  CHECK(r(0) == 1.0 && r(1) == -0.5);
  if (!failures) std::printf("follower_panda safety: all tests passed\n");
  return failures ? 1 : 0;
}
