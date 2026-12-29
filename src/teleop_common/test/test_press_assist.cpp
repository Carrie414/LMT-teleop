// 逐级加力模块的单元测试：一维从端（质点 + 阻抗）压线性或“上软下硬”的板
#include <cmath>
#include <cstdio>
#include <functional>
#include <random>

#include "teleop_common/press_assist.hpp"

using namespace teleop;

static int failures = 0;
#define CHECK(cond, ...)                                           \
  do {                                                             \
    if (!(cond)) {                                                 \
      std::printf("FAIL %d: %s  ", __LINE__, #cond);               \
      std::printf(__VA_ARGS__);                                    \
      std::printf("\n");                                           \
      ++failures;                                                  \
    }                                                              \
  } while (0)

struct Plant {
  double k_top = 8, cover = 0, k_low = 8;  // N/mm；压过 cover mm 之后变成 k_low
  double K = 200, D = 30, m = 3;           // 真机参数
  double noise_f = 0.1, noise_z = 0.05e-3, bias = 0.3, c0 = 0.05;  // c0: mm/N
};

struct Result {
  PressReport r;
  double max_force = 0, max_xy = 0, t = 0, max_jump = 0;
  bool reached_wait = false;
};

using Hand = std::function<void(double t, const PressReport&, Vec3& cmd, bool& engaged, bool& fresh, bool& valid)>;

static Result run(const Plant& q, PressAssistParams a, const Hand& hand, unsigned seed = 1, double t_end = 20) {
  a.enabled = true;
  a.surface_z = 0.4;
  std::mt19937 gen(seed);
  std::normal_distribution<double> n(0, 1);
  const double dt = 0.001;
  Vec3 p(0.5, 0, 0.42), v, cmd = p;
  PressAssist s(a, p);
  Result out;
  Vec3 last = p;
  double contact_xy = -1;
  for (double t = 0; t < t_end; t += dt) {
    const double d = (0.4 - p.z) * 1e3;
    double f = d <= 0 ? 0 : (d < q.cover ? q.k_top * d : q.k_top * q.cover + q.k_low * (d - q.cover));
    if (d > 0) f = std::max(0.0, f - 20 * v.z);
    bool engaged = true, fresh = true, valid = true;
    hand(t, s.report(), cmd, engaged, fresh, valid);
    const Vec3 meas(p.x, p.y, p.z - f * q.c0 * 1e-3 + q.noise_z * n(gen));  // 位姿读数含系统变形
    const Vec3 tgt = s.update(dt, cmd, engaged, fresh, valid, meas, f + q.bias + q.noise_f * n(gen));
    out.max_jump = std::max(out.max_jump, (tgt - last).norm());
    last = tgt;
    const Vec3 acc = ((tgt - p) * q.K - v * q.D + Vec3(0, 0, f)) / q.m;
    v += acc * dt;
    p += v * dt;
    out.max_force = std::max(out.max_force, f);
    if (s.pressing()) {
      if (contact_xy < 0) contact_xy = tgt.x;
      out.max_xy = std::max(out.max_xy, std::fabs(tgt.x - contact_xy));
    }
    out.t = t;
    if (s.report().done_id == 1) {
      out.reached_wait = true;
      break;
    }
  }
  out.r = s.report();
  return out;
}

// 默认的手：1 s 后往下推，而且一直往下推（最深到板面以下 80 mm），同时横向漂移
static const Hand pushy = [](double t, const PressReport&, Vec3& cmd, bool&, bool&, bool&) {
  if (t > 1) cmd.z = std::max(0.32, cmd.z - 0.05 * 0.001);
  if (t > 2) cmd.x = 0.5 + 0.01 * std::sin(t);
};

static double lastK(const PressReport& r, double c0) {
  const PressLevel &a = r.levels[r.n_levels - 3 < 0 ? 0 : r.n_levels - 3], &b = r.levels[r.n_levels - 1];
  const double df = b.force - a.force;
  return df / std::max(1e-6, b.depth - a.depth - c0 * df);
}

static void testClassification() {
  struct Gain { double K, D; const char* name; } gains[] = {{200, 30, "真机"}, {300, 50, "Gazebo"}, {800, 98, "模拟板默认"}};
  struct Case { double top, cover, low; PressStop stop; const char* name; } cases[] = {
      {8, 0, 8, PressStop::Hard, "硬 8"},        {3.7, 0, 3.7, PressStop::Hard, "较软的硬格 3.7"},
      {30, 0, 30, PressStop::Hard, "极硬 30"},   {0.4, 99, 8, PressStop::Depth, "软 0.4"},
      {0.8, 99, 8, PressStop::MaxForce, "软 0.8"}, {0.4, 4, 8, PressStop::Hard, "海绵压 4 mm 碰硬块"},
      {1.8, 99, 8, PressStop::MaxForce, "中间 1.8"}};
  for (const auto& g : gains)
    for (const auto& c : cases) {
      double lo = 1e9, hi = 0, tmax = 0, fmax = 0;
      int bounce = 0;
      for (unsigned seed = 1; seed <= 30; ++seed) {
        Plant q;
        q.k_top = c.top; q.cover = c.cover; q.k_low = c.low; q.K = g.K; q.D = g.D;
        PressAssistParams a;
        a.c0 = 0.05;
        const Result o = run(q, a, pushy, seed);
        CHECK(o.reached_wait && o.r.stop == c.stop, "%s %s seed=%u stop=%d n=%d t=%.1f", g.name, c.name, seed,
              int(o.r.stop), o.r.n_levels, o.t);
        CHECK(o.max_force < 6.5, "%s %s 最大力 %.2f", g.name, c.name, o.max_force);
        CHECK(o.max_xy < 1e-9, "加载时水平移动 %.4f", o.max_xy);
        if (o.r.n_levels >= 2) {
          const double k = lastK(o.r, 0.05);
          lo = std::min(lo, k);
          hi = std::max(hi, k);
        }
        tmax = std::max(tmax, o.t);
        fmax = std::max(fmax, o.max_force);
        bounce += o.r.bounces;
      }
      std::printf("%-10s %-22s k %.2f–%.2f  最大力 %.1f N  30 次共弹跳 %d 下  最长 %.1f s\n", g.name, c.name, lo, hi, fmax,
                  bounce, tmax);
    }
}

static void testInterruptions() {
  Plant q;
  PressAssistParams a;
  auto during = [](PressState s, std::function<void(double, Vec3&, bool&, bool&, bool&)> act) {
    return [=](double t, const PressReport& r, Vec3& cmd, bool& e, bool& f, bool& v) {
      static double low;
      if (r.state == s || (r.press_id == 1 && r.state > s)) act(low, cmd, e, f, v);
      else { pushy(t, r, cmd, e, f, v); low = cmd.z; }
    };
  };
  Result o = run(q, a, during(PressState::Load, [](double low, Vec3& c, bool&, bool&, bool&) { c.z = low + 0.012; }));
  CHECK(o.r.stop == PressStop::OperatorLift && o.reached_wait, "抬手 stop=%d", int(o.r.stop));
  o = run(q, a, during(PressState::Load, [](double, Vec3&, bool& e, bool&, bool&) { e = false; }));
  CHECK(o.r.stop == PressStop::OperatorLift && o.reached_wait, "松离合 stop=%d", int(o.r.stop));
  o = run(q, a, during(PressState::Load, [](double, Vec3&, bool&, bool& f, bool&) { f = false; }));
  CHECK(o.r.stop == PressStop::CommLost && o.reached_wait, "断流 stop=%d", int(o.r.stop));
  o = run(q, a, during(PressState::Load, [](double, Vec3&, bool&, bool&, bool& v) { v = false; }));
  CHECK(o.r.stop == PressStop::ForceInvalid && o.reached_wait, "力失效 stop=%d", int(o.r.stop));
  // 小幅上抬不算抬手
  o = run(q, a, during(PressState::Load, [](double low, Vec3& c, bool&, bool&, bool&) { c.z = low + 0.006; }));
  CHECK(o.r.stop == PressStop::Hard, "小幅上抬 stop=%d", int(o.r.stop));
  // 从一开始就没有力：不允许碰到板
  o = run(q, a, [](double t, const PressReport& r, Vec3& c, bool& e, bool& f, bool& v) { pushy(t, r, c, e, f, v); v = false; }, 1, 5);
  CHECK(o.r.press_id == 0 && o.max_force == 0, "没有力信号时仍接触 %.2f", o.max_force);
}

static void testAbortAndUnsettled() {
  // 加载中外力突然变大（例如压到异物）：保护中止
  PressAssistParams a;
  a.enabled = true;
  a.surface_z = 0.4;
  PressAssist s(a, Vec3(0.5, 0, 0.41));
  const Vec3 cmd(0.5, 0, 0.30);
  Vec3 p(0.5, 0, 0.3995);
  for (int i = 0; i < 5000 && s.report().state != PressState::Load; ++i) s.update(0.001, cmd, true, true, true, p, 1.1);
  CHECK(s.report().state == PressState::Load, "没有进入加载");
  for (int i = 0; i < 100; ++i) s.update(0.001, cmd, true, true, true, p, 12.0);
  CHECK(s.report().stop == PressStop::ForceAbort, "stop=%d", int(s.report().stop));

  // 一直弹跳：重试一次后判为不稳定，不会无限试
  PressAssist u(a, Vec3(0.5, 0, 0.41));
  for (int i = 0; i < 20000 && u.report().done_id == 0; ++i) {
    const bool touch = (i / 40) % 2 == 0;
    const Vec3 out = u.update(0.001, cmd, true, true, true, p, touch ? 1.5 : 0.0);
    p.z = out.z > 0.4 ? out.z : 0.3995;
  }
  CHECK(u.report().stop == PressStop::Unsettled && u.report().retried && u.report().done_id == 1, "stop=%d",
        int(u.report().stop));
}

static void testWaitHandAndRepeat() {
  // 测完后手还压着：停在抬起高度等手；手抬起后才恢复跟随，再按能得到第二次结果
  PressAssistParams a;
  a.enabled = true;
  a.surface_z = 0.4;
  Vec3 p(0.5, 0, 0.42), v, cmd = p, last = p;
  PressAssist s(a, p);
  double jump = 0, min_wait = 1;
  double t_wait = 0;
  for (double t = 0; t < 30 && s.report().done_id < 2; t += 0.001) {
    const double f = p.z < 0.4 ? std::max(0.0, 8000 * (0.4 - p.z) - 20 * v.z) : 0;
    const auto st = s.report().state;
    if (st == PressState::WaitHand) {
      t_wait += 0.001;
      min_wait = std::min(min_wait, p.z);
      if (t_wait > 1) cmd.z += 0.1 * 0.001;  // 压着等 1 s 再抬手
    } else if (t > 0.5) {
      cmd.z = std::max(0.36, cmd.z - 0.05 * 0.001);
      t_wait = 0;
    }
    const Vec3 tgt = s.update(0.001, cmd, true, true, true, p, f);
    jump = std::max(jump, (tgt - last).norm());
    last = tgt;
    v += ((tgt - p) * 200 - v * 30 + Vec3(0, 0, f)) / 3 * 0.001;
    p += v * 0.001;
  }
  CHECK(s.report().done_id == 2 && s.report().stop == PressStop::Hard, "done=%u", s.report().done_id);
  CHECK(jump <= 0.5 * 0.001 + 1e-9, "目标单步跳变 %.5f m", jump);
  CHECK(min_wait > 0.404, "等手时高度 %.4f", min_wait);
}

static void testDisabledAndParams() {
  PressAssistParams a;
  PressAssist s(a, Vec3());
  const Vec3 c(0.1, 0.2, 0.3);
  CHECK((s.update(0.001, c, true, true, true, Vec3(), 99) - c).norm() == 0, "关闭时应直接透传");
  bool threw = false;
  try { a.abort_force = 4; a.validate(); } catch (const std::exception&) { threw = true; }
  CHECK(threw, "abort_force 低于最后一级应报错");
}

int main() {
  testClassification();
  testInterruptions();
  testAbortAndUnsettled();
  testWaitHandAndRepeat();
  testDisabledAndParams();
  std::printf(failures ? "%d 项失败\n" : "press_assist 全部通过\n", failures);
  return failures ? 1 : 0;
}
