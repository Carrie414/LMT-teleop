// 逐级加力模块的单元测试：一维从端（质点 + 阻抗）压线性或“上软下硬”的板
#include <cmath>
#include <cstdio>
#include <fstream>
#include <functional>
#include <random>
#include <sstream>
#include <string>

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

// 真实读数总有微小变化；这里给不带噪声的测试加上，避免被当成读数卡死
struct Assist : PressAssist {
  using PressAssist::PressAssist;
  long n = 0;
  Vec3 update(double dt, const Vec3& cmd, bool engaged, bool fresh, bool valid, Vec3 p, double f, bool fault = false) {
    const double e = 1e-9 * (++n % 2);
    p.z += e;
    return PressAssist::update(dt, cmd, engaged, fresh, valid, p, f + e, fault);
  }
};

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
  Assist s(a, p);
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
  Assist s(a, Vec3(0.5, 0, 0.41));
  const Vec3 cmd(0.5, 0, 0.30);
  Vec3 p(0.5, 0, 0.3995);
  for (int i = 0; i < 5000 && s.report().state != PressState::Load; ++i) s.update(0.001, cmd, true, true, true, p, 1.1);
  CHECK(s.report().state == PressState::Load, "没有进入加载");
  for (int i = 0; i < 100; ++i) s.update(0.001, cmd, true, true, true, p, 12.0);
  CHECK(s.report().stop == PressStop::ForceAbort, "stop=%d", int(s.report().stop));

  // 一直弹跳：重试一次后判为不稳定，不会无限试
  Assist u(a, Vec3(0.5, 0, 0.41));
  for (int i = 0; i < 20000 && u.report().done_id == 0; ++i) {
    const bool touch = (i / 40) % 2 == 0;
    const Vec3 out = u.update(0.001, cmd, true, true, true, p, touch && p.z < 0.4 ? 1.5 : 0.0);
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
  Assist s(a, p);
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
  Assist s(a, Vec3());
  const Vec3 c(0.1, 0.2, 0.3);
  CHECK((s.update(0.001, c, true, true, true, Vec3(), 99) - c).norm() == 0, "关闭时应直接透传");
  bool threw = false;
  try { a.abort_force = 4; a.validate(); } catch (const std::exception&) { threw = true; }
  CHECK(threw, "abort_force 低于最后一级应报错");
  threw = false;
  Config cfg;
  try { PressAssistParams::requireRealParams(cfg); } catch (const std::exception&) { threw = true; }
  CHECK(threw, "真机没有逐项写明参数时应拒绝");
}

// 与 Python 共用的判定用例
static void testSharedCases() {
  std::ifstream f(PRESS_CASES);
  CHECK(f.good(), "打不开 %s", PRESS_CASES);
  const char* names[] = {"none", "hard", "depth_reversed", "over_corrected", "bad_data"};
  const PressStop stops[] = {PressStop::None, PressStop::Hard, PressStop::DepthReversed, PressStop::OverCorrected,
                             PressStop::BadData};
  std::string line;
  int count = 0;
  while (std::getline(f, line)) {
    if (line.empty() || line[0] == '#') continue;
    std::stringstream row(line);
    std::string name, c0, want, material, points, pt;
    std::getline(row, name, ',');
    std::getline(row, c0, ',');
    std::getline(row, want, ',');
    std::getline(row, material, ',');  // 类别由探索程序判断，这里只检查两者不矛盾
    std::getline(row, points);
    PressLevel l[kPressLevels];
    int n = 0;
    std::stringstream ps(points);
    while (ps >> pt && n < kPressLevels) {
      const size_t colon = pt.find(':');
      l[n++] = {std::stod(pt.substr(0, colon)), std::stod(pt.substr(colon + 1))};
    }
    const PressStop got = checkLevels(l, n, std::stod(c0), 3.0, 0.1);
    int k = 0;
    while (k < 5 && want != names[k]) ++k;
    CHECK(k < 5 && got == stops[k], "%s：预期 %s，得到 %d", name.c_str(), want.c_str(), int(got));
    CHECK((want == "hard") == (material == "hard") || material == "invalid", "%s：停止和类别矛盾", name.c_str());
    ++count;
  }
  CHECK(count >= 20, "只读到 %d 条用例", count);
}

// 中等材料：压到最后一级为止，不提前停，也不比别的材料多加力
static void testMediumUsesTheSameLoad() {
  for (double k : {1.3, 1.5, 2.1, 2.5}) {
    Plant q;
    q.k_top = q.k_low = k;
    Result o = run(q, PressAssistParams{}, pushy);
    CHECK(o.r.stop == PressStop::MaxForce && o.r.n_levels == kPressLevels && o.reached_wait && o.max_force < 6.5,
          "中等 k=%.1f stop=%d 级数 %d 力 %.1f", k, int(o.r.stop), o.r.n_levels, o.max_force);
  }
}

// 测量异常时要停止加力并抬起，不能报成硬
static void testBadMeasurement() {
  for (double k : {8.0, 0.4}) {
    Plant q;
    q.k_top = q.k_low = k;
    PressAssistParams a;
    q.c0 = -(1 / k + 1.0);  // 读到的位移与实际相反
    Result o = run(q, a, pushy);
    CHECK(o.r.stop == PressStop::DepthReversed && o.reached_wait && o.max_force < 6.5, "反向 k=%.1f stop=%d 力 %.1f", k,
          int(o.r.stop), o.max_force);
  }
  Plant q;
  PressAssistParams a;
  a.c0 = 0.6;
  Result o = run(q, a, pushy);
  CHECK(o.r.stop == PressStop::OverCorrected && o.reached_wait, "c0 偏大 stop=%d", int(o.r.stop));

  // 加载中位置变成无效数字：停下；目标保持有效；恢复后抬起
  a = PressAssistParams();
  a.enabled = true;
  a.surface_z = 0.4;
  Assist s(a, Vec3(0.5, 0, 0.41));
  const Vec3 cmd(0.5, 0, 0.30);
  const Vec3 p(0.5, 0, 0.3995), bad(0.5, 0, std::nan(""));
  for (int i = 0; i < 5000 && s.report().state != PressState::Load; ++i) s.update(0.001, cmd, true, true, true, p, 1.1);
  bool finite = true;
  for (int i = 0; i < 1000; ++i) finite = s.update(0.001, cmd, true, true, true, bad, 1.1).finite() && finite;
  CHECK(finite && s.report().stop == PressStop::BadData && s.report().done_id == 0, "stop=%d", int(s.report().stop));
  Vec3 up = p;
  for (int i = 0; i < 1000; ++i) up = s.update(0.001, cmd, true, true, true, up, 0.0);
  CHECK(s.report().done_id == 1, "位置恢复后没有结束");
  // 一开始位置就无效：不下压
  Assist w(a, Vec3(0.5, 0, 0.45));
  Vec3 out;
  for (int i = 0; i < 5000; ++i) out = w.update(0.001, cmd, true, true, true, bad, 0.0);
  CHECK(out.finite() && out.z > a.surface_z && w.report().press_id == 0, "位置无效时仍下压到 %.4f", out.z);
}

// 中止之后要确认恢复正常才允许再按
static void testRecovery() {
  enum Kind { Spike, NoForce, NoComm, Declutch };
  for (Kind kind : {Spike, NoForce, NoComm, Declutch}) {
    PressAssistParams a;
    a.enabled = true;
    a.surface_z = 0.4;
    Vec3 p(0.5, 0, 0.42), v, cmd = p;
    Assist s(a, p);
    double t_fault = -1, t_clear = -1, t_free = -1, z_low = 1;
    for (double t = 0; t < 30 && s.report().done_id < 2; t += 0.001) {
      const auto st = s.report().state;
      if (t_fault < 0 && st == PressState::Load && s.report().n_levels > 0) t_fault = t;
      const bool bad = t_fault >= 0 && t < t_fault + 3;
      if (t_fault >= 0 && !bad && t_clear < 0) t_clear = t;
      if (bad) z_low = t > t_fault + 1 ? std::min(z_low, p.z) : z_low;
      if (t_clear >= 0 && t_free < 0 && st == PressState::Free) t_free = t;
      if (st == PressState::Unload || st == PressState::WaitHand) cmd.z = std::min(0.42, cmd.z + 0.0001);
      else cmd.z = std::max(0.36, cmd.z - 0.00005);
      const double f = p.z < 0.4 ? std::max(0.0, 8000 * (0.4 - p.z) - 20 * v.z) : 0;
      const Vec3 tgt = s.update(0.001, cmd, !(bad && kind == Declutch), !(bad && kind == NoComm),
                                !(bad && kind == NoForce), p, f + (bad && kind == Spike ? 12 : 0));
      v += ((tgt - p) * 200 - v * 30 + Vec3(0, 0, f)) / 3 * 0.001;
      p += v * 0.001;
      if (bad) CHECK(s.report().press_id == 1, "故障期间又按了一次 kind=%d", kind);
    }
    CHECK(z_low > 0.404, "故障期间没有停在抬起高度 kind=%d z=%.4f", kind, z_low);
    if (kind != Declutch) CHECK(t_free - t_clear >= 0.49, "恢复后只等了 %.2f s kind=%d", t_free - t_clear, kind);
    CHECK(s.report().done_id == 2 && s.report().stop == PressStop::Hard, "恢复后不能正常按压 kind=%d", kind);
  }
}

// ---- 停止逻辑的边界情况：直接给定位置和力，逐个条件检查 ----
struct Bench {
  Assist s;
  Vec3 cmd{0.5, 0, 0.30}, p{0.5, 0, 0.3995}, out;
  double t = 0;
  void track() { p.z += std::max(-0.001, std::min(0.001, std::max(0.3995, out.z) - p.z)); }  // 机械臂跟随目标
  static PressAssistParams params() {
    PressAssistParams a;
    a.enabled = true;
    a.surface_z = 0.4;
    return a;
  }
  Bench() : s(params(), Vec3(0.5, 0, 0.41)) {}
  void step(double f) {
    out = s.update(0.001, cmd, true, true, true, p, f);
    t += 0.001;
  }
  template <class F>
  double until(double t_max, F done, const std::function<double()>& f) {
    const double t0 = t;
    while (t - t0 < t_max && !done()) step(f());
    return t - t0;
  }
  bool in(PressState st) const { return s.report().state == st; }
  void toLoad(int levels = 0) {
    until(5, [&] { return in(PressState::Load) && s.report().n_levels >= levels; },
          [&] { return in(PressState::Load) ? s.report().target_force : 1.1; });
    CHECK(in(PressState::Load), "没有进入加载");
  }
};

static void testStopLogic() {
  constexpr int kUnloadFailed = 15;
  // 1. 稳定阶段和加载阶段对“离开”的定义相同：持续 0.25 s
  {
    Bench b;
    b.until(1, [&] { return b.in(PressState::Settle); }, [] { return 1.1; });
    for (int i = 0; i < 240; ++i) b.step(0.0);
    CHECK(!b.s.report().retried, "0.24 s 仍应算弹跳");
    b.until(0.03, [&] { return b.s.report().retried; }, [] { return 0.0; });
    CHECK(b.s.report().retried, "稳定阶段失去接触 0.25 s 后没有转入重试");
    Bench c;
    c.toLoad();
    const double lost = c.until(1, [&] { return !c.in(PressState::Load); }, [] { return 0.0; });
    CHECK(c.s.report().stop == PressStop::LostContact && lost > 0.24 && lost < 0.28, "加载阶段 %.3f s", lost);
  }
  // 重试后再次失去接触：结束，不会第三次尝试
  {
    Bench b;
    double touch = 0;
    b.until(20, [&] { return b.s.report().stop != PressStop::None; }, [&] {
      if (!b.s.report().retried) return b.t < 0.05 ? 1.5 : 0.0;
      b.track();          // 跟着目标抬起，再慢慢放下
      if (b.p.z > 0.3996 || touch > 0.05) return 0.0;
      touch += 0.001;
      return 1.5;
    });
    CHECK(b.s.report().stop == PressStop::LostContact && b.t < 6, "stop=%d t=%.1f", int(b.s.report().stop), b.t);
  }
  // 第一次没稳住，重试时接触正常：应当测完。慢速下降约 2 s，不能算进稳定时限
  {
    Bench b;
    b.until(20, [&] { return b.s.report().done_id == 1; }, [&] {
      if (!b.s.report().retried) return b.t < 0.05 ? 1.5 : 0.0;
      if (b.in(PressState::Load)) return b.s.report().target_force;
      b.track();
      return b.p.z > 0.3996 ? 0.0 : 1.1;
    });
    CHECK(b.s.report().stop == PressStop::Hard && b.s.report().retried, "重试没有成功 stop=%d", int(b.s.report().stop));
  }
  // 2. 弹跳的那一帧也要检查超时和深度
  {
    Bench b;
    b.toLoad(1);
    // 每 0.2 s 碰一下：弹跳计时一直被清零，只能靠加载超时停下；最后一直处于弹跳帧
    const double t = b.until(12, [&] { return !b.in(PressState::Load); },
                             [&] { return int(b.t * 1000) % 200 < 40 ? 1.2 : 0.0; });
    CHECK(b.s.report().stop == PressStop::Timeout && t < 6.02, "stop=%d t=%.3f", int(b.s.report().stop), t);
    Bench c;
    c.toLoad(1);
    for (int i = 0; i < 60; ++i) c.step(0.0);  // 先失去接触，还在 0.25 s 以内
    for (int i = 0; i < 10; ++i) {            // 再降到零点以下 8.5 mm
      c.p.z -= 0.00085;
      c.step(0.0);
    }
    for (int i = 0; i < 3 && c.in(PressState::Load); ++i) c.step(0.0);
    CHECK(c.s.report().stop == PressStop::LostContact && c.s.report().n_levels == 1, "stop=%d state=%d",
          int(c.s.report().stop), int(c.s.report().state));
  }
  // 3. 自动退回时机械臂没有跟着动：限时停下，目标不会一直往上跑
  {
    Bench b;
    b.until(3, [&] { return b.s.report().retried; }, [&] { return int(b.t * 1000) % 80 < 40 ? 1.5 : 0.0; });
    CHECK(b.s.report().retried, "没有进入重试");
    double z = 0;
    const double t = b.until(5, [&] { return b.s.report().stop != PressStop::None; }, [&] { z = std::max(z, b.out.z); return 0.0; });
    CHECK(b.s.report().stop == PressStop::Unsettled && t < 1.1 && z < 0.415, "stop=%d t=%.2f z=%.4f",
          int(b.s.report().stop), t, z);
  }
  // 4. 未滤波的力连续 2 ms 超过 8 N 就中止；单个尖峰不误触发
  {
    Bench b;
    b.toLoad(1);
    b.step(2.0);
    b.step(30.0);
    b.step(2.0);
    for (int i = 0; i < 20; ++i) b.step(2.0);
    CHECK(b.in(PressState::Load), "单个 1 ms 尖峰不应中止");
    const double t = b.until(0.1, [&] { return !b.in(PressState::Load); }, [] { return 9.0; });
    CHECK(b.s.report().stop == PressStop::ForceAbort && t <= 0.0031, "9 N 时 %.1f ms 才中止", t * 1e3);
  }
  // 5. 减力时间到了但力没有降下来：不能算完成
  {
    Bench b;
    b.toLoad();
    b.until(5, [&] { return !b.in(PressState::Load); }, [&] { return b.s.report().target_force; });
    CHECK(b.s.report().stop == PressStop::Hard, "stop=%d", int(b.s.report().stop));
    b.until(1.0, [&] { return b.s.report().done_id == 1; }, [&] { b.p.z = b.out.z; return 2.0; });
    CHECK(b.s.report().done_id == 0, "力还有 2 N 就报告完成");
    Bench ok = b;
    ok.until(0.5, [&] { return ok.s.report().done_id == 1; }, [&] { ok.p.z = ok.out.z; return 0.0; });
    CHECK(ok.s.report().done_id == 1 && ok.s.report().stop == PressStop::Hard, "力归零后应正常完成");
    b.until(4, [&] { return b.s.report().done_id == 1; }, [&] { b.p.z = b.out.z; return 2.0; });
    CHECK(b.s.report().done_id == 1 && int(b.s.report().stop) == kUnloadFailed, "一直不归零 stop=%d", int(b.s.report().stop));
    // 机械臂抬不起来
    Bench c;
    c.toLoad();
    c.until(5, [&] { return !c.in(PressState::Load); }, [&] { return c.s.report().target_force; });
    c.until(5, [&] { return c.s.report().done_id == 1; }, [] { return 0.0; });
    CHECK(c.s.report().done_id == 1 && int(c.s.report().stop) == kUnloadFailed && c.in(PressState::WaitHand),
          "抬不起来 stop=%d", int(c.s.report().stop));
    c.cmd.z = 0.45;
    for (int i = 0; i < 2000; ++i) c.step(0.0);
    CHECK(c.in(PressState::WaitHand), "还没有离开板面就恢复了跟随");
  }
}

// 数据失效和断流：在按压中、悬空和接近时各种情况
static void testDataLoss() {
  const PressAssistParams a = Bench::params();
  // 读数卡死 0.1 s：加载中停下；悬空时暂停
  for (bool force : {true, false}) {
    PressAssist s(a, Vec3(0.5, 0, 0.41));
    const Vec3 cmd(0.5, 0, 0.30);
    double t_stuck = -1, t = 0, f = 1.1;
    Vec3 p(0.5, 0, 0.3995);
    for (; t < 10 && s.report().stop == PressStop::None; t += 0.001) {
      const PressReport& r = s.report();
      if (t_stuck < 0 && r.n_levels >= 1) t_stuck = t;
      const double e = 1e-9 * (int(t * 1000 + 0.5) % 2 + 1);
      if (!(t_stuck >= 0 && force)) f = (r.state == PressState::Load ? r.target_force : 1.1) + e;
      if (!(t_stuck >= 0 && !force)) p.z = 0.3995 + e;
      s.update(0.001, cmd, true, true, true, p, f);
    }
    CHECK(s.report().stop == (force ? PressStop::ForceInvalid : PressStop::BadData) && t - t_stuck < 0.12,
          "卡死 force=%d stop=%d %.3f s", force, int(s.report().stop), t - t_stuck);
    PressAssist h(a, Vec3(0.5, 0, 0.45));
    int n = 0;
    for (; n < 300; ++n) h.update(0.001, Vec3(0.5, 0, 0.45), true, true, true, Vec3(0.5, 0, 0.45 + 1e-9 * (force ? n % 2 : 0)),
                                  force ? 0.2 : 1e-9 * (n % 2));
    CHECK(h.report().state == PressState::HoldSensor, "悬空卡死 force=%d state=%d", force, int(h.report().state));
  }
  // 加载中位置突跳 20 mm：不能当成压得很深而判软
  {
    Bench b;
    b.toLoad(1);
    b.p.z -= 0.02;
    b.step(1.5);
    CHECK(b.s.report().stop == PressStop::BadData, "突跳 stop=%d", int(b.s.report().stop));
  }
  // 力信号有抖动但不随下压上升：及时停下，不靠 6 s 超时
  {
    Bench b;
    b.toLoad(1);
    const double t = b.until(6, [&] { return !b.in(PressState::Load); }, [] { return 1.2; });
    CHECK(b.s.report().stop == PressStop::ForceInvalid && b.p.z - b.out.z < 0.03, "stop=%d t=%.2f 目标多压 %.1f mm",
          int(b.s.report().stop), t, (b.p.z - b.out.z) * 1e3);
  }
  // 顶住硬板却没有力，或者力的方向相反：接近时就暂停
  for (double f : {0.0, -1.5}) {
    Bench b;
    b.p.z = 0.4;
    b.step(0.0);
    double low = 1;
    b.until(8, [&] { return b.in(PressState::HoldSensor); }, [&] {
      b.p.z = std::max(0.4, b.out.z);
      low = std::min(low, b.out.z);
      return b.p.z > 0.4 ? 0.0 : f;
    });
    CHECK(b.in(PressState::HoldSensor) && b.s.report().press_id == 0 && low > 0.4 - 0.0115, "f=%.1f state=%d 最低 %.4f", f,
          int(b.s.report().state), low);
  }
  // 悬空时断流 / 主端报告故障 / 力失效：暂停在原处；恢复 0.5 s 并且手抬到探头高度后才继续
  for (int kind = 0; kind < 3; ++kind) {
    Assist s(a, Vec3(0.5, 0, 0.42));
    Vec3 p(0.5, 0, 0.42), cmd = p, out;
    auto tick = [&](int n, bool bad) {
      for (int i = 0; i < n; ++i) {
        out = s.update(0.001, cmd, true, !(bad && kind == 0), !(bad && kind == 2), p, 0.0, bad && kind == 1);
        p = out;
      }
    };
    tick(200, false);
    CHECK(s.report().state == PressState::Free, "kind=%d", kind);
    cmd = Vec3(0.55, 0, 0.36);  // 断流期间手已经移开并压低
    tick(1000, true);
    CHECK(s.report().state == (kind == 2 ? PressState::HoldSensor : PressState::HoldComm), "kind=%d state=%d", kind,
          int(s.report().state));
    CHECK(std::fabs(out.x - 0.5) < 0.012 && out.z > 0.4035, "暂停时仍在移动 x=%.3f z=%.4f", out.x, out.z);
    const double x = out.x;
    tick(400, false);
    CHECK(s.report().state >= PressState::HoldComm && out.x == x, "0.4 s 就恢复了 kind=%d", kind);
    tick(2000, false);
    CHECK(s.report().state == PressState::WaitHand && s.report().press_id == 0, "手还压低着就恢复跟随 kind=%d", kind);
    cmd.z = 0.43;
    tick(500, false);
    CHECK(s.report().state == PressState::Free, "手抬起后没有恢复 kind=%d state=%d", kind, int(s.report().state));
  }
  // 正常松开 B0、启动时还没有主端：都不是故障
  Assist s(a, Vec3(0.5, 0, 0.42));
  const Vec3 p(0.5, 0, 0.42);
  for (int i = 0; i < 500; ++i) s.update(0.001, p, false, false, true, p, 0.0);
  CHECK(s.report().state == PressState::Free, "启动时 state=%d", int(s.report().state));
  for (int i = 0; i < 500; ++i) s.update(0.001, p, false, true, true, p, 0.0);
  CHECK(s.report().state == PressState::Free, "松开 B0 state=%d", int(s.report().state));
  // 按压中主端报告故障：按断流处理，不算玩家抬手
  Bench b;
  b.toLoad(1);
  b.s.update(0.001, b.cmd, false, true, true, b.p, 2.0, true);
  CHECK(b.s.report().stop == PressStop::CommLost, "主端故障 stop=%d", int(b.s.report().stop));
}

int main() {
  testDataLoss();
  testStopLogic();
  testRecovery();
  testSharedCases();
  testMediumUsesTheSameLoad();
  testBadMeasurement();
  testClassification();
  testInterruptions();
  testAbortAndUnsettled();
  testWaitHandAndRepeat();
  testDisabledAndParams();
  std::printf(failures ? "%d 项失败\n" : "press_assist 全部通过\n", failures);
  return failures ? 1 : 0;
}
