// LeaderCore 单元测试：离合状态机、映射、锚点、P-P 力、软启动、限力、看门狗
#include <cmath>
#include <cstdio>
#include <vector>

#include "leader_core.hpp"

using namespace teleop;

static int failures = 0;
#define CHECK(cond)                                                  \
  do {                                                               \
    if (!(cond)) {                                                   \
      std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);    \
      ++failures;                                                    \
    }                                                                \
  } while (0)
#define NEAR(a, b, tol) CHECK(std::fabs((a) - (b)) < (tol))

static LeaderParams baseParams() {
  LeaderParams p;
  p.scale = 2.0;
  double R[9] = {-1, 0, 0, 0, -1, 0, 0, 0, 1};
  p.R = Mat3::fromRowMajor(R);
  p.kp = 100;
  p.kd = 0;
  p.soft_start_s = 0.2;
  p.watchdog_s = 0.05;
  CHECK(p.validate().empty());
  return p;
}

static LeaderInput input(double t, Vec3 xm, bool btn, Vec3 ps, double age = 0.001) {
  LeaderInput in;
  in.t = t;
  in.x_m = xm;
  in.has_vel = true;  // 测试里直接给速度 0
  in.button = btn;
  in.fs.valid = true;
  in.fs.p = ps;
  in.fs.q[0] = 1; in.fs.q[1] = 0; in.fs.q[2] = 0; in.fs.q[3] = 0;
  in.fs_age = age;
  return in;
}

static void testStartupAndEngage() {
  LeaderCore c(baseParams());
  const Vec3 p0(0.4, 0.0, 0.5);
  // 没有状态包：不发命令、不出力
  LeaderInput none;
  none.t = 0;
  auto o = c.step(none);
  CHECK(!o.send_command && o.force.norm() == 0 && o.phase == LeaderPhase::WaitFirstState);

  // 收到第一个状态包时 B0 已按着 -> 不自动跟随
  o = c.step(input(0.01, Vec3(), true, p0));
  CHECK(o.phase == LeaderPhase::Released && o.send_command && o.clutch == 0);
  NEAR((o.p_target - p0).norm(), 0, 1e-12);
  NEAR(o.q_target[0], 1, 1e-12);  // 姿态取第一个状态包
  o = c.step(input(0.02, Vec3(), true, p0));
  CHECK(o.phase == LeaderPhase::Released);  // 仍然要先松开
  o = c.step(input(0.03, Vec3(), false, p0));
  o = c.step(input(0.04, Vec3(0.001, 0.002, 0.003), true, p0));  // 按下：接合
  CHECK(o.phase == LeaderPhase::Engaged && o.clutch == 1);
  NEAR((o.p_target - p0).norm(), 0, 1e-12);  // 接合瞬间目标不跳
  NEAR(o.force.norm(), 0, 1e-9);             // 软启动从 0 开始

  // 手柄移动 dx：目标 = 锚点 + s·R·dx
  Vec3 dx(0.01, -0.02, 0.005);
  o = c.step(input(0.14, Vec3(0.001, 0.002, 0.003) + dx, true, p0));
  Vec3 expect = p0 + Vec3(-0.02, 0.04, 0.01);
  NEAR((o.p_target - expect).norm(), 0, 1e-12);
  // Follower 没动：x̂_s = 起点，F = kp(x̂_s - x_m)·ramp = -kp·dx·0.5
  NEAR(o.ramp, 0.5, 1e-9);
  NEAR((o.force - dx * (-100 * 0.5)).norm(), 0, 1e-9);
  // 软启动结束
  o = c.step(input(0.30, Vec3(0.001, 0.002, 0.003) + dx, true, p0));
  NEAR(o.ramp, 1.0, 1e-12);
  NEAR((o.force - dx * -100.0).norm(), 0, 1e-9);
}

static void testForceLimit() {
  LeaderParams p = baseParams();
  p.force_limit = 50;  // 配置想调高：必须被压回 10 N
  CHECK(p.validate().empty());
  CHECK(p.force_limit == kHardForceLimitN);
  p.force_limit = 4;
  LeaderCore c(p);
  const Vec3 p0(0.4, 0, 0.5);
  c.step(input(0, Vec3(), false, p0));
  c.step(input(0.01, Vec3(), true, p0));
  auto o = c.step(input(1.0, Vec3(0.05, 0.05, 0.05), true, p0));  // 期望 kp*0.087 ≈ 8.7 N
  CHECK(o.force_saturated);
  NEAR(o.force.norm(), 4.0, 1e-9);
  // 方向不变
  NEAR(o.force.dot(o.force_raw) / (o.force.norm() * o.force_raw.norm()), 1.0, 1e-12);
  // NaN -> 0
  bool sat;
  Vec3 z = LeaderCore::saturate(Vec3(NAN, 0, 0), 10, &sat);
  CHECK(sat && z.norm() == 0);
}

static void testReleaseAndReanchor() {
  LeaderCore c(baseParams());
  const Vec3 p0(0.4, 0, 0.5);
  c.step(input(0, Vec3(), false, p0));
  c.step(input(0.01, Vec3(), true, p0));
  auto o = c.step(input(0.5, Vec3(0, 0.01, 0), true, p0 + Vec3(0, -0.02, 0)));
  Vec3 tgt = o.p_target;  // = p0 + (0,-0.02,0)
  NEAR((tgt - (p0 + Vec3(0, -0.02, 0))).norm(), 0, 1e-12);
  // 松开：力为 0，目标保持；手柄移回中间
  o = c.step(input(0.6, Vec3(0, 0.01, 0), false, tgt));
  CHECK(o.clutch == 0 && o.force.norm() == 0);
  o = c.step(input(0.8, Vec3(0, 0, 0), false, tgt));
  NEAR((o.p_target - tgt).norm(), 0, 1e-12);
  // 再按下：锚点 = 上一次目标，不跳
  o = c.step(input(0.9, Vec3(0, 0, 0), true, tgt));
  NEAR((o.p_target - tgt).norm(), 0, 1e-12);
  o = c.step(input(1.0, Vec3(0, 0.005, 0), true, tgt));
  NEAR((o.p_target - (tgt + Vec3(0, -0.01, 0))).norm(), 0, 1e-12);
}

static void testAnchorResetBlend() {
  LeaderCore c(baseParams());
  const Vec3 p0(0.4, 0, 0.5);
  c.step(input(0, Vec3(), false, p0));
  c.step(input(0.01, Vec3(), true, p0));
  auto o = c.step(input(0.5, Vec3(0, 0, -0.02), true, p0 + Vec3(0, 0, -0.005)));  // 被挡住
  Vec3 tgt = o.p_target;  // z = 0.46，实际 0.495：差 3.5 cm > 2 cm
  c.step(input(0.6, Vec3(0, 0, -0.02), false, p0 + Vec3(0, 0, -0.005)));
  Vec3 actual = p0 + Vec3(0, 0, -0.005);
  o = c.step(input(1.0, Vec3(0, 0, 0), true, actual));  // 接合：锚点从 tgt 平滑过渡到 actual
  NEAR((o.p_target - tgt).norm(), 0, 1e-12);            // t=0 时仍在 tgt，不跳
  o = c.step(input(1.1, Vec3(0, 0, 0), true, actual));  // 过渡一半
  NEAR((o.p_target - (tgt + (actual - tgt) * 0.5)).norm(), 0, 1e-9);
  o = c.step(input(1.3, Vec3(0, 0, 0), true, actual));  // 过渡完成
  NEAR((o.p_target - actual).norm(), 0, 1e-12);
}

static void testWatchdog() {
  LeaderCore c(baseParams());
  const Vec3 p0(0.4, 0, 0.5);
  c.step(input(0, Vec3(), false, p0));
  c.step(input(0.01, Vec3(), true, p0));
  auto o = c.step(input(0.5, Vec3(0.01, 0, 0), true, p0));
  CHECK(o.force.norm() > 0.1);
  Vec3 tgt = o.p_target;
  o = c.step(input(0.6, Vec3(0.02, 0, 0), true, p0, 0.08));  // 80 ms 没有状态包
  CHECK(o.phase == LeaderPhase::CommLost && o.force.norm() == 0 && o.clutch == 0 && o.fault);
  NEAR((o.p_target - tgt).norm(), 0, 1e-12);  // 目标保持
  o = c.step(input(0.7, Vec3(0.02, 0, 0), true, p0, 0.001));  // 通信恢复，但 B0 一直按着
  CHECK(o.phase == LeaderPhase::Released && o.clutch == 0);
  o = c.step(input(0.8, Vec3(0.02, 0, 0), false, p0));
  o = c.step(input(0.9, Vec3(0.02, 0, 0), true, p0));  // 重新按下才接合
  CHECK(o.phase == LeaderPhase::Engaged);
  NEAR(o.force.norm(), 0, 1e-9);  // 软启动重新开始
}

// 设备读取失败：力清零、强制松开、目标保持；恢复后 B0 一直按着也不跟随，要松开再按，力重新软启动
static void testDeviceReadFailure() {
  LeaderCore c(baseParams());
  const Vec3 p0(0.4, 0.0, 0.5);
  const Vec3 x0(0.001, 0.002, 0.003), dx(0.01, 0, 0);
  c.step(input(0.00, x0, false, p0));
  c.step(input(0.01, x0, true, p0));                // 接合
  auto o = c.step(input(0.30, x0 + dx, true, p0));  // 软启动结束，手柄移动了 dx
  CHECK(o.phase == LeaderPhase::Engaged);
  CHECK(o.force.norm() > 0.5);
  const Vec3 held = o.p_target;

  // 读失败：调用方给上一帧位置
  LeaderInput bad = input(0.31, x0 + dx, true, p0);
  bad.device_ok = false;
  o = c.step(bad);
  CHECK(o.phase == LeaderPhase::Released && o.clutch == 0);
  NEAR(o.force.norm(), 0, 1e-12);
  NEAR((o.p_target - held).norm(), 0, 1e-12);  // 目标不跳

  // 恢复，但 B0 一直按着：不跟随
  o = c.step(input(0.32, x0 + dx, true, p0));
  CHECK(o.phase == LeaderPhase::Released);
  NEAR(o.force.norm(), 0, 1e-12);
  // 松开再按：接合，力从 0 软启动，目标从保持值出发不跳
  c.step(input(0.33, x0 + dx, false, p0));
  o = c.step(input(0.34, x0 + dx, true, p0));
  CHECK(o.phase == LeaderPhase::Engaged);
  NEAR(o.force.norm(), 0, 1e-9);
  NEAR((o.p_target - held).norm(), 0, 1e-12);  // 接合瞬间锚点 = 上次目标，目标不跳
}

// 循环卡顿：和设备读取失败一样处理——力清零、强制松开、目标保持，恢复后要松开再按
static void testLoopStall() {
  LeaderCore c(baseParams());
  const Vec3 p0(0.4, 0.0, 0.5);
  const Vec3 x0(0.001, 0.002, 0.003), dx(0.01, 0, 0);
  c.step(input(0.00, x0, false, p0));
  c.step(input(0.01, x0, true, p0));
  auto o = c.step(input(0.30, x0 + dx, true, p0));
  CHECK(o.phase == LeaderPhase::Engaged);
  CHECK(o.force.norm() > 0.5);
  const Vec3 held = o.p_target;

  // 卡顿后的第一个周期：手柄已经移动了很多，设备读取正常，但 loop_stalled = true
  LeaderInput st = input(0.31, x0 + dx * 3, true, p0);
  st.loop_stalled = true;
  o = c.step(st);
  CHECK(o.phase == LeaderPhase::Released && o.clutch == 0);
  NEAR(o.force.norm(), 0, 1e-12);
  NEAR((o.p_target - held).norm(), 0, 1e-12);  // 目标不跟着跳

  // 之后正常，但 B0 一直按着：不跟随
  o = c.step(input(0.32, x0 + dx * 3, true, p0));
  CHECK(o.phase == LeaderPhase::Released);
  NEAR(o.force.norm(), 0, 1e-12);
  // 松开再按：重新接合，力从 0 软启动
  c.step(input(0.33, x0 + dx * 3, false, p0));
  o = c.step(input(0.34, x0 + dx * 3, true, p0));
  CHECK(o.phase == LeaderPhase::Engaged);
  NEAR(o.force.norm(), 0, 1e-9);
}

static LeaderParams pfParams() {
  LeaderParams p = baseParams();
  p.mode = 1;
  p.pf_gain = 0.5;
  p.pf_damping = 0;
  p.pf_deadband = 0;
  p.pf_filter_hz = 1000;
  CHECK(p.validate().empty());
  return p;
}

static LeaderInput pfInput(double t, Vec3 xm, bool btn, Vec3 ps, Vec3 f, bool f_valid = true) {
  LeaderInput in = input(t, xm, btn, ps);
  in.fs.f = f;
  in.fs.f_valid = f_valid;
  return in;
}

// P-F：方向、缩放、无 P-P 弹簧、阻尼、死区、限力
static void testPfForce() {
  const Vec3 p0(0.4, 0, 0.5);
  {
    LeaderCore c(pfParams());
    c.step(pfInput(0, Vec3(), false, p0, Vec3()));
    c.step(pfInput(0.01, Vec3(), true, p0, Vec3()));
    // 自由空间：主从位置差 1 cm 也不出力（P-P 会出力）
    auto o = c.step(pfInput(0.5, Vec3(0.01, 0, 0), true, p0, Vec3()));
    CHECK(o.phase == LeaderPhase::Engaged);
    NEAR(o.force.norm(), 0, 1e-12);
    // 向下压到桌面：环境力向上 (+z) -> Falcon 力向上，阻止继续下压；x 轴按 R 翻转
    o = c.step(pfInput(1.0, Vec3(0, 0, -0.01), true, p0, Vec3(2, 0, 6)));
    NEAR((o.force - Vec3(-1, 0, 3)).norm(), 0, 1e-6);
    // 很大的外力仍被限力
    o = c.step(pfInput(1.5, Vec3(0, 0, -0.01), true, p0, Vec3(0, 0, 500)));
    CHECK(o.force_saturated);
    NEAR(o.force.norm(), kHardForceLimitN, 1e-9);
  }
  {
    LeaderParams p = pfParams();
    p.pf_damping = 2;
    p.pf_deadband = 1;
    LeaderCore c(p);
    c.step(pfInput(0, Vec3(), false, p0, Vec3()));
    c.step(pfInput(0.01, Vec3(), true, p0, Vec3()));
    auto o = c.step(pfInput(0.5, Vec3(), true, p0, Vec3(0, 0, 0.9)));
    NEAR(o.force.norm(), 0, 1e-9);  // 死区内
    LeaderInput in = pfInput(1.0, Vec3(), true, p0, Vec3(0, 0, 5));
    in.v_m = Vec3(0, 0, -0.1);
    o = c.step(in);
    NEAR(o.force.z, 0.5 * 4 + 2 * 0.1, 1e-6);  // 连续死区 + 阻尼（与速度反向）
  }
}

static void testPfFilterAndSoftStart() {
  LeaderParams p = pfParams();
  p.pf_filter_hz = 30;
  LeaderCore c(p);
  const Vec3 p0(0.4, 0, 0.5);
  c.step(pfInput(0, Vec3(), false, p0, Vec3()));
  auto o = c.step(pfInput(0.001, Vec3(), false, p0, Vec3(0, 0, 10)));
  const double expect = 10 * (1 - std::exp(-2 * M_PI * 30 * 0.001));
  NEAR(o.f_env.z, expect, 1e-9);
  NEAR(o.force.norm(), 0, 1e-12);  // 松开时不渲染外力
  o = c.step(pfInput(1.0, Vec3(), true, p0, Vec3(0, 0, 10)));  // 已接触时接合：力从 0 开始
  NEAR(o.force.norm(), 0, 1e-12);
  o = c.step(pfInput(1.1, Vec3(), true, p0, Vec3(0, 0, 10)));
  NEAR(o.force.z, 2.5, 1e-6);
}

// 力源失效 / NaN：立即清零并松开；恢复后要重新按 B0。P-P 不受影响
static void testPfForceSourceLost() {
  const Vec3 p0(0.4, 0, 0.5), f(0, 0, 6);
  for (int nan_case = 0; nan_case < 2; ++nan_case) {
    LeaderCore c(pfParams());
    c.step(pfInput(0, Vec3(), false, p0, f));
    c.step(pfInput(0.01, Vec3(), true, p0, f));
    auto o = c.step(pfInput(0.5, Vec3(0, 0, -0.01), true, p0, f));
    CHECK(o.force.z > 2.9);
    const Vec3 held = o.p_target;
    o = c.step(nan_case ? pfInput(0.501, Vec3(0, 0, -0.02), true, p0, Vec3(0, 0, NAN))
                        : pfInput(0.501, Vec3(0, 0, -0.02), true, p0, f, false));
    CHECK(o.force_source_lost && o.phase == LeaderPhase::Released && o.clutch == 0 && o.fault);
    NEAR(o.force.norm(), 0, 1e-12);
    NEAR((o.p_target - held).norm(), 0, 1e-12);
    o = c.step(pfInput(0.6, Vec3(0, 0, -0.02), true, p0, f));
    CHECK(o.phase == LeaderPhase::Released);
    c.step(pfInput(0.7, Vec3(), false, p0, f));
    o = c.step(pfInput(0.8, Vec3(), true, p0, f));
    CHECK(o.phase == LeaderPhase::Engaged);
    NEAR(o.force.norm(), 0, 1e-9);
  }
  LeaderCore pp(baseParams());
  pp.step(pfInput(0, Vec3(), false, p0, f, false));
  auto o = pp.step(pfInput(0.01, Vec3(), true, p0, f, false));
  CHECK(o.phase == LeaderPhase::Engaged && !o.force_source_lost && !o.fault);
}

// 闭环仿真：手（质量-弹簧-阻尼）+ Leader + 单向时延 + 刚性墙。返回最后 3 s 手柄速度的均方根
static double wallContactRms(bool tdpa, double delay_s, double gain) {
  LeaderParams p = pfParams();
  p.pf_gain = gain;
  p.pf_filter_hz = 30;
  p.tdpa = tdpa;
  LeaderCore c(p);
  const double dt = 1e-3, m = 0.25, b = 1.0, k_hand = 60, k_wall = 1500;
  const int d = static_cast<int>(delay_s / dt);
  std::vector<double> tq(d + 1, 0.5), fq(d + 1, 0.0);  // 目标 / 力 的延迟线
  double x = 0, v = 0, sum = 0;
  int n = 0;
  for (int i = 0; i < 10000; ++i) {
    const double t = i * dt, z = tq[i % (d + 1)];
    const double f_env = z < 0.49 ? k_wall * (0.49 - z) : 0.0;
    const double f_seen = fq[i % (d + 1)];
    LeaderInput in = pfInput(t, Vec3(0, 0, x), t > 0.05, Vec3(0.4, 0, z), Vec3(0, 0, f_seen));
    in.v_m = Vec3(0, 0, v);
    auto o = c.step(in);
    tq[i % (d + 1)] = o.send_command ? o.p_target.z : 0.5;
    fq[i % (d + 1)] = f_env;
    const double goal = t < 0.5 ? 0 : -0.02;
    v += (o.force.z + k_hand * (goal - x) - b * v) / m * dt;
    x += v * dt;
    if (t > 7) { sum += v * v; ++n; }
  }
  return std::sqrt(sum / n);
}

static void testTdpa() {
  const double off = wallContactRms(false, 0.05, 0.3), on = wallContactRms(true, 0.05, 0.3);
  std::printf("单向时延 50 ms 接触刚性墙，手柄速度均方根：无 TDPA %.4f m/s，有 TDPA %.4f m/s\n", off, on);
  CHECK(off > 0.02);        // 不开时持续振荡
  CHECK(on < 0.5 * off);    // 打开后明显减弱
  // 无源的自由运动：不注入阻尼，不影响手感
  LeaderParams p = pfParams();
  p.tdpa = true;
  LeaderCore c(p);
  const Vec3 p0(0.4, 0, 0.5);
  c.step(pfInput(0, Vec3(), false, p0, Vec3()));
  for (int i = 1; i < 1000; ++i) {
    LeaderInput in = pfInput(i * 1e-3, Vec3(0.01 * std::sin(i * 0.01), 0, 0), true, p0, Vec3());
    in.v_m = Vec3(0.1 * std::cos(i * 0.01), 0, 0);
    auto o = c.step(in);
    NEAR(o.force.norm(), 0, 1e-12);
    NEAR(o.tdpa_damping, 0, 1e-12);
  }
}

static void testValidate() {
  LeaderParams p;
  double bad[9] = {1, 1, 0, 0, 1, 0, 0, 0, 1};
  p.R = Mat3::fromRowMajor(bad);
  CHECK(!p.validate().empty());
  LeaderParams q;
  q.mode = 1;
  CHECK(q.validate().empty());
  q.mode = 2;
  CHECK(!q.validate().empty());
  LeaderParams r;
  r.pf_filter_hz = 0;
  CHECK(!r.validate().empty());
}

int main() {
  testStartupAndEngage();
  testForceLimit();
  testReleaseAndReanchor();
  testAnchorResetBlend();
  testWatchdog();
  testDeviceReadFailure();
  testLoopStall();
  testPfForce();
  testPfFilterAndSoftStart();
  testPfForceSourceLost();
  testTdpa();
  testValidate();
  if (failures) {
    std::printf("%d check(s) FAILED\n", failures);
    return 1;
  }
  std::printf("leader_core: all tests passed\n");
  return 0;
}
