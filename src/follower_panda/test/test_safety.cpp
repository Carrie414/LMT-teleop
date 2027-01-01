#include <cmath>
#include <cstdio>
#include <limits>
#include <sstream>
#include <string>

#include "press_config.hpp"
#include "safety.hpp"

using namespace teleop;
static int failures = 0;
#define CHECK(c) do { if (!(c)) { std::printf("FAIL %d: %s\n", __LINE__, #c); ++failures; } } while (0)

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

// 逐级加力的输出经过真机的目标滤波之后，仍能走完一次按压；断联时在本地卸载并抬起
struct Arm {  // 点质量 + 阻抗，与 follower_panda 的控制律相同
  Eigen::Vector3d p{0.45, 0, 0.23}, v{0, 0, 0};
  double f = 0;
};

static PressReport runPress(double k, bool drop, double* top, double* height) {
  const PressAssistParams params = loadPandaPress(goodPress(), kLimits);
  TargetLimits l;
  Arm a;
  TargetFilter filter(l, a.p);
  PressAssist assist(params, Vec3(a.p.x(), a.p.y(), a.p.z()));
  *top = 0;
  for (int i = 0; i < 20000; ++i) {
    const bool lost = drop && assist.report().n_levels >= 2;  // 加载到一半主端断开，不再恢复
    const double hand = assist.report().state == PressState::WaitHand ? 0.23 : 0.17;
    const Vec3 want = assist.update(1e-3, Vec3(0.45, 0, hand), true, !lost, true,
                                    Vec3(a.p.x(), a.p.y(), a.p.z() + 1e-7 * (i % 7)), a.f + 1e-6 * (i % 5));
    const Eigen::Vector3d t = filter.step({want.x, want.y, want.z}, a.p, 1e-3, !assist.enabled() && lost);
    a.f = std::max(0.0, k * (params.surface_z - a.p.z()) * 1e3 - (a.p.z() < params.surface_z ? 20 * a.v.z() : 0.0));
    a.v += ((t - a.p) * 200 - a.v * 30 + Eigen::Vector3d(0, 0, a.f)) / 3.0 * 1e-3;
    a.p += a.v * 1e-3;
    *top = std::max(*top, a.f);
    if (assist.report().done_id == 1 && !drop) break;
  }
  *height = a.p.z() - params.surface_z;
  return assist.report();
}

static void testPressThroughTheFilter() {
  const struct { double k; PressStop stop; } cases[] = {{8, PressStop::Hard}, {1.8, PressStop::MaxForce}, {0.4, PressStop::Depth}};
  for (const auto& c : cases) {
    double top, height;
    const PressReport r = runPress(c.k, false, &top, &height);
    CHECK(r.stop == c.stop && r.done_id == 1 && top < 6.5);
    const PressLevel &x = r.levels[r.n_levels - 2], &y = r.levels[r.n_levels - 1];
    const double k = 1 / ((y.depth - x.depth) / (y.force - x.force));
    CHECK(std::fabs(k / c.k - 1) < 0.1);
    const PressReport d = runPress(c.k, true, &top, &height);
    CHECK(d.stop == PressStop::CommLost && top < 6.5 && height > 0.004);
  }
}

int main() {
  testPressConfig();
  testPressThroughTheFilter();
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
