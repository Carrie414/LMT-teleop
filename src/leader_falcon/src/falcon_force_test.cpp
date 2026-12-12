// falcon_force_test.cpp —— 子任务 1.2：写任何发力程序之前，先确认 10 N 限力生效
//
// 1) 纯软件检查：一组超限 / NaN 力向量经过 LeaderCore::saturate 后模长都 <= 10 N、方向不变
// 2) 设备检查（--device_test）：Falcon 输出一个很小的弹簧力把手柄拉向中心（刚度 kp，默认 100 N/m），
//    并刻意把计算出的力放大到超过 10 N 的情况也走一遍限力，屏幕上实时打印 |F|。按 B0 退出。
#include <dhdc.h>

#include <cmath>
#include <cstdio>
#include <cstring>

#include "dhd_watchdog.hpp"
#include "leader_core.hpp"
#include "teleop_common/time_utils.hpp"

using namespace teleop;

static bool softwareCheck() {
  bool ok = true;
  Vec3 cases[] = {{3, 4, 0}, {30, 40, 0}, {0, 0, -100}, {7, 7, 7}, {NAN, 1, 1}, {INFINITY, 0, 0}};
  for (auto& f : cases) {
    bool sat = false;
    Vec3 g = LeaderCore::saturate(f, 1e9 /* 即使请求更高的上限也会被压回 10 N */, &sat);
    double n = g.norm();
    bool good = n <= kHardForceLimitN + 1e-9;
    if (f.finite() && f.norm() > 1e-9 && n > 1e-9) {
      double cosang = f.dot(g) / (f.norm() * n);
      good = good && cosang > 1 - 1e-9;  // 方向不变
    }
    std::printf("  in=(%8.2f %8.2f %8.2f) -> out=(%6.2f %6.2f %6.2f) |out|=%5.2f N sat=%d %s\n", f.x, f.y,
                f.z, g.x, g.y, g.z, n, sat, good ? "OK" : "FAIL");
    ok = ok && good;
  }
  return ok;
}

int main(int argc, char** argv) {
  std::printf("[force_test] software saturation check (hard cap %.1f N):\n", kHardForceLimitN);
  if (!softwareCheck()) {
    std::printf("[force_test] SOFTWARE CHECK FAILED - do not run force-producing programs!\n");
    return 1;
  }
  std::printf("[force_test] software check passed.\n");

  bool device_test = false;
  bool require_wd = true;
  double kp = 100.0, gain = 1.0, wd_ms = 20.0;
  for (int i = 1; i < argc; ++i) {
    if (!std::strcmp(argv[i], "--device_test")) device_test = true;
    else if (!std::strncmp(argv[i], "--kp=", 5)) kp = std::atof(argv[i] + 5);
    else if (!std::strncmp(argv[i], "--gain=", 7)) gain = std::atof(argv[i] + 7);
    else if (!std::strncmp(argv[i], "--hw_watchdog_ms=", 17)) wd_ms = std::atof(argv[i] + 17);
    else if (!std::strcmp(argv[i], "--no_require_hw_watchdog")) require_wd = false;
  }
  if (!device_test) {
    std::printf("[force_test] run with --device_test [--kp=100] [--gain=1] [--hw_watchdog_ms=20] "
                "to test on the Falcon.\n");
    return 0;
  }

  if (dhdOpen() < 0) {
    std::printf("[force_test] cannot open device: %s\n", dhdErrorGetLastStr());
    return 2;
  }
  std::printf("[force_test] device: %s. Spring to center, kp=%.0f N/m, gain=%.1f. Press B0 to quit.\n",
              dhdGetSystemName(), kp, gain);
  dhdSetForce(0, 0, 0);
  {
    const std::string wd_err = enableDhdWatchdog(wd_ms, -1);
    if (wd_ms > 0 && !wd_err.empty()) {
      if (require_wd) {
        std::printf("[force_test] hardware force watchdog unavailable: %s\n"
                    "[force_test] refusing to enable forces (use --no_require_hw_watchdog to accept the risk)\n",
                    wd_err.c_str());
        dhdClose();
        return 3;
      }
      std::printf("[force_test] WARNING: hardware force watchdog unavailable: %s\n", wd_err.c_str());
    } else if (wd_ms > 0) {
      std::printf("[force_test] hardware force watchdog: %.1f ms\n", wd_ms);
    }
  }
  dhdEnableForce(DHD_ON);
  RateLoop loop(1000.0);
  double max_out = 0;
  uint64_t t0 = monoNs(), last = t0;
  while (dhdGetButton(0) != DHD_ON) {
    Vec3 x;
    dhdGetPosition(&x.x, &x.y, &x.z);
    Vec3 f = x * (-kp * gain);
    // 软启动 1 s
    double ramp = std::fmin(1.0, (monoNs() - t0) * 1e-9);
    bool sat;
    Vec3 g = LeaderCore::saturate(f * ramp, kHardForceLimitN, &sat);
    dhdSetForce(g.x, g.y, g.z);
    max_out = std::fmax(max_out, g.norm());
    if (monoNs() - last > 200'000'000ULL) {
      std::printf("\r  x=(%+.3f %+.3f %+.3f) m  |F_req|=%6.2f N  |F_out|=%5.2f N  sat=%d  max_out=%5.2f N   ",
                  x.x, x.y, x.z, f.norm(), g.norm(), sat, max_out);
      std::fflush(stdout);
      last = monoNs();
    }
    loop.sleep();
  }
  dhdSetForce(0, 0, 0);
  dhdClose();
  std::printf("\n[force_test] done. max output force = %.2f N (must be <= %.1f)\n", max_out, kHardForceLimitN);
  return max_out <= kHardForceLimitN + 1e-6 ? 0 : 1;
}
