// press_config.hpp —— 真机逐级加力的启动检查（不依赖 libfranka，可单独测试）
//
// 在连接机械臂之前调用。缺项、单位不对、互相矛盾或没有写明确认人，都拒绝启动。
// 这里只检查配置是否完整、自洽，不代表这些数值已经在真机上验证过；不提供任何默认许可值。
#pragma once

#include <cmath>
#include <stdexcept>
#include <string>

#include "teleop_common/config.hpp"
#include "teleop_common/press_assist.hpp"

namespace teleop {

struct PandaPressLimits {
  double box_min_z = 0, box_max_z = 0;  // 工作空间盒 (m)
  double stiffness = 0;                 // N/m
  double max_lead = 0;                  // m
  double max_speed = 0;                 // m/s
  double force_stop = 0, collision_force = 0;  // N
};

// 数值后面不能跟别的文字：“8 cm”会被 stod 读成 8
inline double strictNumber(const Config& c, const std::string& key) {
  const std::string text = c.getString(key, "");
  size_t used = 0;
  double v = 0;
  try {
    v = std::stod(text, &used);
  } catch (const std::exception&) {
    throw std::runtime_error(key + " 不是数字：“" + text + "”");
  }
  if (used != text.size() || !std::isfinite(v)) throw std::runtime_error(key + " 只能写数字，不能带单位：“" + text + "”");
  return v;
}

// 返回可以使用的参数；不满足时抛出 runtime_error，说明是哪一项。enabled = false（assist = false）时只允许普通遥操作。
inline PressAssistParams loadPandaPress(const Config& c, const PandaPressLimits& l) {
  if (!c.getBool("assist", false)) return PressAssistParams::fromConfig(c, 0.0, false, l.max_speed);
  PressAssistParams::requireRealParams(c);
  auto fail = [](const std::string& why) { throw std::runtime_error("逐级加力配置不能用于真机：" + why); };
  // 每一项的合理范围只用来识别单位写错（例如把 mm 写成 m、把 N/mm 写成 N/m），不是安全许可
  const struct { const char* key; double lo, hi; const char* unit; } ranges[] = {
      {"assist_surface_z", 0.0, 1.5, "m"},         {"assist_contact_force", 0.1, 5, "N"},
      {"assist_release_force", 0.05, 5, "N"},      {"assist_force_step", 0.3, 5, "N"},
      {"assist_max_depth", 1, 25, "mm"},           {"assist_abort_force", 1, 30, "N"},
      {"assist_load_timeout_s", 1, 30, "s"},       {"assist_unload_timeout_s", 0.5, 30, "s"},
      {"assist_near_speed", 0.5, 20, "mm/s"},      {"assist_load_speed", 0.5, 60, "mm/s"},
      {"assist_load_gain", 0.5, 100, "mm/s/N"},
      {"assist_max_lead_mm", 1, 100, "mm"},        {"assist_k_hard", 0.2, 50, "N/mm"},
      {"assist_c0", 0, 1, "mm/N"},                 {"assist_depth_tol", 0.005, 1, "mm"}};
  for (const auto& r : ranges) {
    const double v = strictNumber(c, r.key);
    if (v < r.lo || v > r.hi) fail(std::string(r.key) + " = " + c.getString(r.key, "") + " 不像以 " + r.unit + " 为单位的数值");
  }
  const PressAssistParams p = PressAssistParams::fromConfig(c, 0.0, true, l.max_speed);
  if (!c.has("wrench_sign")) fail("没有写 wrench_sign：外力方向还没有确认");
  const double top = p.contact_force + p.force_step * (kPressLevels - 1);
  if (p.abort_force >= l.force_stop) fail("assist_abort_force 必须低于 force_stop，否则先触发的是整机停止");
  if (p.abort_force >= l.collision_force) fail("assist_abort_force 必须低于 collision_force");
  if (p.max_lead_mm > l.max_lead * 1e3 + 1e-9) fail("assist_max_lead_mm 不能超过 max_lead");
  if (l.stiffness * p.max_lead_mm * 1e-3 < top) fail("stiffness × assist_max_lead_mm 达不到最后一级的力，加载会一直超时");
  if (p.surface_z - p.max_depth * 1e-3 < l.box_min_z || p.surface_z + p.lift_mm * 1e-3 > l.box_max_z)
    fail("板面、压入深度或抬起高度超出工作空间盒");
  if (p.load_speed * 1e-3 > l.max_speed || p.lift_speed * 1e-3 > l.max_speed)
    fail("assist_load_speed 或 assist_lift_speed 超过 max_speed");
  if (c.getString("assist_param_version", "").empty()) fail("没有写 assist_param_version（experiment calibrate 会给出）");
  if (c.getString("assist_confirmed_by", "").empty()) fail("没有写 assist_confirmed_by：限值要由实验室确认并写明姓名和日期");
  return p;
}

}  // namespace teleop
