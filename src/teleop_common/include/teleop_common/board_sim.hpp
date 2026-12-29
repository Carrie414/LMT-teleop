// teleop_common/board_sim.hpp —— 软硬实验板的接触模型（mock_follower 用，不依赖 Gazebo）
//
// 板水平放置，按格子给出法向弹簧 + 阻尼。坐标约定和 tactile_explorer/geometry.py 一致：
//   板坐标 x 指向列号增大，y 指向行号减小；yaw = 板 x 轴相对基座 x 轴的转角（度）
#pragma once

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

#include "teleop_common/config.hpp"
#include "teleop_common/vec.hpp"

namespace teleop {

class BoardSim {
 public:
  // board_map 形如 "00011/01000/00110/01000/00010"（0 硬 1 软，第一段是第 1 行）
  explicit BoardSim(const Config& c) {
    const std::string map = c.getString("board_map", "");
    if (map.empty()) return;
    std::string row;
    for (char ch : map + "/") {
      if (ch == '/') {
        rows_.push_back(row);
        row.clear();
      } else if (ch == '0' || ch == '1') {
        row += ch;
      } else {
        throw std::runtime_error("board_map 只能包含 0、1 和 /");
      }
    }
    if (rows_.size() != 5) throw std::runtime_error("board_map 需要 5 行");
    for (auto& r : rows_)
      if (r.size() != 5) throw std::runtime_error("board_map 每行需要 5 格");
    auto o = c.getVector("board_origin", {0.5, 0.0, 0.40});
    if (o.size() != 3) throw std::runtime_error("board_origin 需要 3 个数");
    origin_ = Vec3::from(o.data());
    const double yaw = c.getDouble("board_yaw_deg", -90.0) * M_PI / 180.0;
    cos_ = std::cos(yaw);
    sin_ = std::sin(yaw);
    cell_ = c.getDouble("board_cell", 0.04);
    k_hard_ = c.getDouble("board_k_hard", 8000.0);  // N/m
    k_soft_ = c.getDouble("board_k_soft", 400.0);
    damping_ = c.getDouble("board_damping", 20.0);  // N·s/m
    // 硬格上盖一层海绵：先按 board_k_cover 压 board_cover_mm，再碰到硬块。0 = 没有海绵，硬格是单一弹簧
    cover_ = c.getDouble("board_cover_mm", 0.0) * 1e-3;
    k_cover_ = c.getDouble("board_k_cover", k_soft_);
    if (cell_ <= 0 || k_hard_ <= 0 || k_soft_ <= 0 || k_cover_ <= 0 || cover_ < 0)
      throw std::runtime_error("board_* 参数必须 > 0");
  }

  bool enabled() const { return !rows_.empty(); }
  double surfaceZ() const { return origin_.z; }

  // 环境作用在探头上的力（基座系）；没接触时为 0
  Vec3 force(const Vec3& p, const Vec3& v) const {
    if (!enabled() || p.z >= origin_.z) return Vec3();
    const double dx = p.x - origin_.x, dy = p.y - origin_.y;
    const double bx = cos_ * dx + sin_ * dy, by = -sin_ * dx + cos_ * dy;
    const int col = static_cast<int>(std::floor(bx / cell_ + 2.5));
    const int row = static_cast<int>(std::floor(2.5 - by / cell_));
    if (row < 0 || row > 4 || col < 0 || col > 4) return Vec3();
    const double d = origin_.z - p.z;
    double f;
    if (rows_[row][col] == '1') f = k_soft_ * d;
    else if (d < cover_) f = k_cover_ * d;
    else f = k_cover_ * cover_ + k_hard_ * (d - cover_);
    return Vec3(0, 0, std::max(0.0, f - damping_ * v.z));  // 只推不拉
  }

 private:
  std::vector<std::string> rows_;
  Vec3 origin_;
  double cos_ = 1, sin_ = 0, cell_ = 0.04, k_hard_ = 8000, k_soft_ = 400, damping_ = 20;
  double cover_ = 0, k_cover_ = 400;
};

}  // namespace teleop
