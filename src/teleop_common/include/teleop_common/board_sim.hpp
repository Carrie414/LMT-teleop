// teleop_common/board_sim.hpp —— 三材料实验板的接触模型（mock_follower 用，不依赖 Gazebo）
//
// 板水平放置，按格子给出法向弹簧 + 阻尼。每格的数值由探索程序的场景快照（scene.py）传入，这里不抽样；
// 没有给出逐格数值时，按材料使用 board_k_hard / board_k_medium / board_k_soft（旧版固定值，只作回归参考）。
// 单位：米、牛、秒（刚度 N/m，阻尼 N·s/m）。1 N/mm = 1000 N/m。
//坐标约定和 tactile_explorer/geometry.py 一致：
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

// 一格的法向接触模型。现在是线性弹簧 + 阻尼；以后换成非线性曲线时只改 force()，别处不用动。
struct CellModel {
  double k = 0;        // N/m
  double damping = 0;  // N·s/m
  double cover = 0;    // 表面覆盖层厚度 (m)，0 = 没有
  double k_cover = 0;  // N/m

  // depth：压入深度 (m，> 0)；vz：探头竖直速度（向上为正）。只推不拉，离开时不产生吸力
  double force(double depth, double vz) const {
    const double f = depth < cover ? k_cover * depth : k_cover * cover + k * (depth - cover);
    return std::max(0.0, f - damping * vz);
  }
};

class BoardSim {
 public:
  // board_map 形如 "HHHMS/HMHHH/HHSMH/HSHHH/HHHSH"（H 硬 M 中 S 软，第一段是第 1 行）；旧格式 0 = H，1 = S
  explicit BoardSim(const Config& c) {
    const std::string map = c.getString("board_map", "");
    if (map.empty()) return;
    std::string row;
    for (char ch : map + "/") {
      if (ch == '/') {
        rows_.push_back(row);
        row.clear();
      } else if (ch == '0' || ch == '1') {
        row += ch == '0' ? 'H' : 'S';
      } else if (ch == 'H' || ch == 'M' || ch == 'S') {
        row += ch;
      } else {
        throw std::runtime_error("board_map 只能包含 H、M、S（或旧的 0、1）和 /");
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
    const double k_soft = c.getDouble("board_k_soft", 400.0);
    // 硬格上盖一层海绵：先按 board_k_cover 压 board_cover_mm，再碰到硬块。0 = 没有海绵，硬格是单一弹簧
    const double cover = c.getDouble("board_cover_mm", 0.0) * 1e-3, k_cover = c.getDouble("board_k_cover", k_soft);
    const auto ks = c.getVector("board_k_cells", {}), ds = c.getVector("board_d_cells", {});
    if ((!ks.empty() && ks.size() != 25) || (!ds.empty() && ds.size() != 25))
      throw std::runtime_error("board_k_cells、board_d_cells 需要 25 个数");
    for (int i = 0; i < 25; ++i) {
      const char m = rows_[i / 5][i % 5];
      CellModel& q = cells_[i];
      q.k = !ks.empty() ? ks[i]
            : m == 'H' ? c.getDouble("board_k_hard", 8000.0)
            : m == 'M' ? c.getDouble("board_k_medium", 2000.0)
                       : k_soft;
      q.damping = !ds.empty() ? ds[i] : c.getDouble("board_damping", 20.0);
      if (m == 'H') q.cover = cover, q.k_cover = k_cover;
      if (!(q.k > 0) || !(q.damping >= 0) || cover < 0 || !(k_cover > 0) || !std::isfinite(q.k + q.damping))
        throw std::runtime_error("board_* 的刚度必须 > 0，阻尼不能为负");
    }
    if (!(cell_ > 0)) throw std::runtime_error("board_cell 必须 > 0");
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
    return Vec3(0, 0, cells_[row * 5 + col].force(origin_.z - p.z, v.z));
  }

 private:
  std::vector<std::string> rows_;
  Vec3 origin_;
  double cos_ = 1, sin_ = 0, cell_ = 0.04;
  CellModel cells_[25];
};

}  // namespace teleop
