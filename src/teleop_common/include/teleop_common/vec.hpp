// teleop_common/vec.hpp —— Leader 端用的极简 3D 向量 / 3x3 矩阵（不依赖 Eigen，方便搬到树莓派）
#pragma once

#include <array>
#include <cmath>

namespace teleop {

struct Vec3 {
  double x = 0, y = 0, z = 0;
  Vec3() = default;
  Vec3(double x_, double y_, double z_) : x(x_), y(y_), z(z_) {}
  static Vec3 from(const double* p) { return {p[0], p[1], p[2]}; }
  void to(double* p) const { p[0] = x; p[1] = y; p[2] = z; }
  Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
  Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
  Vec3 operator*(double s) const { return {x * s, y * s, z * s}; }
  Vec3 operator/(double s) const { return {x / s, y / s, z / s}; }
  Vec3& operator+=(const Vec3& o) { x += o.x; y += o.y; z += o.z; return *this; }
  double dot(const Vec3& o) const { return x * o.x + y * o.y + z * o.z; }
  double norm() const { return std::sqrt(dot(*this)); }
  bool finite() const { return std::isfinite(x) && std::isfinite(y) && std::isfinite(z); }
};

inline Vec3 operator*(double s, const Vec3& v) { return v * s; }

struct Mat3 {
  std::array<double, 9> m{1, 0, 0, 0, 1, 0, 0, 0, 1};  // 行优先
  static Mat3 identity() { return Mat3(); }
  static Mat3 fromRowMajor(const double* a) {
    Mat3 r;
    for (int i = 0; i < 9; ++i) r.m[i] = a[i];
    return r;
  }
  Vec3 operator*(const Vec3& v) const {
    return {m[0] * v.x + m[1] * v.y + m[2] * v.z, m[3] * v.x + m[4] * v.y + m[5] * v.z,
            m[6] * v.x + m[7] * v.y + m[8] * v.z};
  }
  Mat3 transpose() const {
    Mat3 t;
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j) t.m[i * 3 + j] = m[j * 3 + i];
    return t;
  }
  // 检查是否是正交矩阵（R^T R = I，det = ±1），用于校验配置里的 axis_map
  bool isOrthonormal(double tol = 1e-6) const {
    Mat3 t = transpose();
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j) {
        double s = 0;
        for (int k = 0; k < 3; ++k) s += t.m[i * 3 + k] * m[k * 3 + j];
        if (std::fabs(s - (i == j ? 1.0 : 0.0)) > tol) return false;
      }
    return true;
  }
};

}  // namespace teleop
