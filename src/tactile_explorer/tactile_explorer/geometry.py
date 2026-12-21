"""坐标变换：机器人基座系 <-> 实验板坐标系。

板坐标系：原点在板面中心，z 沿板面法向向外；从正上方看，x 指向列号增大（右），y 指向行号减小（上）。
"""
import math

import numpy as np


def quat_to_matrix(q):
    """四元数 (x, y, z, w) -> 3×3 旋转矩阵。"""
    x, y, z, w = np.asarray(q, float) / np.linalg.norm(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def matrix_to_quat(m):
    """3×3 旋转矩阵 -> 四元数 (x, y, z, w)。"""
    m = np.asarray(m, float)
    k = np.array([
        [m[0, 0] - m[1, 1] - m[2, 2], 0, 0, 0],
        [m[0, 1] + m[1, 0], m[1, 1] - m[0, 0] - m[2, 2], 0, 0],
        [m[0, 2] + m[2, 0], m[1, 2] + m[2, 1], m[2, 2] - m[0, 0] - m[1, 1], 0],
        [m[2, 1] - m[1, 2], m[0, 2] - m[2, 0], m[1, 0] - m[0, 1], m[0, 0] + m[1, 1] + m[2, 2]]]) / 3
    _, vectors = np.linalg.eigh(k)
    q = vectors[:, -1]
    return q if q[3] >= 0 else -q


class BoardFrame:
    def __init__(self, origin, rotation):
        self.origin = np.asarray(origin, float)      # 板面中心，基座系 (m)
        self.rotation = np.asarray(rotation, float)  # 板 -> 基座

    @classmethod
    def from_yaw(cls, origin, yaw_deg):
        """板水平放置，yaw = 板 x 轴（列方向）相对基座 x 轴的转角。

        操作者站在机器人身后看：-90° 表示右边是右、远处是第 1 行。
        """
        a = math.radians(yaw_deg)
        return cls(origin, [[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]])

    @classmethod
    def from_pose(cls, origin, quat):
        return cls(origin, quat_to_matrix(quat))

    def to_board(self, point):
        """基座系点 (m) -> 板坐标 (m)。"""
        return self.rotation.T @ (np.asarray(point, float) - self.origin)

    def to_base(self, point):
        return self.origin + self.rotation @ np.asarray(point, float)

    def normal_force(self, force):
        """环境作用在探头上的力（基座系）沿板面法向的分量，压住板时为正。"""
        return float(self.rotation[:, 2] @ np.asarray(force, float))

    def quat(self):
        return matrix_to_quat(self.rotation)


def fit_rigid(source, target):
    """求刚体变换 target ≈ R·source + t（Kabsch）。返回 (R, t, 均方根误差)。"""
    a, b = np.asarray(source, float), np.asarray(target, float)
    if a.shape != b.shape or a.ndim != 2 or a.shape[1] != 3 or len(a) < 3:
        raise ValueError('至少需要 3 组一一对应的三维点')
    ca, cb = a.mean(0), b.mean(0)
    if np.linalg.matrix_rank(a - ca, tol=1e-4) < 2:
        raise ValueError('标定点几乎共线，无法确定姿态')
    u, _, vt = np.linalg.svd((a - ca).T @ (b - cb))
    d = np.diag([1, 1, np.sign(np.linalg.det(vt.T @ u.T))])
    r = vt.T @ d @ u.T
    t = cb - r @ ca
    rms = float(np.sqrt(np.mean(np.sum((a @ r.T + t - b) ** 2, axis=1))))
    return r, t, rms
