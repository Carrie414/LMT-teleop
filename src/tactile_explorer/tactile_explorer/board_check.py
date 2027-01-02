"""视觉定位的验收和移板判断。不依赖 ROS 和 OpenCV，可单独测试。

验收：定位完成后，用探头去碰 5 个没有参与标定的格心（中心和靠近四角的格子），比较视觉预测和机器人实测的平面位置。
最大误差必须严格小于四分之一格（40 mm 格距时 10 mm），而且探头整个落在模块里。没有通过就不能进入正式探索。

移板：定位之后继续看角标记。看不到（被手或机械臂挡住）不算移动；看得到而且连续多帧偏离，才判定板被移动。
视觉只是其中一道检查，不代替工作空间盒、力限制和急停。
"""
import math
from dataclasses import dataclass

import numpy as np

from .planner import N

CHECK_CELLS = ((2, 2), (0, 0), (0, 4), (4, 4), (4, 0))     # 中心 + 四角格，按这个顺序碰
GAP = 0.001                                                # 模块之间的缝 (m)


def cell_centers(frame, cell_size):
    """{格子: 格心在基座系的坐标 (m)}，共 25 个。"""
    return {(r, c): frame.to_base(((c - (N - 1) / 2) * cell_size, ((N - 1) / 2 - r) * cell_size, 0.0))
            for r in range(N) for c in range(N)}


def layout_report(frame, cell_size):
    """25 格中心和板面法向，写进记录、显示或交给别的程序。"""
    from .session import fmt
    return {'unit': 'm', 'normal': [float(v) for v in frame.rotation[:, 2]],
            'centers': {fmt(c): [float(v) for v in p] for c, p in cell_centers(frame, cell_size).items()}}


def evaluate(frame, touched, cell_size, probe_radius):
    """touched：[(格子, 探头尖端实测位置（基座系，m）)]。返回验收结果。误差只算板面内的两个方向，高度差另列。"""
    points = []
    for cell, tip in touched:
        want = np.array([(cell[1] - (N - 1) / 2) * cell_size, ((N - 1) / 2 - cell[0]) * cell_size])
        got = frame.to_board(tip)
        points.append(dict(cell=list(cell), predicted_mm=[float(v) * 1e3 for v in want],
                           measured_mm=[float(v) * 1e3 for v in got[:2]],
                           error_mm=float(np.linalg.norm(got[:2] - want)) * 1e3, height_mm=float(got[2]) * 1e3))
    worst = max((p['error_mm'] for p in points), default=math.inf)
    limit = cell_size / 4 * 1e3
    margin = (cell_size - GAP) / 2 * 1e3 - probe_radius * 1e3 - worst    # 探头边缘离模块边缘还有多远
    missing = [c for c in CHECK_CELLS if list(c) not in [p['cell'] for p in points]]
    return dict(points=points, max_error_mm=worst if points else None, limit_mm=limit, edge_margin_mm=margin if points else None,
                missing=[list(c) for c in missing],
                passed=bool(points) and not missing and worst < limit and margin > 0)


@dataclass
class MoveWatch:
    """定位之后逐帧比较。update() 返回 'ok'、'occluded'（看不到，不下结论）或 'moved'（确认移动，要重新定位）。"""
    rotation: np.ndarray        # 定位时板 -> 相机
    translation: np.ndarray
    tol_m: float = 0.004
    tol_deg: float = 1.5
    frames: int = 10            # 连续这么多帧都偏离才算移动
    count: int = 0
    state: str = 'ok'

    def update(self, found):
        """found：BoardLocator.locate() 的结果；None = 看到的角标记不够。"""
        if self.state == 'moved':
            return self.state
        if found is None:
            self.state = 'occluded'             # 计数保留：挡一下再露出来仍然偏离，说明确实动了
            return self.state
        shift = float(np.linalg.norm(found['translation'] - self.translation))
        cos = (np.trace(self.rotation.T @ found['rotation']) - 1) / 2
        angle = math.degrees(math.acos(min(1.0, max(-1.0, cos))))
        self.count = self.count + 1 if shift > self.tol_m or angle > self.tol_deg else 0
        self.state = 'moved' if self.count >= self.frames else 'ok'
        return self.state


def check_intrinsics(k, width, height):
    """内参明显不对时返回原因；没有问题返回空字符串。"""
    fx, fy, cx, cy = k[0], k[4], k[2], k[5]
    if not (fx > 0 and fy > 0 and all(math.isfinite(v) for v in k)):
        return '焦距不是正数：还没有做内参标定'
    if abs(fx / fy - 1) > 0.1:
        return f'两个方向的焦距相差 {abs(fx / fy - 1):.0%}，标定可能有误'
    if width and height and not (0.25 * width < cx < 0.75 * width and 0.25 * height < cy < 0.75 * height):
        return f'主点 ({cx:.0f}, {cy:.0f}) 远离 {width}×{height} 图像中心，内参与图像分辨率可能不配套'
    return ''


def check_extrinsics(data, limit_m):
    """外参文件的内容能不能用。返回 (旋转, 平移)；不能用时抛出 ValueError。"""
    try:
        r, t = np.array(data['rotation'], float).reshape(3, 3), np.array(data['translation'], float)
        rms = float(data['rms_m'])
    except (KeyError, TypeError, ValueError) as e:
        raise ValueError(f'外参文件缺少内容或格式不对：{e!r}') from e
    if t.shape != (3,) or not np.isfinite(t).all() or np.abs(r @ r.T - np.eye(3)).max() > 1e-3 or np.linalg.det(r) < 0:
        raise ValueError('外参里的旋转矩阵或平移无效')
    if np.abs(t).max() > 5:
        raise ValueError(f'外参平移 {t.tolist()} 超过 5 m：单位应为 m')
    if not rms <= limit_m:
        raise ValueError(f'外参标定误差 {rms * 1e3:.1f} mm 超过 {limit_m * 1e3:.1f} mm，请重新标定')
    return r, t
