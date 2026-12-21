"""ArUco 视觉定位（不依赖 ROS）：识别板角标记 -> 板在相机系的位姿 -> 机器人基座系。

标记布置（同一个字典）：
  corner_ids 四个：贴在板四角外侧，按“左上、右上、右下、左下”的顺序（从正上方看，第 1 行在上），
                   标记中心相对板中心的位置由 marker_span 给出，标记上边朝第 1 行方向
  start_id / goal_id：贴在起点、终点旁边的板外侧，取最近的边界格
换布局时把板连同四角标记一起旋转的话，“第 1 行”也会跟着转，所以四角标记要贴在底座上、不要贴在板上。
"""
from dataclasses import dataclass

import cv2
import numpy as np

from .planner import N


@dataclass
class MarkerLayout:
    corner_ids: tuple = (10, 11, 12, 13)
    start_id: int = 0
    goal_id: int = 1
    marker_size: float = 0.03                # 标记黑框边长 (m)
    marker_span: tuple = (0.26, 0.26)        # 左右 / 上下两个标记中心的距离 (m)
    cell_size: float = 0.04

    def corner_centers(self):
        w, h = self.marker_span[0] / 2, self.marker_span[1] / 2
        return {i: np.array(c + (0.0,)) for i, c in
                zip(self.corner_ids, ((-w, h), (w, h), (w, -h), (-w, -h)))}

    def marker_corners(self, center):
        """与 OpenCV 角点顺序一致：左上、右上、右下、左下。"""
        s = self.marker_size / 2
        return center + np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]])


def make_detector(name):
    """返回 image -> (corners, ids, rejected)。兼容 OpenCV 4.6（Ubuntu 24.04 自带）和 4.7 以后的新接口。"""
    aruco = cv2.aruco
    dictionary = aruco.getPredefinedDictionary(getattr(aruco, name))
    new_api = hasattr(aruco, 'ArucoDetector')
    params = aruco.DetectorParameters() if new_api else aruco.DetectorParameters_create()
    params.cornerRefinementMethod = aruco.CORNER_REFINE_SUBPIX
    if new_api:
        return aruco.ArucoDetector(dictionary, params).detectMarkers
    return lambda image: aruco.detectMarkers(image, dictionary, parameters=params)


class BoardLocator:
    def __init__(self, layout, camera_matrix, distortion, dictionary='DICT_4X4_50'):
        self.layout = layout
        self.k = np.asarray(camera_matrix, float).reshape(3, 3)
        self.d = np.asarray(distortion, float).reshape(-1) if len(distortion) else np.zeros(5)
        if self.k[0, 0] <= 0:
            raise ValueError('相机内参无效：请先标定相机')
        self.detect = make_detector(dictionary)

    def locate(self, image):
        """返回 dict(rotation, translation, rms_px, start, goal)；看到的角标记少于 3 个时返回 None。

        rotation / translation：板 -> 相机。start / goal 看不到时为 None。
        """
        corners, ids, _ = self.detect(image)
        if ids is None:
            return None
        seen = {int(i): c.reshape(4, 2) for i, c in zip(ids.flatten(), corners)}
        centers = self.layout.corner_centers()
        used = [i for i in centers if i in seen]
        if len(used) < 3:
            return None
        obj = np.concatenate([self.layout.marker_corners(centers[i]) for i in used])
        img = np.concatenate([seen[i] for i in used])
        ok, rvec, tvec = cv2.solvePnP(obj, img, self.k, self.d, flags=cv2.SOLVEPNP_ITERATIVE)
        if not ok:
            return None
        proj, _ = cv2.projectPoints(obj, rvec, tvec, self.k, self.d)
        rms = float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - img) ** 2, axis=1))))
        rot, trans = cv2.Rodrigues(rvec)[0], tvec.flatten()
        return dict(rotation=rot, translation=trans, rms_px=rms,
                    start=self._cell(seen.get(self.layout.start_id), rot, trans),
                    goal=self._cell(seen.get(self.layout.goal_id), rot, trans))

    def _cell(self, corners, rot, trans):
        """标记中心的视线与板平面求交，取最近的格子。"""
        if corners is None:
            return None
        ray = cv2.undistortPoints(corners.mean(0).reshape(1, 1, 2), self.k, self.d).flatten()
        direction = rot.T @ np.array([ray[0], ray[1], 1.0])
        origin = -rot.T @ trans
        if abs(direction[2]) < 1e-6:
            return None
        x, y = (origin - direction * origin[2] / direction[2])[:2] / self.layout.cell_size
        return (int(np.clip(round((N - 1) / 2 - y), 0, N - 1)), int(np.clip(round(x + (N - 1) / 2), 0, N - 1)))
