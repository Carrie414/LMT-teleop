"""渲染一张带 ArUco 的合成图像，检查位姿和起终点。"""
import numpy as np
import pytest

cv2 = pytest.importorskip('cv2')
from tactile_explorer.geometry import quat_to_matrix  # noqa: E402
from tactile_explorer.vision import BoardLocator, MarkerLayout  # noqa: E402

K = np.array([[900, 0, 640], [0, 900, 360], [0, 0, 1]], float)


def render(layout, rot, trans, hide=()):
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    centers = layout.corner_centers()
    centers[layout.start_id] = np.array([-0.08, 0.13, 0])   # 第 1 行第 1 列的上方
    centers[layout.goal_id] = np.array([0.08, -0.13, 0])    # 第 5 行第 5 列的下方
    img = np.full((720, 1280), 255, np.uint8)
    for i, c in centers.items():
        if i in hide:
            continue
        draw = getattr(cv2.aruco, 'generateImageMarker', None) or cv2.aruco.drawMarker  # 4.6 的旧名字
        tag = draw(d, i, 200)
        pts, _ = cv2.projectPoints(layout.marker_corners(c), cv2.Rodrigues(rot)[0], trans, K, None)
        h = cv2.getPerspectiveTransform(np.float32([[0, 0], [200, 0], [200, 200], [0, 200]]),
                                        np.float32(pts.reshape(4, 2)))
        warped = cv2.warpPerspective(tag, h, (1280, 720), borderValue=255)
        mask = cv2.warpPerspective(np.full_like(tag, 255), h, (1280, 720))
        img[mask > 127] = warped[mask > 127]
    return img


# 相机在板上方约 0.6 m 向下看（相机 z 朝板，y 朝下），带一点倾斜
ROT = quat_to_matrix([1, 0.05, 0.08, 0.06])
TRANS = np.array([0.02, -0.01, 0.6])


def test_locate():
    layout = MarkerLayout()
    found = BoardLocator(layout, K, []).locate(render(layout, ROT, TRANS))
    assert found['start'] == (0, 0) and found['goal'] == (4, 4)
    # 方案要求：格心误差小于格宽的 1/4
    for x in (-0.08, 0, 0.08):
        p = np.array([x, x, 0])
        err = np.linalg.norm((found['rotation'] @ p + found['translation']) - (ROT @ p + TRANS))
        assert err < layout.cell_size / 4
    assert found['rms_px'] < 1.0


def test_occlusion():
    layout = MarkerLayout()
    loc = BoardLocator(layout, K, [])
    assert loc.locate(render(layout, ROT, TRANS, hide=(10,)))['start'] == (0, 0)  # 挡住一个仍可用
    assert loc.locate(render(layout, ROT, TRANS, hide=(10, 11))) is None
    assert loc.locate(np.full((720, 1280), 255, np.uint8)) is None
