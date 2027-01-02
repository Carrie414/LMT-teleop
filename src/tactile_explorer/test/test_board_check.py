"""视觉定位的验收、移板和门控。图像是渲染出来的，机器人位置是合成的；没有相机和真机。"""
import json
import sys

import numpy as np
import pytest
import yaml
from test_explorer_node import Msg, make_node, node_module  # noqa: F401

from tactile_explorer.board_check import (CHECK_CELLS, MoveWatch, cell_centers, check_extrinsics, check_intrinsics, evaluate,
                                          layout_report)
from tactile_explorer.geometry import BoardFrame, quat_to_matrix
from tactile_explorer.press import PressParams

FRAME = BoardFrame.from_yaw((0.5, 0.02, 0.11), -88.0)


def touch(error_mm=0.0, cells=CHECK_CELLS, where=0):
    """探头碰到的位置；第 where 个点沿板 x 方向偏 error_mm。"""
    centers = cell_centers(FRAME, 0.04)
    shift = FRAME.rotation[:, 0] * error_mm * 1e-3
    return [(c, centers[c] + (shift if i == where else 0)) for i, c in enumerate(cells)]


def test_centers_and_normal_in_the_robot_frame():
    centers = cell_centers(FRAME, 0.04)
    assert len(centers) == 25 and centers[2, 2] == pytest.approx([0.5, 0.02, 0.11])
    assert FRAME.to_board(centers[0, 4]) == pytest.approx([0.08, 0.08, 0])           # E1：右上角
    report = layout_report(FRAME, 0.04)
    assert report['normal'] == pytest.approx([0, 0, 1]) and report['centers']['E1'] == pytest.approx(list(centers[0, 4]))


@pytest.mark.parametrize('error,passed', [(0.0, True), (9.9, True), (10.0, False), (10.1, False), (25.0, False)])
def test_limit_is_strictly_below_a_quarter_cell(error, passed):
    """10.0 mm 也不通过：要求严格小于四分之一格。"""
    r = evaluate(FRAME, touch(error + (1e-9 if error == 10.0 else 0), where=3), 0.04, 0.005)
    assert r['passed'] is passed and r['max_error_mm'] == pytest.approx(error, abs=1e-6) and r['limit_mm'] == 10.0
    assert r['points'][3]['cell'] == [4, 4]


def test_every_point_is_required_and_the_probe_must_stay_inside():
    r = evaluate(FRAME, touch(cells=CHECK_CELLS[:4]), 0.04, 0.005)
    assert not r['passed'] and r['missing'] == [[4, 0]]
    assert evaluate(FRAME, [], 0.04, 0.005)['passed'] is False
    wide = evaluate(FRAME, touch(8.0), 0.04, 0.012)                                  # 探头太粗，会压到旁边的模块
    assert wide['max_error_mm'] < 10 and wide['edge_margin_mm'] < 0 and not wide['passed']


def test_occlusion_is_not_a_move():
    rot, trans = quat_to_matrix([1, 0, 0, 0]), np.array([0.0, 0.0, 0.6])
    same, moved = dict(rotation=rot, translation=trans), dict(rotation=rot, translation=trans + [0.01, 0, 0])
    w = MoveWatch(rot, trans)
    assert [w.update(v) for v in (same, None, None, same)] == ['ok', 'occluded', 'occluded', 'ok']
    assert [w.update(moved) for _ in range(9)][-1] == 'ok'                            # 短暂抖动不算
    assert w.update(same) == 'ok' and w.count == 0
    for _ in range(5):
        w.update(moved)
    w.update(None)                                                                   # 中途被挡住，计数不清零
    assert [w.update(moved) for _ in range(5)][-1] == 'moved' and w.update(same) == 'moved'    # 移动后必须重新定位
    turned = MoveWatch(rot, trans, frames=1)
    a = np.radians(3)
    spin = np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]])
    assert turned.update(dict(rotation=rot @ spin, translation=trans)) == 'moved'


def test_camera_files_are_checked():
    good = [900, 0, 640, 0, 905, 360, 0, 0, 1]
    assert check_intrinsics(good, 1280, 720) == ''
    assert '标定' in check_intrinsics([0] * 9, 1280, 720)
    assert '分辨率' in check_intrinsics(good, 640, 480) and '焦距' in check_intrinsics([900, 0, 640, 0, 500, 360, 0, 0, 1], 1280, 720)
    ok = dict(rotation=np.eye(3).flatten().tolist(), translation=[0.1, 0.2, 0.9], rms_m=0.002)
    r, t = check_extrinsics(ok, 0.01)
    assert r.shape == (3, 3) and t == pytest.approx([0.1, 0.2, 0.9])
    for change in (dict(rotation=(np.eye(3) * 2).tolist()), dict(rotation=np.diag([1, 1, -1]).tolist()),
                   dict(translation=[100, 200, 900]), dict(rms_m=0.02), dict(rms_m=float('nan'))):
        with pytest.raises(ValueError):
            check_extrinsics({**ok, **change}, 0.01)
    with pytest.raises(ValueError, match='缺少'):
        check_extrinsics({'rotation': ok['rotation'], 'translation': ok['translation']}, 0.01)


# ---------------- 探索节点的门控 ----------------
def status(state, passed):
    return Msg(data=json.dumps({'state': state, 'passed': passed, 'check': None, 'layout': None}))


def board_pose(x=0.5):
    return Msg(pose=Msg(position=Msg(x=x, y=0., z=0.4), orientation=Msg(x=0., y=0., z=-2 ** -0.5, w=2 ** -0.5)))


@pytest.fixture
def seeing(node_module, tmp_path, monkeypatch):  # noqa: F811
    node, fake, clock, feed = make_node(node_module, tmp_path, monkeypatch, use_vision=True, truth_map='2')
    node.on_board(board_pose())
    node.on_start_goal(Msg(data=[0, 0, 4, 4]))
    return node, fake, clock, feed


def test_no_game_before_the_board_is_checked(seeing):
    node, *_ = seeing
    assert node.session is None                                      # 定位好了，但还没有验收
    node.on_board_status(status('located', False))
    assert node.session is None and not node.on_reset(None, Msg()).success
    node.on_board_status(status('located', True))
    assert node.session is not None and node.frame.origin == pytest.approx([0.5, 0, 0.4])
    node.recorder.close()


def test_coordinates_never_change_during_a_game(seeing):
    node, fake, _, feed = seeing
    node.on_board_status(status('located', True))
    feed(fake.press(*node.session.cell_center((0, 1)), 8.0))
    node.on_board(board_pose(0.53))                                  # 又来了一个新位姿
    assert node.frame.origin[0] == pytest.approx(0.5)
    node.on_board_status(status('occluded', True))                   # 被手挡住：继续
    feed(fake.press(*node.session.cell_center((0, 2)), 8.0))
    assert node.session.press_count == 2 and node.session.events[-1][1] != 'hold'
    assert node.on_reset(None, Msg()).success and node.frame.origin[0] == pytest.approx(0.53)     # 下一局才用新坐标
    node.recorder.close()


def test_moved_board_pauses_until_a_new_game(seeing):
    node, fake, clock, feed = seeing
    node.on_board_status(status('located', True))
    feed(fake.press(*node.session.cell_center((0, 1)), 8.0))
    first, car = node.session, node.session.car
    node.on_board_status(status('moved', False))
    feed(fake.press(*node.session.cell_center((0, 2)), 8.0))
    feed(fake.idle(2.0))
    assert first.press_count == 1 and first.car == car and first.events[-1][1] == 'hold'
    answer = node.on_reset(None, Msg())
    assert not answer.success and '实验板被移动' in answer.message
    node.on_board_status(status('searching', False))
    node.on_board(board_pose(0.53))
    node.on_board_status(status('located', True))                    # 重新定位并验收通过
    feed(fake.idle(1.0))
    assert first.car == car and not first.finished                   # 旧的一局坐标已作废，不会自己恢复
    assert node.on_reset(None, Msg()).success and node.session is not first and node.frame.origin[0] == pytest.approx(0.53)
    feed(fake.press(*node.session.cell_center((0, 1)), 8.0))
    assert node.session.press_count == 1
    node.recorder.close()


# ---------------- 视觉节点：渲染图像从头走一遍 ----------------
def test_vision_node_end_to_end(node_module, tmp_path, monkeypatch):  # noqa: F811
    pytest.importorskip('cv2')
    from test_vision import K, ROT, TRANS, render
    for name, attrs in (('sensor_msgs', {}), ('sensor_msgs.msg', {n: type(n, (Msg,), {}) for n in ('CameraInfo', 'Image')})):
        m = type(sys)(name)
        m.__dict__.update(attrs)
        monkeypatch.setitem(sys.modules, name, m)
    fake_node = sys.modules['rclpy.node'].Node
    monkeypatch.setattr(fake_node, 'get_clock', lambda self: Msg(now=lambda: Msg(to_msg=lambda: 0)), raising=False)
    # 相机在基座系的位姿：随便取一个，检验变换链
    rb, tb = quat_to_matrix([0.9, 0.1, -0.2, 0.05]), np.array([0.6, 0.1, 0.8])
    (tmp_path / 'cam.yaml').write_text(yaml.safe_dump(dict(rotation=rb.flatten().tolist(), translation=tb.tolist(), rms_m=0.001)))
    monkeypatch.setattr(fake_node, 'overrides', dict(frames=3, extrinsics_file=str(tmp_path / 'cam.yaml'), probe_offset=0.08,
                                                     check_file=str(tmp_path / 'check.json'), surface_offset=0.03))
    monkeypatch.delitem(sys.modules, 'tactile_explorer.vision_node', raising=False)
    from tactile_explorer.vision_node import VisionNode
    node = VisionNode()

    def show(trans, **kw):
        img = render(node.layout, ROT, trans, **kw)
        node.on_image(Msg(encoding='mono8', height=720, width=1280, step=1280, data=img.tobytes()))

    def state():
        return json.loads(node.published['/board/status'][-1].data)
    node.on_info(Msg(k=K.flatten().tolist(), d=[0.0] * 5, width=1280, height=720))
    assert state()['state'] == 'searching' and not node.on_check_point(None, Msg()).success
    for _ in range(3):
        show(TRANS)
    r = rb @ ROT
    truth = BoardFrame(rb @ TRANS + tb + r[:, 2] * 0.03, r)
    assert state()['state'] == 'located' and not state()['passed']
    centers = state()['layout']['centers']
    want = cell_centers(truth, 0.04)
    assert max(np.linalg.norm(np.array(centers['ABCDE'[c] + str(r + 1)]) - want[r, c]) for r, c in want) < 0.01
    # 探头竖直向下，法兰在尖端上方 80 mm
    for i, cell in enumerate(CHECK_CELLS):
        x, y, z = want[cell]
        node.on_ee(Msg(pose=Msg(position=Msg(x=x, y=y, z=z + 0.08), orientation=Msg(x=1.0, y=0.0, z=0.0, w=0.0))))
        answer = node.on_check_point(None, Msg())
        assert answer.success and state()['passed'] is (i == 4)
    saved = json.loads((tmp_path / 'check.json').read_text(encoding='utf-8'))
    assert saved['passed'] and len(saved['points']) == 5 and saved['max_error_mm'] < 10
    show(TRANS, hide=(10, 11))
    assert state()['state'] == 'occluded' and state()['passed']
    for _ in range(10):
        show(TRANS + [0.02, 0, 0])
    assert state()['state'] == 'moved' and not state()['passed']
    assert node.on_relocate(None, Msg()).success and state()['state'] == 'searching' and state()['check'] is None
    sys.modules.pop('tactile_explorer.vision_node', None)




# ---------------- 从端参数核对 ----------------
def test_follower_and_explorer_must_use_the_same_parameters(node_module, tmp_path, monkeypatch):  # noqa: F811
    """真机和 Gazebo：没有给从端配置，或 k_hard、C0、参数版本不同，都不开局。"""
    params = PressParams(c0=0.05)
    conf = tmp_path / 'panda.conf'

    def start(text, **extra):
        conf.write_text(text, encoding='utf-8')
        return make_node(node_module, tmp_path / 'logs', monkeypatch, backend='panda',
                         **{'press.c0': 0.05, 'assist_conf': str(conf), **extra})[0]
    good = ''.join(f'{k} = {v}   # 说明\n' for k, v in params.assist_values().items())
    start(good).recorder.close()
    with pytest.raises(ValueError, match='需要 assist_conf'):
        start(good, assist_conf='')
    for old, new, word in (('assist_c0 = 0.05', 'assist_c0 = 0.0', 'assist_c0'), ('assist_k_hard = 3.0', '', 'assist_k_hard：从端是 没有写'),
                           (params.version(), 'abc', 'assist_param_version'), ('assist_max_depth = 8.0', 'assist_max_depth = 8 mm', 'max_depth')):
        with pytest.raises(ValueError, match=word):
            start(good.replace(old, new))
    with pytest.raises(ValueError, match='assist_param_version'):
        start(good, **{'press.max_slip': 5.0})              # 只改探索程序一边，也能发现
