"""不依赖 ROS 的单元测试：cd src/tactile_explorer && python3 -m pytest test

这里是几何、标定、旧规则（A0–A2 对照）和旧按压方法；新规则见 test_rules.py。
"""
import math

import numpy as np
import pytest

from tactile_explorer.calibration import Inseparable, compute_thresholds
from tactile_explorer.geometry import BoardFrame, fit_rigid, matrix_to_quat, quat_to_matrix
from helpers import true_k
from tactile_explorer.maps import load_board, random_board, verify
from tactile_explorer.offline_sim import DEFAULT_STIFFNESS, run_once
from tactile_explorer.planner import Action, Cell, Planner
from tactile_explorer.press import Phase, PressDetector, PressParams
from tactile_explorer.route_planner import RoutePlanner
from tactile_explorer.session import Session


# ---------------- 规划 ----------------
def test_known_press_counts():
    """与独立实现的结果核对（方案 2 的四种布局）。"""
    expect = {(0, False): (9, 10, 11), (2, True): (15, 11, 15), (3, False): (20, 20, 20), (1, True): (10, 10, 14)}
    for (k, swap), counts in expect.items():
        for policy, n in zip(('A0', 'A1', 'A2'), counts):
            r = run_once(load_board(2, k, swap), policy, None, DEFAULT_STIFFNESS, PressParams())
            assert (r['presses'], r['correct'], r['false_pass']) == (n, 1, 0), (k, swap, policy)


def test_random_maps_always_correct_without_noise():
    for seed in range(300):
        for policy in ('A0', 'A1', 'A2'):
            r = run_once(random_board(seed), policy, None, DEFAULT_STIFFNESS, PressParams())
            assert r['correct'] and r['presses'] <= 24


def test_layouts_differ():
    assert load_board(2).rows != load_board(2, 2, True).rows
    assert load_board(2, 2, True).start == (0, 0)


def test_no_path_and_pending():
    p = Planner((0, 0), (4, 4))
    p.record((0, 1), Cell.SOFT)
    p.record((1, 0), Cell.SOFT)
    assert p.advise().action is Action.NO_PATH
    p = Planner((0, 0), (4, 4))
    p.record((0, 1), Cell.PENDING)
    assert p.advise().cell == (1, 0)      # 待确认格不推荐
    p.record((1, 0), Cell.SOFT)
    assert p.advise().action is Action.UNVERIFIED  # 不误报成功或无路


def test_pending_blocks_false_verification():
    """绕路打通了，但更短的路被待确认格挡住：不能宣称最短。"""
    p = Planner((0, 0), (0, 2))
    p.record((0, 1), Cell.PENDING)
    for c in ((1, 0), (1, 1), (1, 2), (0, 2)):
        p.cells[c] = Cell.HARD
    assert p.advise().action is Action.UNVERIFIED


def test_goal_must_be_pressed():
    p = Planner((0, 0), (0, 2))
    p.record((0, 1), Cell.HARD)
    assert p.advise().action is Action.PRESS and p.advise().cell == (0, 2)


def test_backtrack_one_step_and_illegal_move():
    p = Planner((0, 0), (4, 4))
    for c in ((0, 1), (0, 2), (0, 3), (0, 4)):
        p.record(c, Cell.HARD)
    p.record((1, 4), Cell.SOFT)
    a = p.advise()
    assert a.action is Action.MOVE and a.cell == (0, 3)
    with pytest.raises(ValueError):
        p.moved_to((0, 1))
    with pytest.raises(ValueError):
        p.moved_to((1, 4))


# ---------------- 按压 ----------------
def press_stream(k, target=6.0, depth_limit=20.0, speed=15.0, dt=0.005, noise=0.0, seed=0, x=0.0, y=0.0, t0=0.0):
    """悬空 -> 匀速压入 -> 抬起。返回 (t, x, y, 高度, 力)。"""
    rng, out, t, d, direction = np.random.default_rng(seed), [], t0, -5.0, 1
    while d > -6.0:
        f = max(0.0, k * d) + (noise * rng.normal() if noise else 0.0)
        out.append((t, x, y, -d, f))
        if direction > 0 and (k * d >= target or d >= depth_limit):
            direction = -3
        d += direction * speed * dt
        t += dt
    return out


def run_press(k, params=None, **kw):
    det = PressDetector(params or PressParams())
    results = [r for r in (det.update(*s) for s in press_stream(k, **kw)) if r]
    assert len(results) == 1 and det.phase is Phase.AIR
    return results[0]


def test_press_soft_hard_uncertain():
    r = run_press(0.4)
    assert r.verdict is Cell.SOFT and r.stiffness == pytest.approx(0.4, rel=0.03)
    r = run_press(6.0, speed=5)
    assert r.verdict is Cell.HARD and r.stiffness == pytest.approx(6.0, rel=0.05)
    assert run_press(1.7).verdict is Cell.MEDIUM
    assert run_press(1.1).verdict is run_press(2.75).verdict is Cell.UNKNOWN      # 两段复测区
    r = run_press(60.0, speed=1)  # 极硬且加载够慢：采样点足够，显示“≥15”
    assert r.verdict is Cell.HARD and r.capped
    r = run_press(60.0, speed=5)  # 极硬但压得快：只有几个采样点，不给结论
    assert r.verdict is Cell.UNKNOWN and '采样点' in r.reason


def test_press_noise():
    for seed in range(20):
        assert run_press(0.4, noise=0.05, seed=seed).verdict is Cell.SOFT
        assert run_press(8.0, noise=0.05, seed=seed, speed=5).verdict is Cell.HARD


def test_press_invalid_fast_slip():
    assert '无效' in run_press(0.4, target=1.0).reason
    assert '过快' in run_press(0.4, speed=200, dt=0.001).reason
    det, res = PressDetector(PressParams()), None
    for i, (t, x, y, h, f) in enumerate(press_stream(0.4)):
        res = det.update(t, max(0, -h) * 2, y, h, f) or res
    assert res.verdict is Cell.UNKNOWN and '滑动' in res.reason


def test_params_validation():
    with pytest.raises(ValueError):
        PressParams.from_dict({'k_soft_max': 5})
    with pytest.raises(ValueError):
        PressParams.from_dict({'typo': 1})


# ---------------- 旧按压方法接新规则（Gazebo 和真机接入逐级加力之前） ----------------
def make_session(board):
    return Session(RoutePlanner(board.start, board.goal), PressDetector(PressParams()), 40.0)


def test_stream_source_still_works():
    board = load_board(2)
    s, t = make_session(board), 0.0
    for _ in range(30):
        if not s.target:
            break
        cell = s.target
        x, y = s.cell_center(cell)
        for smp in press_stream(true_k(board, cell), x=x, y=y, t0=t, speed=10):
            s.update(*smp)
            t = smp[0] + 0.005
    assert s.route and len(s.presses) == 10


def test_cell_mapping():
    s = make_session(load_board(2))
    for r in range(5):
        for c in range(5):
            assert s.cell_at(*s.cell_center((r, c))) == (r, c)
    assert s.cell_at(101, 0) is None and s.cell_at(0, -101) is None


# ---------------- 几何与标定 ----------------
def test_geometry():
    f = BoardFrame.from_yaw((0.5, 0.0, 0.3), -90)
    # 右边一列在 -y，上面一行在 +x
    assert f.to_base((0.04, 0, 0)) == pytest.approx([0.5, -0.04, 0.3])
    assert f.to_base((0, 0.04, 0)) == pytest.approx([0.54, 0, 0.3])
    assert f.to_board(f.to_base((0.01, 0.02, 0.03))) == pytest.approx([0.01, 0.02, 0.03])
    assert f.normal_force((0, 0, 5)) == pytest.approx(5)
    assert quat_to_matrix(matrix_to_quat(f.rotation)) == pytest.approx(f.rotation)


def test_fit_rigid():
    rng = np.random.default_rng(1)
    r0, t0 = quat_to_matrix([0.3, -0.2, 0.5, 0.7]), np.array([0.1, 0.2, 0.9])
    pts = rng.normal(size=(5, 3))
    r, t, rms = fit_rigid(pts, pts @ r0.T + t0)
    assert r == pytest.approx(r0) and t == pytest.approx(t0) and rms < 1e-9
    with pytest.raises(ValueError):
        fit_rigid([[0, 0, 0], [1, 0, 0], [2, 0, 0]], [[0, 0, 0], [1, 0, 0], [2, 0, 0]])


def test_calibration_thresholds():
    rows = [('hard', k) for k in (6, 8, 10)] + [('soft', k) for k in (0.3, 0.35, 0.4)] + [('medium', k) for k in (1.5, 1.8, 2)]
    b = compute_thresholds(rows)
    assert 0.4 < b['k_soft_max'] < b['k_medium_min'] < 1.5 and 2 < b['k_medium_max'] < b['k_hard_min'] < 6
    PressParams(**b).validate()
    # 分不开时不给阈值，给出重叠的两类、实测范围和建议，而且不建议加大力
    for extra, pair in ((('medium', 7), '中、硬两类重叠'), (('soft', 1.6), '软、中两类重叠'), (('hard', 1.9), '中、硬两类重叠')):
        with pytest.raises(Inseparable, match=pair) as e:
            compute_thresholds([*rows, extra])
        assert set(e.value.ranges) == {'hard', 'medium', 'soft'} and '不要为此加大按压力' in str(e.value)
    with pytest.raises(ValueError, match='中 2/3'):            # 软格再多，也不能顶替中等
        compute_thresholds(rows[:-1] + [('soft', 0.4)] * 5)
    with pytest.raises(Inseparable, match='中、硬'):           # 中等也超过可测上限：只有下限，分不开
        compute_thresholds([r for r in rows if r[0] == 'soft'] + [('medium', 15.0)] * 3 + [('hard', 15.0)] * 3)


def test_verify_detects_false_pass():
    b = load_board(1)
    assert verify(b, {(0, 1): Cell.HARD}, [(0, 0), (0, 1)])[1] == [(0, 1)]
