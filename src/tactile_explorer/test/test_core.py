"""不依赖 ROS 的单元测试：cd src/tactile_explorer && python3 -m pytest test"""
import json
import math

import numpy as np
import pytest

from tactile_explorer.calibration import compute_thresholds, evaluate
from tactile_explorer.geometry import BoardFrame, fit_rigid, matrix_to_quat, quat_to_matrix
from tactile_explorer.maps import load_board, random_board, verify
from tactile_explorer.offline_sim import DEFAULT_STIFFNESS, run_once
from tactile_explorer.planner import Action, Cell, Planner
from tactile_explorer.press import Phase, PressDetector, PressParams
from tactile_explorer.recorder import Recorder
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
    assert run_press(1.7).verdict is Cell.UNKNOWN
    r = run_press(60.0, speed=5)  # 极硬：分辨率不够，不给刚度数值
    assert r.verdict is Cell.HARD and r.stiffness is None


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


# ---------------- 完整探索 ----------------
def make_session(board, policy='A0'):
    return Session(Planner(board.start, board.goal, policy), PressDetector(PressParams()), 40.0)


def drive(session, board, k_of, limit=80):
    """自动操作者：严格按建议移动和按压。"""
    t = 0.0
    for _ in range(limit):
        if session.finished:
            return
        x, y = session.cell_center(session.advice.cell)
        if session.advice.action is Action.MOVE:
            for _ in range(100):
                session.update(t, x, y, 20.0, 0.0)
                t += 0.005
        else:
            for s in press_stream(k_of(session.advice.cell), x=x, y=y, t0=t, speed=10):
                session.update(*s)
                t = s[0] + 0.005
    raise AssertionError('没有在限定步数内结束')


@pytest.mark.parametrize('policy,presses', [('A0', 15), ('A1', 11), ('A2', 15)])
def test_full_session(tmp_path, policy, presses):
    board = load_board(2, 2, True)
    s = make_session(board, policy)
    drive(s, board, lambda c: 0.4 if board.is_soft(c) else 8.0)
    assert s.advice.action is Action.DONE and len(s.presses) == presses
    rec = Recorder(tmp_path, 'x')
    for p in s.presses:
        rec.press(p)
    result = rec.finish(s, {'note': '中文'}, board)
    assert result['correct'] and result['false_pass'] == [] and result['off_advice_presses'] == 0
    assert json.loads((rec.dir / 'result.json').read_text(encoding='utf-8'))['total_presses'] == presses


def test_repress_then_pending():
    board = load_board(2)
    s = make_session(board)
    first = s.advice.cell
    x, y = s.cell_center(first)
    for smp in press_stream(1.7, x=x, y=y):
        s.update(*smp)
    assert s.advice.cell == first and '复按' in s.advice_text()
    for smp in press_stream(1.7, x=x, y=y, t0=5):
        s.update(*smp)
    assert s.planner.cells[first] is Cell.PENDING and len(s.presses) == 2 and s.advice.cell != first


def test_off_advice_press_is_recorded():
    board = load_board(2)
    s = make_session(board)
    x, y = s.cell_center((4, 4))
    for smp in press_stream(8.0, x=x, y=y, speed=5):
        s.update(*smp)
    assert not s.presses[0].followed and s.planner.position == (0, 0)
    assert s.planner.cells[(4, 4)] is Cell.HARD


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


def test_calibration():
    rows = [('hard', k) for k in (6, 8, 10)] + [('soft', k) for k in (0.3, 0.4)] + [('soft_edge', 0.8)]
    lo, hi = compute_thresholds(rows)
    assert 0.8 < lo < hi < 6
    p = PressParams(k_soft_max=lo, k_hard_min=hi)
    assert evaluate(rows, p) == {'correct': 6, 'wrong': 0, 'uncertain': 0}
    assert evaluate([('hard', 0.3), ('soft', math.sqrt(lo * hi))], p) == {'correct': 0, 'wrong': 1, 'uncertain': 1}
    with pytest.raises(ValueError, match='重叠'):
        compute_thresholds(rows + [('soft_edge', 7)])


def test_verify_detects_false_pass():
    b = load_board(1)
    assert verify(b, {(0, 1): Cell.HARD}, [(0, 0), (0, 1)])[1] == [(0, 1)]
