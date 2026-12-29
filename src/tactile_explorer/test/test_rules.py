"""新规则的单元测试：逐级加力判定、最快路线、小车、冲突纠错和评分。"""
import csv
import json
import statistics

import pytest
from helpers import FakePress, levels_for

from tactile_explorer import experiment
from tactile_explorer.calibration import read_c0, read_presses
from tactile_explorer.maps import load_board, make_board, random_board, verify_run
from tactile_explorer.offline_sim import run_fast
from tactile_explorer.planner import Cell
from tactile_explorer.press import PressDetector, PressParams, Quality, Stop, judge_levels
from tactile_explorer.recorder import Recorder
from tactile_explorer.route_planner import RoutePlanner, all_routes, reference_run
from tactile_explorer.scoring import Reference, score
from tactile_explorer.session import Outcome, Session, fmt

DOC_ORDER = 'B1硬 B2软 C2硬 C1硬 D2硬 D3软 E3硬 E2硬 E4硬 E5硬'  # 方案 v3 第 5 页


# ---------------- 逐级加力判定 ----------------
def judge(k, c0=0.0, params=None):
    levels, stop, end = levels_for(k, c0)
    return judge_levels(levels, stop, params or PressParams(c0=c0), end)


@pytest.mark.parametrize('k,verdict', [(0.3, Cell.SOFT), (0.4, Cell.SOFT), (0.9, Cell.SOFT), (1.5, Cell.UNKNOWN),
                                       (2.8, Cell.UNKNOWN), (3.5, Cell.HARD), (8.0, Cell.HARD)])
def test_judge_linear(k, verdict):
    r = judge(k, c0=0.05)
    assert r.verdict is verdict and r.stiffness == pytest.approx(k, rel=1e-6) and r.quality is Quality.OK


def test_very_hard_is_passable_and_capped():
    for k in (20.0, 200.0, 1e6):
        r = judge(k)
        assert r.verdict is Cell.HARD and r.capped and r.stiffness_text() == '≥15'
    # 噪声让深度略微变小时也一样
    r = judge_levels([(1, 0), (2, 0.01), (3, -0.01)], Stop.HARD, PressParams())
    assert r.verdict is Cell.HARD and r.capped


def test_without_c0_hard_reads_low():
    levels, stop, end = levels_for(8.0, 0.05)
    assert judge_levels(levels, stop, PressParams(), end).stiffness == pytest.approx(1 / 0.175)


def test_sponge_over_block_is_not_soft():
    r = judge_levels([(1, 0), (2, 2.5), (3, 2.62), (4, 2.75)], Stop.HARD, PressParams())
    assert r.verdict is Cell.HARD and r.stiffness == pytest.approx(8, rel=0.05)
    # 压到最深处才开始变硬：不能判软
    r = judge_levels([(1, 0), (2, 3.0), (3, 7.5)], Stop.DEPTH, PressParams(), end=(4.5, 8.0))
    assert r.verdict is Cell.UNKNOWN


def test_stop_reasons():
    p = PressParams()
    for stop, quality in ((Stop.OPERATOR_LIFT, Quality.INVALID), (Stop.LOST_CONTACT, Quality.INVALID),
                          (Stop.FORCE_ABORT, Quality.FAULT), (Stop.FORCE_INVALID, Quality.FAULT),
                          (Stop.COMM_LOST, Quality.FAULT), (Stop.UNSETTLED, Quality.UNCERTAIN),
                          (Stop.TIMEOUT, Quality.UNCERTAIN)):
        r = judge_levels([(1, 0), (2, 0.1), (3, 0.2)], stop, p)
        assert r.verdict is Cell.UNKNOWN and r.quality is quality and r.stiffness is None
    assert judge_levels([], Stop.DEPTH, p).quality is Quality.UNCERTAIN
    assert judge_levels([(1, 0), (2, .1), (3, .2)], Stop.HARD, p, slip=20).quality is Quality.INVALID


# ---------------- 最快路线 ----------------
def test_routes_and_first_options():
    assert len(all_routes((0, 0), (4, 4))[0]) == 8512
    p = RoutePlanner((0, 0), (4, 4))
    assert {o.cell for o in p.options((0, 0))} == {(0, 1), (1, 0)}


def test_documented_example():
    """方案 v3：地图 2 按 10 次、8 步、约 53 秒；按过 B1、B2 后三条路线分别先按 C2、C1、A2。"""
    b = load_board(2)
    n, seconds, steps = reference_run(b)
    assert (n, steps) == (10, 8) and seconds == pytest.approx(53.1, abs=0.1)
    p = RoutePlanner(b.start, b.goal)
    p.cells[(0, 1)], p.cells[(1, 1)] = Cell.HARD, Cell.SOFT
    options = p.options((1, 1))
    assert [fmt(o.cell) for o in options] == ['C2', 'C1', 'A2'] and [o.unknown for o in options] == [7, 7, 8]
    assert [round(o.seconds) for o in options] == [38, 38, 42]


def test_random_maps_reach_goal():
    """平均次数与方案第 5 页一致，而且远少于全部扫描的 24 次。"""
    for n_soft, expect in ((6, 10.8), (8, 11.2), (10, 11.2)):
        runs = [run_fast(random_board(i, n_soft), None, None, None) for i in range(1000)]
        assert all(r['correct'] and r['false_pass'] == 0 for r in runs)
        assert statistics.mean(r['presses'] for r in runs) == pytest.approx(expect, abs=0.05)


def test_longer_route_is_accepted():
    """不要求最短：短路上有待确认格时改走长路并完成。"""
    b = load_board(2)
    p = RoutePlanner(b.start, b.goal)
    for cell in p.cells:
        p.cells[cell] = Cell.SOFT if b.is_soft(cell) else Cell.HARD
    p.cells[(1, 3)] = Cell.PENDING
    assert len(p.hard_path()) - 1 == 10


def test_pending_only_when_no_other_way():
    p = RoutePlanner((0, 0), (4, 4))
    p.cells[(0, 1)] = Cell.PENDING
    assert all((0, 1) not in o.route for o in p.options((0, 0)))
    p.cells[(1, 0)] = Cell.SOFT
    assert p.options((0, 0))[0].cell == (0, 1)
    p.exhausted.add((0, 1))
    assert p.options((0, 0)) == []


def test_make_board():
    assert make_board('random', 7, 6).rows == make_board('random', 7, 6).rows
    assert sum(r.count('1') for r in make_board('random', 7, 10).rows) == 10
    for bad in (('3',), ('random', 0, 20)):
        with pytest.raises(ValueError):
            make_board(*bad)


# ---------------- 完整一局 ----------------
def new_session(board, **kw):
    return Session(RoutePlanner(board.start, board.goal), PressDetector(PressParams()), 40.0, hazard=board.is_soft, **kw)


def do_press(s, fake, cell, k=None, **kw):
    out = []
    for frame in fake.press(*s.cell_center(cell), k, **kw):
        out += s.update(*frame)
    return out


def wait_end(s, fake, seconds=10):
    for frame in fake.idle(seconds):
        s.update(*frame)
        if s.finished:
            return


def test_full_game_matches_document(tmp_path):
    b = load_board(2)
    s, fake, order = new_session(b), FakePress(), []
    while s.target:
        cell = s.target
        do_press(s, fake, cell, 0.4 if b.is_soft(cell) else 8.0)
        order.append(f'{fmt(cell)}{"软" if b.is_soft(cell) else "硬"}')
    assert ' '.join(order) == DOC_ORDER
    wait_end(s, fake)
    assert s.outcome is Outcome.DONE and s.car == (4, 4) and s.advice_text().startswith('到达终点')
    rec = Recorder(tmp_path, 'x')
    for p in s.presses:
        rec.press(p)
    r = rec.finish(s, {'note': '中文'}, b)
    assert r['correct'] and r['total_presses'] == 10 and r['score']['presses'] == 20 and r['reference']['presses'] == 10
    assert json.loads((rec.dir / 'result.json').read_text(encoding='utf-8'))['board'] == 'map2_r0'
    levels = list(csv.DictReader(open(rec.dir / 'levels.csv', encoding='utf-8')))
    assert len({row['press'] for row in levels}) == 10


def test_player_may_ignore_advice():
    """玩家自由选格（甚至倒着按），仍能完成。"""
    b = load_board(2)
    s, fake = new_session(b), FakePress()
    for cell in ((4, 4), (3, 4), (2, 4), (1, 4), (1, 3), (1, 2), (0, 2), (0, 1)):
        do_press(s, fake, cell, 8.0)
    assert s.route and not s.presses[0].followed
    wait_end(s, fake)
    assert s.outcome is Outcome.DONE and len(s.presses) == 8


def test_car_moves_while_pressing_and_backs_out():
    b = load_board(2)
    s, fake = new_session(b), FakePress()
    do_press(s, fake, (0, 1), 8.0)
    for frame in fake.idle(1.0):
        s.update(*frame)
    assert s.car == (0, 1)
    do_press(s, fake, (1, 1), 0.4)
    do_press(s, fake, (0, 2), 0.4)
    for frame in fake.idle(2.0):
        s.update(*frame)
    assert s.car == (0, 0)          # B1 成了死路，退回起点


def test_retest_then_pending_then_other_way():
    s, fake = new_session(load_board(2)), FakePress()
    first = s.target
    do_press(s, fake, first, 1.7)
    assert s.target == first and '复测' in s.advice_text()
    do_press(s, fake, first, 1.7)
    assert s.planner.cells[first] is Cell.PENDING and all(first not in o.route for o in s.options)
    assert s.invalid == 0


def test_conflicting_readings_use_majority():
    s, fake = new_session(load_board(2)), FakePress()
    do_press(s, fake, (0, 1), 8.0)
    do_press(s, fake, (0, 1), 8.0)       # 相同读数：不变
    assert s.planner.cells[(0, 1)] is Cell.HARD
    s, fake = new_session(load_board(2)), FakePress()
    do_press(s, fake, (0, 1), 8.0)
    assert '相反' in do_press(s, fake, (0, 1), 0.4)[-1]
    assert s.planner.cells[(0, 1)] is Cell.PENDING and s.target == (0, 1)
    do_press(s, fake, (0, 1), 0.4)
    assert s.planner.cells[(0, 1)] is Cell.SOFT


def test_conflict_under_car_moves_it_away():
    s, fake = new_session(load_board(2)), FakePress()
    do_press(s, fake, (0, 1), 8.0)
    for frame in fake.idle(1.0):
        s.update(*frame)
    assert s.car == (0, 1)
    do_press(s, fake, (0, 1), 0.4)
    for frame in fake.idle(1.0):
        s.update(*frame)
    assert s.car == (0, 0)


def test_misjudged_cell_gets_car_stuck(tmp_path):
    b = load_board(2)
    s, fake = new_session(b), FakePress()
    do_press(s, fake, (0, 1), 8.0)
    do_press(s, fake, (1, 1), 8.0)       # B2 真实是软格，被误判为硬
    wait_end(s, fake)
    assert s.outcome is Outcome.STUCK and '陷车' in s.advice_text()
    r = Recorder(tmp_path).finish(s, truth=b)
    assert not r['correct'] and r['score'] is None and r['false_pass'] == [(1, 1)]


def test_invalid_fault_and_bounce(tmp_path):
    b = load_board(2)
    s, fake = new_session(b), FakePress()
    do_press(s, fake, s.target, 8.0, stop=Stop.OPERATOR_LIFT)
    do_press(s, fake, s.target, 8.0, slip=20.0)
    assert s.invalid == 2 and s.target == s.presses[0].recommended
    do_press(s, fake, s.target, 8.0, bounces=5)   # 弹跳不扣分
    assert s.invalid == 2 and s.planner.cells[(0, 1)] is Cell.HARD
    do_press(s, fake, s.target, stop=Stop.FORCE_ABORT)
    assert s.fault
    while s.target:
        do_press(s, fake, s.target, 0.4 if b.is_soft(s.target) else 8.0)
    wait_end(s, fake)
    r = Recorder(tmp_path).finish(s, truth=b)
    assert r['correct'] and r['score'] is None     # 保护中止：本轮无成绩


def test_no_path_timeout_and_outside():
    s, fake = new_session(load_board(2)), FakePress()
    for cell in ((0, 1), (1, 0)):
        do_press(s, fake, cell, 0.4)
    assert s.outcome is Outcome.NO_PATH
    s, fake = new_session(load_board(2), time_limit=1.0), FakePress()
    wait_end(s, fake)
    assert s.outcome is Outcome.TIMEOUT and s.seconds == pytest.approx(1.0, abs=0.02)
    s, fake = new_session(load_board(2)), FakePress()
    out = [m for frame in fake.press(500, 0, 8.0) for m in s.update(*frame)]
    assert '板外' in out[-1] and len(s.presses) == 1


def test_pressing_before_start_is_ignored():
    """程序启动时从端已有的旧结果不能算进这一局。"""
    s, fake = new_session(load_board(2)), FakePress()
    fake.id = 7
    for frame in fake.idle(0.1):
        s.update(*frame)
    assert s.presses == []


# ---------------- 评分 ----------------
def test_score_example():
    """方案第 4 页的例子：地图 2 用时 80 秒、按 12 次、无效 1 次。"""
    ref = Reference.of(load_board(2))
    r = score(80, 12, 1, ref)
    assert ref.presses == 10 and ref.seconds == pytest.approx(63.8, abs=0.1)
    assert (round(r.speed, 1), round(r.presses, 1), r.quality, r.total) == (47.8, 16.7, 18, 82)
    assert score(10, 5, 0, ref).total == 100 and score(80, 12, 50, ref).quality == 0


def test_verify_run_allows_longer():
    b = load_board(2)
    cells = {(r, c): Cell.SOFT if b.is_soft((r, c)) else Cell.HARD for r in range(5) for c in range(5)}
    long_way = [(0, 0), (1, 0), (2, 0), (3, 0), (4, 0), (4, 1), (4, 2), (3, 2), (3, 3), (3, 4), (4, 4)]
    assert verify_run(b, cells, long_way, True)[0] and not verify_run(b, cells, long_way[:-1], True)[0]


# ---------------- 标定 ----------------
def test_calibrate_recovers_c0_and_keeps_other_params(tmp_path):
    rows = [('steel', 1e9)] * 5 + [('hard', k) for k in (7, 8, 9)] + [('soft', k) for k in (0.38, 0.4, 0.42)]
    path = tmp_path / 'presses.csv'
    with open(path, 'w', encoding='utf-8', newline='') as f:
        w = csv.writer(f)
        w.writerow(['label', 'quality', 'stiffness', 'compliance'])
        for label, k in rows:
            w.writerow([label, 'ok', '', 1 / k + 0.05])
        w.writerow(['hard', 'invalid', '', ''])   # 无效按压被跳过
    assert read_c0(path) == pytest.approx(0.05, abs=1e-6)
    assert [k for _, k in read_presses(path, 0.05)] == pytest.approx([k for _, k in rows[5:]], rel=1e-3)
    experiment.main(['calibrate', str(path), '--out', str(tmp_path / 'press.yaml')])
    import yaml
    out = yaml.safe_load((tmp_path / 'press.yaml').read_text(encoding='utf-8'))
    assert set(out) == {'k_soft_max', 'k_hard_min', 'c0'} and 0.42 < out['k_soft_max'] < out['k_hard_min'] < 7
    experiment.main(['blind', str(path), '--params', str(tmp_path / 'press.yaml')])
