"""新规则的单元测试：逐级加力判定、最快路线、小车、冲突纠错和评分。"""
import csv
import json
import math
import random
import statistics
from pathlib import Path

import pytest
from helpers import FakePress, levels_for

from tactile_explorer import experiment
from tactile_explorer.calibration import read_c0, read_presses
from tactile_explorer.maps import Board, load_board, make_board, random_board, verify_run
from tactile_explorer.offline_sim import reference_run, run_fast
from tactile_explorer.planner import Cell
from tactile_explorer.press import AssistState, PressDetector, PressParams, Quality, Stop, check_levels, judge_levels
from tactile_explorer.recorder import Recorder
from tactile_explorer.route_planner import CarSim, RoutePlanner, Times, all_routes
from tactile_explorer.scoring import SCORING_VERSION, optimal_reference, simulate_route, time_score
from tactile_explorer.session import Outcome, Session, fmt

DOC_ORDER = 'B1硬 B2软 C2硬 C1硬 D2硬 D3软 E3硬 E2硬 E4硬 E5硬'  # 方案 v6 第 6 页


# ---------------- 逐级加力判定 ----------------
def judge(k, c0=0.0, params=None):
    levels, stop, end = levels_for(k, c0)
    return judge_levels(levels, stop, params or PressParams(c0=c0), end)


@pytest.mark.parametrize('k,verdict', [(0.3, Cell.SOFT), (0.4, Cell.SOFT), (0.9, Cell.SOFT), (1.5, Cell.UNKNOWN),
                                       (2.8, Cell.UNKNOWN), (3.5, Cell.HARD), (8.0, Cell.HARD)])
def test_judge_linear(k, verdict):
    r = judge(k, c0=0.05)
    assert r.verdict is verdict and r.stiffness == pytest.approx(k, rel=1e-6) and r.quality is Quality.OK


def stream(samples):
    d = PressDetector(PressParams())
    return [v for v in (d.update(t, 0, 0, h, f) for t, h, f in samples) if v]


def ramp(height, n=25, force=lambda i: 1 + 0.2 * i):
    """n 个采样点的加载，最后离开。"""
    return [(i * 0.02, height(i), force(i)) for i in range(n)] + [(n * 0.02, 5.0, 0.0)]


NAN, INF = float('nan'), float('inf')


@pytest.mark.parametrize('samples', [
    [(0.0, 0, 1), (0.1, 0, 5), (0.2, 1, 0)],                          # 清单里的例子：只有两个点、零位移
    [(0.0, 0, 1), (0.1, -1e-4, 5), (0.2, 1, 0)],
    [(0.0, 0, 1), (0.01, -0.1, 3), (0.02, -0.2, 5), (0.03, 1, 0)],    # 位移正常但点太少
    ramp(lambda i: 0.0),                                              # 位置读数卡死
    ramp(lambda i: -0.001 * min(i, 4)),                               # 加载中途卡死
    ramp(lambda i: -0.4 * i, force=lambda i: 1.0),                    # 力读数卡死，一直压到最深
    ramp(lambda i: 0.05 * i),                                         # 反向位移
    ramp(lambda i: NAN if i == 7 else -0.001 * i), ramp(lambda i: INF if i == 7 else -0.001 * i),
    ramp(lambda i: -0.001 * i, force=lambda i: NAN if i == 7 else 1 + 0.2 * i)])
def test_old_detector_needs_real_evidence_for_hard(samples):
    r, = stream(samples)
    assert r.verdict is Cell.UNKNOWN and r.quality is Quality.INVALID
    assert r.effective_stiffness is None or math.isfinite(r.effective_stiffness)


def test_old_detector_accepts_very_hard_with_stable_loading():
    r, = stream(ramp(lambda i: -0.0005 * i))                          # 25 个点，压入 0.012 mm
    assert r.verdict is Cell.HARD and r.capped and r.stiffness_text() == '≥15'
    r, = stream(ramp(lambda i: -0.1 * i, n=5, force=lambda i: 1 + i))  # 恰好 5 个点且位移够大：10 N/mm
    assert r.verdict is Cell.HARD or r.quality is Quality.INVALID


def test_old_detector_waits_for_release_after_reset():
    d = PressDetector(PressParams())
    d.update(0, 0, 0, 0, 1.0)
    d.reset()                                                         # 数据中断，手还压着
    out = [d.update(1 + i * 0.02, 0, 0, -5 - 0.001 * i, 4 + 0.1 * i) for i in range(12)]
    assert not any(out) and d.phase.value == 'air'
    d.update(2, 0, 0, 5, 0.0)
    d.update(2.1, 0, 0, 0, 1.0)
    assert d.phase.value == 'loading'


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
                          (Stop.FORCE_ABORT, Quality.INVALID), (Stop.FORCE_INVALID, Quality.FAULT),
                          (Stop.COMM_LOST, Quality.FAULT), (Stop.UNLOAD_FAILED, Quality.FAULT), (Stop.UNSETTLED, Quality.UNCERTAIN),
                          (Stop.TIMEOUT, Quality.UNCERTAIN)):
        r = judge_levels([(1, 0), (2, 0.1), (3, 0.2)], stop, p)
        assert r.verdict is Cell.UNKNOWN and r.quality is quality and r.stiffness is None
    assert judge_levels([], Stop.DEPTH, p).quality is Quality.UNCERTAIN
    assert judge_levels([(1, 0), (2, .1), (3, .2)], Stop.HARD, p, slip=20).quality is Quality.INVALID


CASES = Path(__file__).resolve().parents[2] / 'teleop_common/test/press_cases.csv'


@pytest.mark.parametrize('line', [v for v in CASES.read_text(encoding='utf-8').splitlines() if v and v[0] != '#'])
def test_cases_shared_with_cpp(line):
    name, c0, want, points = line.split(',')
    levels = [tuple(float(v) for v in p.split(':')) for p in points.split()]
    p = PressParams(c0=float(c0))
    got = check_levels(levels, p)
    assert got.name.lower() == want, name
    # 即使从端误报 HARD 或 DEPTH，异常数据也不能得出软硬
    if want not in ('none', 'hard'):
        for stop in (Stop.HARD, Stop.DEPTH, Stop.MAX_FORCE):
            r = judge_levels(levels, stop, p, end=levels[-1])
            assert r.verdict is Cell.UNKNOWN and r.quality is Quality.INVALID and r.stiffness is None


@pytest.mark.parametrize('height,verdict,quality', [
    (lambda i: 0.1 * i, Cell.UNKNOWN, Quality.INVALID), (lambda i: float('nan'), Cell.UNKNOWN, Quality.INVALID),
    (lambda i: 0.0, Cell.UNKNOWN, Quality.INVALID), (lambda i: 1e-6 * (i % 2), Cell.HARD, Quality.OK)])
def test_old_detector_rejects_bad_depth(height, verdict, quality):
    d, results = PressDetector(PressParams()), []
    for i in range(30):
        results.append(d.update(i * 0.05, 0, 0, height(i) if i else 0.0, 0.5 + i * 0.2 if i < 25 else 0.0))
    r, = [v for v in results if v]
    assert r.verdict is verdict and r.quality is quality


# ---------------- 最快路线 ----------------
def test_routes_and_first_options():
    assert len(all_routes((0, 0), (4, 4))[0]) == 8512
    p = RoutePlanner((0, 0), (4, 4))
    assert {o.cell for o in p.options((0, 0))} == {(0, 1), (1, 0)}


def test_documented_example():
    """方案 v6：地图 2 按 10 次、8 步、约 50 秒；按过 B1、B2 后三条路线分别先按 C2、C1、A2。"""
    b = load_board(2)
    n, seconds, steps = reference_run(b)
    assert (n, steps) == (10, 8) and seconds == pytest.approx(49.6, abs=0.1)
    p = RoutePlanner(b.start, b.goal)
    p.cells[(0, 1)], p.cells[(1, 1)] = Cell.HARD, Cell.SOFT
    options = p.options((1, 1), (0, 1))
    assert [fmt(o.cell) for o in options] == ['C2', 'C1', 'A2'] and [o.unknown for o in options] == [7, 7, 8]
    assert [round(o.seconds) for o in options] == [34, 34, 39]


def test_random_maps_reach_goal():
    """每个软格数取前 200 张地图（1000 张的结果见方案第 6 页）。远少于全部扫描的 24 次。"""
    for n_soft, expect in ((6, 10.86), (8, 11.17), (10, 11.09)):
        runs = [run_fast(random_board(i, n_soft), None, None, None) for i in range(200)]
        assert all(r['correct'] and r['false_pass'] == 0 for r in runs)
        assert statistics.mean(r['presses'] for r in runs) == pytest.approx(expect, abs=0.05)


def time_left(p, probe, car):
    """按首选路线真的走一遍（路线上全是硬格），返回小车到达用时。"""
    route, clock, sim = p.options(probe, car)[0].route, 0.0, CarSim(p)
    sim.cell = car
    while True:
        todo = [c for c in route if not p.is_hard(c)]
        if not todo:
            return clock + sim.finish()
        cell = min(todo, key=lambda c: (math.dist(c, probe), c))
        spent = math.dist(cell, probe) * p.times.travel + p.times.press
        sim.advance(route, spent)
        clock, probe = clock + spent, cell
        p.cells[cell] = Cell.HARD


def test_estimate_matches_what_really_happens():
    """估时与实际推演一致：从小车当前位置算，小车和探头同时动，换路线算上折返。"""
    hard = [(0, 1), (0, 2), (0, 3), (0, 4)]
    for extra, car in (([], (0, 0)), (hard, (0, 4)), (hard, (0, 2))):
        for slow in (0.5, 3.0):                      # 小车很慢时折返时间才看得出来
            p = RoutePlanner((0, 0), (4, 4), Times(car=slow))
            for c in extra:
                p.cells[c] = Cell.HARD
            p.cells[(1, 3)] = p.cells[(1, 4)] = Cell.SOFT if extra else Cell.UNKNOWN
            guess = p.options((1, 4), car)[0].seconds
            assert guess == pytest.approx(time_left(p, (1, 4), car), abs=slow)


def test_detour_returns_to_the_fork_not_to_the_start():
    """A5 一侧只差终点，小车在 E1：退回到岔路口的时间要算进去，而且不必回起点。"""
    p = RoutePlanner((0, 0), (4, 4), Times(press=0.1, car=1.0, travel=0.1))
    for c in ((0, 1), (0, 2), (0, 3), (1, 1), (2, 1), (3, 1), (4, 1), (4, 2), (4, 3)):
        p.cells[c] = Cell.HARD
    for c in ((1, 2), (1, 3), (0, 4)):
        p.cells[c] = Cell.SOFT
    near = p.options((4, 4), (0, 1))[0].seconds
    far = p.options((4, 4), (0, 3))[0].seconds
    assert near == pytest.approx(7, abs=0.2) and far - near == pytest.approx(2)   # D1 退回 B1 多 2 步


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


# ---------------- 候选路线数量 ----------------
def test_route_counts_on_map_2():
    p = RoutePlanner((0, 0), (4, 4))
    s = p.stats()
    assert (s.total, s.remaining, s.eliminated, s.active, s.verified) == (8512, 8512, 0, 8512, 0)
    seen = []
    for cell, state in (((0, 1), Cell.HARD), ((1, 1), Cell.SOFT), ((1, 2), Cell.HARD), ((0, 2), Cell.HARD),
                        ((1, 3), Cell.HARD), ((2, 3), Cell.SOFT)):
        p.cells[cell] = state
        s = p.stats()
        assert s.remaining + s.eliminated == s.total
        seen.append((s.remaining, s.newly_eliminated))
    assert seen == [(8512, 0), (1512, 7000), (1512, 0), (1512, 0), (1512, 0), (326, 1186)]
    assert p.stats().newly_eliminated == 0                      # 地图没变：不重复报告
    for cell in ((1, 4), (2, 4), (3, 4), (4, 4)):
        p.cells[cell] = Cell.HARD
    s = p.stats()
    assert s.verified == 1 and s.remaining == 326               # 完成时不必排除到只剩一条


def test_route_counts_pending_and_restored():
    p = RoutePlanner((0, 0), (4, 4))
    p.stats()
    p.cells[(1, 1)] = Cell.PENDING
    s = p.stats()
    assert s.remaining == 8512 and s.active == 1512             # 待确认：理论上仍可能，但不参与推荐
    p.cells[(1, 1)] = Cell.SOFT
    assert p.stats().newly_eliminated == 7000
    p.cells[(1, 1)] = Cell.HARD                                 # 复测纠错
    s = p.stats()
    assert (s.remaining, s.newly_eliminated, s.restored) == (8512, 0, 7000)
    p.cells[(0, 1)], p.cells[(1, 0)] = Cell.PENDING, Cell.SOFT
    assert 0 < p.stats().active == p.stats().remaining          # 只剩待确认格能走时，它参与推荐
    p.exhausted.add((0, 1))
    assert p.stats().active == 0


def test_route_counts_are_cached(monkeypatch):
    s, fake = new_session(load_board(2)), FakePress()
    calls = []
    original = RoutePlanner._without
    monkeypatch.setattr(RoutePlanner, '_without', lambda self, b: calls.append(1) or original(self, b))
    for frame in fake.idle(5):
        s.update(*frame)
        s.routes.to_dict()
    assert calls == []                                          # 地图没变时，逐帧更新不做任何路线计算


def test_session_reports_conflict_restoring_routes():
    s, fake = real_session(), FakePress()
    do_press(s, fake, (1, 1), 0.4)
    assert (s.routes.remaining, s.routes.newly_eliminated) == (1512, 7000)
    do_press(s, fake, (1, 1), 8.0)                              # 读数相反 -> 待确认，路线恢复为“可能”
    assert s.planner.cells[(1, 1)] is Cell.PENDING and s.routes.remaining == 8512 and s.routes.restored == 7000
    do_press(s, fake, (1, 1), 8.0)
    assert s.planner.cells[(1, 1)] is Cell.HARD and s.routes.remaining == 8512
    assert [p.routes.restored for p in s.presses] == [0, 7000, 0]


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
    assert r['correct'] and r['actual_presses'] == 10 and r['optimal_presses'] == 8 and r['optimal_path_length'] == 8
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
    assert s.car == (0, 0) and s.outcome is Outcome.RUNNING and s.target == (0, 1)


def test_misjudged_cell_gets_car_stuck(tmp_path):
    b = load_board(2)
    s, fake = new_session(b), FakePress()
    do_press(s, fake, (0, 1), 8.0)
    do_press(s, fake, (1, 1), 8.0)       # B2 真实是软格，被误判为硬
    wait_end(s, fake)
    assert s.outcome is Outcome.STUCK and '陷车' in s.advice_text()
    r = Recorder(tmp_path).finish(s, truth=b)
    assert not r['correct'] and r['score'] is None and r['false_pass'] == [(1, 1)]


def finish_game(s, fake, b):
    while s.target:
        do_press(s, fake, s.target, 0.4 if b.is_soft(s.target) else 8.0)
    wait_end(s, fake)


def test_operator_mistakes_are_counted_and_bounce_is_not():
    b = load_board(2)
    s, fake = new_session(b), FakePress()
    do_press(s, fake, s.target, 8.0, stop=Stop.OPERATOR_LIFT)
    do_press(s, fake, s.target, 8.0, slip=20.0)
    assert s.invalid == s.mistakes == 2 and s.target == s.presses[0].recommended and s.paused is None
    do_press(s, fake, s.target, 8.0, bounces=5)
    assert s.mistakes == 2 and s.planner.cells[(0, 1)] is Cell.HARD


@pytest.mark.parametrize('stop,quality', [(Stop.FORCE_ABORT, Quality.INVALID), (Stop.FORCE_INVALID, Quality.FAULT),
                                          (Stop.COMM_LOST, Quality.FAULT), (Stop.UNLOAD_FAILED, Quality.FAULT)])
def test_one_failed_press_does_not_end_the_game(tmp_path, stop, quality):
    """超力、力信号失效、通信中断：暂停；恢复后接着玩，地图、路线、小车和计时都保留，仍有成绩。"""
    b = load_board(2)
    s, fake = new_session(b), FakePress()
    do_press(s, fake, (0, 1), 8.0)
    for frame in fake.idle(1):
        s.update(*frame)
    cells, car, start = dict(s.planner.cells), s.car, s.t_start
    assert car == (0, 1)
    cell = s.target
    said = do_press(s, fake, cell, stop=stop)
    assert s.presses[-1].result.quality is quality
    assert not any('请重按' in m or '测量完成' in m for m in said)
    assert s.outcome is Outcome.RUNNING and s.paused and s.advice_text().startswith('已暂停')
    assert dict(s.planner.cells) == cells and s.car == car and s.target == cell
    said = [m for frame in fake.idle(0.02) for m in s.update(*frame)]      # 从端恢复到自由移动
    assert said == ['已恢复正常，可以重新按压'] and s.paused is None and s.advice_text().startswith('请按压')
    finish_game(s, fake, b)
    r = Recorder(tmp_path).finish(s, truth=b)
    assert s.t_start == start and r['correct'] and r['actual_presses'] == 11
    assert r['score'] == time_score(s.seconds, r['optimal_time'])


def test_robot_stop_ends_the_game(tmp_path):
    b = load_board(2)
    s, fake = new_session(b), FakePress()
    do_press(s, fake, (0, 1), 8.0)
    s.update(*fake.frame(0, 0, 5, 0, AssistState.LOAD, 1, Stop.ROBOT_STOP))
    assert s.outcome is Outcome.FAULT and '人工检查' in s.advice_text()
    assert do_press(s, fake, (1, 1), 8.0) == [] and len(s.presses) == 1       # 不能接着按
    assert Recorder(tmp_path).finish(s, truth=b)['score'] is None


@pytest.mark.parametrize('state,word', [(AssistState.HOLD_COMM, '通信中断'), (AssistState.HOLD_SENSOR, '数据失效')])
def test_fault_between_presses_pauses(state, word):
    s, fake = new_session(load_board(2)), FakePress()
    drive(s, fake, ((0, 1), 8.0))
    said = [m for _ in range(5) for m in s.update(*fake.frame(0, 0, 20, 0, state, 1))]
    assert len(said) == 1 and word in said[0] and s.faults == 1 and s.advice_text().startswith('已暂停')
    said = [m for frame in fake.idle(0.02) for m in s.update(*frame)]
    assert said == ['已恢复正常，可以重新按压'] and len(s.presses) == 1


def test_display_loses_data_during_a_press():
    """显示端断线期间按了格子：不能把结果记到恢复时探头所在的格子上。"""
    b1, c1 = (0, 1), (0, 2)
    s, fake = new_session(load_board(2)), FakePress()
    drive(s, fake, ((1, 0), 8.0))
    frames = list(fake.press(*s.cell_center(b1), 8.0))
    x, y = s.cell_center(c1)
    said = s.update(frames[-1][0], x, y, *frames[-1][3:])              # 整次按压都没看到
    assert any('断线' in m and '重新按压' in m for m in said)
    assert s.planner.cells[b1] is s.planner.cells[c1] is Cell.UNKNOWN and s.presses[-1].cell is None
    assert len(s.presses) == 2 and s.press_count == 1 and s.invalid == 0             # 断线不是玩家的错，不计次数
    for _ in range(2):                                                 # 又错过两次完整的按压
        list(fake.press(*s.cell_center(b1), 8.0))
    said = [m for frame in fake.idle(0.02) for m in s.update(*frame)]
    assert len(s.presses) == 4 and s.press_count == 1 and all(p.cell is None for p in s.presses[1:])
    frames = list(fake.press(*s.cell_center(b1), 8.0))                 # 看到接触，之后断线：位置可信
    s.update(*frames[4])
    s.update(frames[-1][0], x, y, *frames[-1][3:])
    assert s.planner.cells[b1] is Cell.HARD and s.planner.cells[c1] is Cell.UNKNOWN


def test_lost_presses_are_all_recorded(tmp_path):
    """一帧发现错过 3 次按压：CSV 也必须多 3 条，并与 result.json 一致。"""
    s, fake, rec = new_session(load_board(2)), FakePress(), Recorder(tmp_path)
    for frame in fake.press(*s.cell_center((0, 1)), 8.0):
        s.update(*frame)
        rec.sync(s)
    for _ in range(3):
        list(fake.press(*s.cell_center((1, 0)), 8.0))
    count = len(s.presses)
    s.update(*next(iter(fake.idle(0.01))))
    assert len(s.presses) == count + 3
    rec.sync(s)
    do_press(s, fake, (0, 2), 8.0)                              # 没有 sync：finish() 会补上
    r = rec.finish(s, truth=load_board(2))
    rows = list(csv.DictReader(open(rec.dir / 'presses.csv', encoding='utf-8')))
    levels = list(csv.DictReader(open(rec.dir / 'levels.csv', encoding='utf-8')))
    assert [int(v['index']) for v in rows] == [1, 2, 3, 4, 5]
    assert sum(v['counted'] == '1' for v in rows) == r['actual_presses'] == 2
    assert sum(v['counted'] == '0' for v in rows) == r['lost_presses'] == 3 and r['invalid_presses'] == 0
    assert {v['press'] for v in levels} == {'1', '5'}


def test_follower_restart_does_not_swallow_presses():
    s, fake = new_session(load_board(2)), FakePress()
    drive(s, fake, ((0, 1), 8.0), ((1, 0), 8.0))
    fake.id = 0                                                        # 重启后按压编号从头开始
    said = drive(s, fake, ((0, 2), 8.0))
    assert len(s.presses) == 3 and s.planner.cells[(0, 2)] is Cell.HARD and not any('没有停止原因' in m for m in said)


def one_step_from_goal():
    """路线已打通，小车停在 E4，下一帧就会开进终点 E5。"""
    s, fake = real_session(), FakePress()
    trail = [(0, 0), (0, 1), (0, 2), (1, 2), (1, 3), (1, 4), (2, 4), (3, 4)]
    for cell in (*trail, (4, 4)):
        s.planner.cells[cell] = Cell.HARD
    s.update(*fake.frame(0, 0, 20, 0, AssistState.FREE, 0))
    s._refresh()
    s.car, s.car_trail = trail[-1], list(trail)
    return s, fake


def must_stay(s, fake, outcome):
    """结局、结束时间和小车位置都不再改变。"""
    assert s.outcome is outcome and s.car == (3, 4) and s.planner.goal not in s.car_trail
    end = s.t_end
    s._drive(end + 10)                       # 直接调用也不能覆盖
    s._finish(end + 10, Outcome.DONE)
    s.tick(end + 1000)
    s.robot_stop(end + 1000)
    wait_end(s, fake)
    assert (s.outcome, s.t_end, s.car) == (outcome, end, (3, 4))


@pytest.mark.parametrize('late,outcome', [(-0.01, Outcome.DONE), (0.0, Outcome.TIMEOUT), (0.01, Outcome.TIMEOUT),
                                          (1.0, Outcome.TIMEOUT)])
def test_time_limit_is_checked_before_arrival(tmp_path, late, outcome):
    """这一帧小车本来会到终点：差 0.01 s 到上限算成功，到了上限就是超时。"""
    s, fake = one_step_from_goal()
    s.update(s.t_start + s.time_limit + late, *fake.frame(0, 0, 20, 0, AssistState.FREE, 0)[1:])
    assert s.outcome is outcome
    if outcome is Outcome.TIMEOUT:
        must_stay(s, fake, outcome)
        assert Recorder(tmp_path).finish(s, truth=load_board(2))['score'] is None


def test_robot_stop_wins_over_timeout_in_the_same_frame():
    s, fake = one_step_from_goal()
    s.update(s.t_start + s.time_limit + 1, *fake.frame(0, 0, 5, 0, AssistState.LOAD, 0, Stop.ROBOT_STOP)[1:])
    must_stay(s, fake, Outcome.FAULT)


def test_control_case_reaches_goal_in_one_frame():
    s, fake = one_step_from_goal()
    fake.t += 5
    s.update(*fake.frame(0, 0, 20, 0, AssistState.FREE, 0))
    assert s.outcome is Outcome.DONE and s.car == (4, 4)     # 没有故障时，这一帧确实会到终点


def test_robot_stop_wins_over_arrival_in_the_same_frame(tmp_path):
    s, fake = one_step_from_goal()
    fake.t += 5
    s.update(*fake.frame(0, 0, 5, 0, AssistState.LOAD, 0, Stop.ROBOT_STOP))
    must_stay(s, fake, Outcome.FAULT)
    r = Recorder(tmp_path).finish(s, truth=load_board(2))
    assert r['outcome'] == 'fault' and not r['correct'] and r['score'] is None


@pytest.mark.parametrize('k,outcome', [(0.4, Outcome.FALSE_PASS), (1.8, Outcome.CUT_OFF)])
def test_failed_retest_wins_over_arrival_in_the_same_frame(k, outcome):
    """走过的 B1 正在复测，得出结论的那一帧小车也到了移动时刻。"""
    s, fake = one_step_from_goal()
    s.planner.cells[(0, 1)] = Cell.PENDING
    s._conflicts.add((0, 1))
    s._readings[(0, 1)] = [Cell.HARD, Cell.SOFT]
    if outcome is Outcome.CUT_OFF:
        s.planner.cells[(4, 4)] = Cell.UNKNOWN      # 前方没有确认的路，退路又断开
    s._refresh()
    *before, last = [f for f in fake.press(*s.cell_center((0, 1)), k)][:-2]
    for frame in before:
        s._car_time = frame[0]                      # 之前的帧小车都还没到移动时刻
        s.update(*frame)
    assert s.outcome is Outcome.RUNNING
    s._car_time = 0.0
    s.route = [(3, 4), (4, 4)]                      # 旧路线还留着
    s.update(*last)
    must_stay(s, fake, outcome)


PAUSES = [(AssistState.WAIT_HAND, stop) for stop in (Stop.FORCE_ABORT, Stop.FORCE_INVALID, Stop.COMM_LOST,
                                                     Stop.BAD_DATA, Stop.UNLOAD_FAILED)]
PAUSES += [(AssistState.HOLD_COMM, Stop.NONE), (AssistState.HOLD_SENSOR, Stop.NONE)]


@pytest.mark.parametrize('state,stop', PAUSES)
def test_car_stands_still_while_paused(state, stop):
    """离终点只差一步时暂停：小车不动、不能完成，计时继续；恢复后等满一步才走。"""
    s, fake = one_step_from_goal()
    x, y = s.cell_center((4, 4))
    if state is AssistState.WAIT_HAND:
        s.update(*fake.frame(x, y, 0, 1, AssistState.SETTLE, 0))
        fake.id = 1
        s.update(*fake.frame(x, y, 0, 3, AssistState.LOAD, 0))
        cells = dict(s.planner.cells)
        for _ in range(400):                                  # 中止后正在卸载 2 s，还没有出结果，小车就要停
            s.update(*fake.frame(x, y, 0, 3, AssistState.UNLOAD, 0, stop))
        assert s.car == (3, 4) and s.outcome is Outcome.RUNNING
    else:
        cells = dict(s.planner.cells)
    for _ in range(2000):                                     # 保持等待 10 s
        s.update(*fake.frame(x, y, 10, 0, state, fake.id, stop))
    assert s.paused and s.advice_text().startswith('已暂停')
    assert s.car == (3, 4) and s.outcome is Outcome.RUNNING and dict(s.planner.cells) == cells
    resumed = fake.t
    while not s.finished:
        s.update(*fake.frame(x, y, 20, 0, AssistState.FREE, fake.id, stop))
    assert s.outcome is Outcome.DONE and s.seconds > 10
    assert s.t_end - resumed == pytest.approx(s.planner.times.car, abs=0.02)


def test_time_limit_still_counts_while_paused():
    s, fake = one_step_from_goal()
    s.time_limit = 5.0
    for _ in range(1200):
        s.update(*fake.frame(0, 0, 10, 0, AssistState.HOLD_COMM, 0))
    assert s.outcome is Outcome.TIMEOUT and s.car == (3, 4) and s.seconds == pytest.approx(5.0, abs=0.02)


def test_arrival_is_not_overwritten_by_a_later_stop():
    s, fake = one_step_from_goal()
    fake.t += 5
    s.update(*fake.frame(0, 0, 20, 0, AssistState.FREE, 0))
    s.robot_stop(s.t_end + 1)
    assert s.outcome is Outcome.DONE                 # 已经到达之后才急停，成绩有效


def test_repeated_failures_ask_for_a_check():
    s, fake = new_session(load_board(2)), FakePress()
    for n, stop in enumerate((Stop.DEPTH_REVERSED, Stop.OVER_CORRECTED, Stop.FORCE_ABORT), start=1):
        said = do_press(s, fake, (1, 0), stop=stop)
        assert any('停下检查' in m for m in said) is (n == 3)
        assert s.planner.cells[(1, 0)] is Cell.UNKNOWN and s.target == (1, 0) and s.car == (0, 0)
    assert s.invalid == 3 and s.mistakes == 0   # 不是操作造成的
    do_press(s, fake, (1, 0), 8.0)
    assert s.planner.cells[(1, 0)] is Cell.HARD
    do_press(s, fake, (1, 0), stop=Stop.BAD_DATA)             # 已确认的格子保持原判断
    assert s.planner.cells[(1, 0)] is Cell.HARD


def drive(s, fake, *presses):
    """依次按压 (格子, 刚度)，每次之后留时间给小车走；返回全部提示。"""
    said = []
    for cell, k in presses:
        said += do_press(s, fake, cell, k)
        for frame in fake.idle(1.2):
            said += s.update(*frame)
    return said


A2_DOWN = [((r, 0), 8.0) for r in range(1, 5)]
BOTTOM = [((4, c), 8.0) for c in range(1, 5)]


def real_session():
    """真机：没有真值可查，只能靠复测发现误判。"""
    s = new_session(load_board(2))
    s.hazard = None
    return s


def test_cell_already_driven_over_turns_soft(tmp_path):
    """小车走过 B1 到 C1，B1 复测确认是软格：当场失败并记录误通行，不会一直等到超时。"""
    s, fake = real_session(), FakePress()
    drive(s, fake, ((0, 1), 8.0), ((0, 2), 8.0), ((0, 1), 0.4))
    assert s.car == (0, 2) and s.target == (0, 1) and s.outcome is Outcome.RUNNING   # 等复测
    drive(s, fake, ((0, 1), 0.4))
    assert s.outcome is Outcome.FALSE_PASS and s.passed_soft == [(0, 1)] and 'B1' in s.advice_text()
    r = Recorder(tmp_path).finish(s)
    assert r['outcome'] == 'false_pass' and r['passed_soft'] == [(0, 1)]


def test_driven_cell_confirmed_hard_goes_on():
    s, fake = real_session(), FakePress()
    drive(s, fake, ((0, 1), 8.0), ((0, 2), 8.0), ((0, 1), 0.4), ((1, 2), 8.0))
    assert s.car == (0, 2) and s.target == (0, 1)       # 没复测之前，按别的格子小车也不走
    drive(s, fake, ((0, 1), 8.0))
    assert s.outcome is Outcome.RUNNING and s.car == (1, 2) and s.target != (0, 1)


def test_doubt_is_settled_before_using_a_complete_route():
    """路线从另一侧打通的同时，小车走过的格子有矛盾：先复测，不会没有推荐又不动。"""
    s, fake = real_session(), FakePress()
    drive(s, fake, ((0, 1), 8.0), ((0, 2), 8.0), ((0, 1), 0.4), *A2_DOWN, *BOTTOM)
    assert s.outcome is Outcome.RUNNING and s.target == (0, 1) and s.car == (0, 2) and s.route is None
    drive(s, fake, ((0, 1), 8.0))
    wait_end(s, fake)
    assert s.outcome is Outcome.DONE and s.car == (4, 4)


def test_unconfirmable_cell_behind_the_car():
    """复测后仍不能确认：小车前方有确认的路就继续，没有就明确失败。"""
    first = [((0, 1), 8.0), ((0, 2), 8.0), ((0, 1), 0.4)]
    s, fake = real_session(), FakePress()
    drive(s, fake, *first, *A2_DOWN, *BOTTOM, ((0, 1), 1.8))
    assert s.outcome is Outcome.CUT_OFF and '退路断开' in s.advice_text() and s.passed_soft == []
    s, fake = real_session(), FakePress()
    drive(s, fake, *first, *(((r, 2), 8.0) for r in range(1, 5)), ((4, 3), 8.0), ((4, 4), 8.0), ((0, 1), 1.8))
    wait_end(s, fake)
    assert s.outcome is Outcome.DONE


@pytest.mark.parametrize('seed', range(60))
def test_never_stuck_without_advice(seed):
    """随机误读 + 玩家随机复查：任何时候要么有推荐，要么小车能自己走完。"""
    rng, b = random.Random(seed), random_board(seed, 8)
    s, fake = new_session(b), FakePress()
    s.hazard = None
    for _ in range(100):
        if s.finished:
            break
        if s.target is None:
            wait_end(s, fake, 12)
            assert s.finished, f'没有推荐，小车停在 {fmt(s.car)}'
            break
        known = [c for c, v in s.planner.cells.items() if v in (Cell.HARD, Cell.SOFT) and c != b.start]
        cell = rng.choice(known) if known and rng.random() < 0.35 else s.target
        wrong, k = rng.random(), 0.4 if b.is_soft(cell) else 8.0
        do_press(s, fake, cell, 1.8 if wrong < 0.12 else (8.4 - k if wrong < 0.3 else k))
        for frame in fake.idle(rng.choice([0.1, 1, 2])):
            s.update(*frame)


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
    """地图 2：理想用时按最短路线逐格推演；得分 = 100 × 理想用时 / 实际用时。"""
    ref = optimal_reference(load_board(2))
    assert '-'.join(map(fmt, ref.path)) == 'A1-B1-C1-C2-D2-E2-E3-E4-E5'
    assert (ref.length, ref.presses) == (8, 8) and ref.seconds == pytest.approx(38.9)
    assert [time_score(t, ref.seconds) for t in (38.9, 42.79, 49.63, 80)] == [100.0, 90.9, 78.4, 48.6]
    assert time_score(20, ref.seconds) == 100.0 and time_score(1e6, ref.seconds) == 0.0
    for bad in ((0, 38.9), (float('nan'), 38.9), (10, 0)):
        with pytest.raises(ValueError):
            time_score(*bad)


def test_reference_with_several_shortest_routes():
    """没有软格：70 条等长最短路线，取推演用时最短的一条，用时与逐条推演的最小值相同。"""
    b = Board(['00000'] * 5)
    ref = optimal_reference(b)
    same = [route for route in all_routes(b.start, b.goal)[0] if len(route) == 9]
    assert len(same) == 70 and ref.path in same
    assert ref.seconds == min(simulate_route(route, Times()) for route in same)
    slow_car = Times(press=1.0, car=3.0, travel=0.5)     # 小车比按压慢：按压与小车重叠的时间不重复算
    assert optimal_reference(b, slow_car).seconds == pytest.approx(1.5 + 8 * 3.0)


@pytest.mark.parametrize('n_soft', [6, 8, 10])
def test_reference_on_random_maps(n_soft):
    for seed in range(60):
        b = random_board(seed, n_soft)
        ref = optimal_reference(b)
        assert ref.length == ref.presses == b.shortest_length() == len(ref.path) - 1
        assert ref.path[0] == b.start and ref.path[-1] == b.goal and not any(b.is_soft(c) for c in ref.path)
        assert reference_run(b)[1] >= ref.seconds - 1e-9       # 不知道布局，不会比理想用时更快


def test_online_planner_cannot_see_the_truth():
    import tactile_explorer.route_planner as rp
    import tactile_explorer.session as se
    for module in (rp, se):
        text = Path(module.__file__).read_text(encoding='utf-8')
        assert 'is_soft' not in text.replace('hazard=board.is_soft', '') and 'optimal_reference' not in text
        assert 'from .maps' not in text and 'from .scoring' not in text


def test_no_score_without_matching_truth(tmp_path):
    def finished():
        s, fake = one_step_from_goal()
        fake.t += 5
        s.update(*fake.frame(0, 0, 20, 0, AssistState.FREE, 0))
        assert s.outcome is Outcome.DONE
        return s
    r = Recorder(tmp_path).finish(finished())                                  # 没有真值
    assert r['score'] is None and r['optimal_time'] is None and r['actual_time'] is not None and 'correct' not in r
    r = Recorder(tmp_path).finish(finished(), truth=load_board(2, 1))          # 起终点对不上
    assert r['score'] is None and r['optimal_time'] is None and r['truth_mismatch']
    r = Recorder(tmp_path).finish(finished(), truth=load_board(1))             # 小车走过真实软格
    assert r['score'] is None and not r['correct'] and r['extra_time'] is None
    r = Recorder(tmp_path).finish(finished(), truth=load_board(2))
    assert r['score'] == 100.0 and r['scoring_version'] == SCORING_VERSION
    for key in ('optimal_path optimal_path_length optimal_presses optimal_time actual_time extra_time actual_presses '
                'invalid_presses lost_presses operator_mistakes faults car_steps car_trail score outcome time_limit').split():
        assert r[key] is not None, key


@pytest.mark.parametrize('outcome', [v for v in Outcome if v not in (Outcome.DONE, Outcome.RUNNING)] + [None])
def test_failed_games_have_no_score(tmp_path, outcome):
    s, fake = one_step_from_goal()
    if outcome:
        s._finish(fake.t + 1, outcome)
    r = Recorder(tmp_path).finish(s, truth=load_board(2))
    assert r['score'] is None and r['extra_time'] is None and r['outcome'] == (outcome.value if outcome else 'aborted')

def test_time_limit_covers_every_route():
    s = new_session(load_board(2))
    assert s.time_limit == pytest.approx(119.4 * 1.2, abs=0.1)
    slow = Session(RoutePlanner((0, 0), (4, 4), Times(press=8.0)), PressDetector(PressParams()), 40.0)
    assert slow.time_limit > s.time_limit + 24 * 4       # 预演后换成实测用时，上限自动跟着变
    for seed in range(100):
        assert reference_run(random_board(seed, 8))[1] < s.time_limit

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


def test_calibrate_rejects_negative_compliance(tmp_path):
    def write(rows):
        path = tmp_path / 'p.csv'
        path.write_text('label,quality,compliance\n' + ''.join(f'{a},{q},{c}\n' for a, q, c in rows), encoding='utf-8')
        return path
    with pytest.raises(ValueError, match='坐标方向'):
        read_c0(write([('steel', 'ok', -0.5)] * 3))
    with pytest.raises(ValueError, match='c0'):
        read_presses(write([('hard', 'ok', 0.175)]), c0=0.6)
    assert read_presses(write([('hard', 'invalid', -1), ('hard', 'ok', 0.125)])) == [('hard', 8.0)]
