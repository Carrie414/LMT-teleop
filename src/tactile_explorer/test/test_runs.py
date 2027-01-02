"""M01 无设备回归：固定轨迹和失败场景从日志独立复算，规划器看不到真值，重置互不影响。"""
import csv
import json
import random
import shutil
import time

import pytest
from helpers import TRUE_K, UNSURE_K, FakePress, true_k

from tactile_explorer import check_run, mock_game
from tactile_explorer.maps import Board, load_board, random_board
from tactile_explorer.planner import Cell
from tactile_explorer.press import AssistState, PressDetector, PressParams, Stop
from tactile_explorer.recorder import Recorder
from tactile_explorer.route_planner import RoutePlanner
from tactile_explorer.session import Outcome, Session, fmt

DOC_ORDER = 'B1硬 B2中 C2硬 C1硬 D2硬 D3中 E3硬 E2硬 E4硬 E5硬'


class Game:
    """合成的一局：逐帧更新并照实写日志。"""

    def __init__(self, root, board, name='game', **kw):
        self.board, self.fake = board, FakePress(t=100.0)
        self.s = Session(RoutePlanner(board.start, board.goal), PressDetector(PressParams()), 40.0,
                         hazard=kw.pop('hazard', board.is_blocked), **kw)
        self.rec = Recorder(root, name)
        self.rec.begin({'backend': 'synthetic'}, board, session=self.s)

    def feed(self, frames):
        for f in frames:
            if self.s.finished:
                return
            self.s.update(*f)
            self.rec.track(*f[:5])
            self.rec.sync(self.s)

    def press(self, cell, k=None, **kw):
        if k is None and 'stop' not in kw:
            k = true_k(self.board, cell)
        self.feed(self.fake.press(*self.s.cell_center(cell), k, **kw))

    def idle(self, seconds):
        self.feed(self.fake.idle(seconds))

    def play(self):
        while not self.s.finished:
            if self.s.target:
                self.press(self.s.target)
            else:
                self.idle(1)

    def finish(self):
        self.result = self.rec.finish(self.s, truth=self.board)
        self.run = check_run.Run(self.rec.dir)
        return self.run


def table(folder, name):
    with open(folder / name, encoding='utf-8', newline='') as f:
        return list(csv.DictReader(f))


# ---------------- 固定轨迹 ----------------
def test_fixed_trajectory_from_the_logs(tmp_path):
    """地图 2 的 10 次按压：顺序、结论和 8512 → 1512 → 326 都从 presses.csv 读，不看内存里的状态。"""
    g = Game(tmp_path, load_board(2))
    g.play()
    assert g.finish().errors == []
    rows = table(g.rec.dir, 'presses.csv')
    said = [f"{'ABCDE'[int(r['col'])]}{int(r['row']) + 1}{r['reason']}" for r in rows]
    assert ' '.join(said) == DOC_ORDER
    assert [int(r['remaining_routes']) for r in rows] == [8512] + [1512] * 4 + [326] * 5
    assert all(r['recommended_row'] == r['row'] and r['recommended_col'] == r['col'] for r in rows)
    assert g.run.trail == [(0, 0), (0, 1), (0, 2), (1, 2), (1, 3), (1, 4), (2, 4), (3, 4), (4, 4)]


def test_eighty_seconds_scores_full_exploration_points(tmp_path):
    """最短路线按 8 次，80 秒也能满分。"""
    g = Game(tmp_path, load_board(2))
    g.idle(0.1)
    for cell in ((0, 1), (0, 2), (1, 2), (1, 3), (1, 4), (2, 4), (3, 4)):
        g.press(cell)
    g.idle(5)                                          # 小车已到 E4，只差终点
    g.idle(100 + 80 - 0.5 - g.fake.t)
    g.press((4, 4))
    g.idle(1)
    run = g.finish()
    assert run.errors == [] and run.ideal == pytest.approx(38.9) and run.seconds == pytest.approx(80, abs=0.6)
    assert run.score == g.result['score'] == 100
    assert g.result['legacy_time_score'] == round(3890 / run.seconds, 1)
    assert round(100 * run.ideal / 80, 1) == 48.6


def test_legacy_replay_keeps_time_score(tmp_path):
    g = Game(tmp_path, load_board(2), time_limit=145.0)
    g.play()
    assert g.finish().errors == []
    meta = g.rec.dir / 'run.json'
    old = json.loads(meta.read_text(encoding='utf-8'))
    del old['scoring_version']
    meta.write_text(json.dumps(old), encoding='utf-8')
    edit_json(g.rec.dir, 'result.json', scoring_version='time_efficiency_v1', score=g.result['legacy_time_score'])
    assert any('新版才写的字段' in e for e in check_run.Run(g.rec.dir).errors)      # 两个文件一起降级也能查出
    path = g.rec.dir / 'result.json'
    r = json.loads(path.read_text(encoding='utf-8'))
    for k in ('legacy_time_score', 'effective_probes', 'system_retests', 'probe_moves'):
        del r[k]
    path.write_text(json.dumps(r), encoding='utf-8')
    run = check_run.Run(g.rec.dir)
    assert run.errors == [] and run.score == g.result['legacy_time_score']
    assert any('试算探索分 80.0' in line for line in run.notes)


def test_decisions_ignore_speed_but_include_optional_repeat(tmp_path):
    for delay in (0, 155):
        g = Game(tmp_path, load_board(2))
        g.press((0, 1), stop=Stop.OPERATOR_LIFT)
        g.idle(delay)
        g.press((0, 1))
        g.press((0, 1))
        g.play()
        assert g.finish().errors == []
        assert g.result['effective_probes'] == 11
        assert g.result['probe_moves'] == 12   # 包含 B2 到 C2 等格间转移，原地复测为 0
        assert g.result['score'] == 72.7
        assert g.result['operator_mistakes'] == 1


def test_system_retest_is_merged_even_after_switching_cells(tmp_path):
    g = Game(tmp_path, load_board(2))
    g.press((0, 1), 1.1)
    g.press((1, 1))
    g.press((0, 1))
    g.play()
    assert g.finish().errors == []
    assert g.result['system_retests'] == 1
    assert g.result['effective_probes'] == g.result['actual_presses'] - 1
    edit_json(g.rec.dir, 'result.json', probe_moves=999)
    assert any('probe_moves' in e for e in check_run.Run(g.rec.dir).errors)


# (动作, 计分探测, 系统复测, 移动格数)；U 是读不出明确结论的刚度
U, HARD_K, SOFT_K = 1.1, 8.0, 0.4
COUNTING = {
    '换格后再回来复测': ([((0, 1), U), ((1, 1), None), ((0, 1), None)], 2, 1, 2),
    '复测被提前抬手打断': ([((0, 1), U), ((0, 1), Stop.OPERATOR_LIFT), ((0, 1), None)], 1, 1, 1),
    '复测遇到设备故障': ([((0, 1), U), ((0, 1), Stop.FORCE_INVALID), ((0, 1), None)], 1, 1, 1),
    '连续不确定': ([((0, 1), U), ((0, 1), U), ((0, 1), U), ((0, 1), None)], 1, 3, 1),
    '冲突解除后主动再测': ([((0, 1), HARD_K), ((0, 1), SOFT_K), ((0, 1), HARD_K), ((0, 1), HARD_K)], 3, 1, 1),
    '已有结论后读数不确定': ([((0, 1), HARD_K), ((0, 1), U), ((0, 1), HARD_K)], 3, 0, 1),
    '无效后重试': ([((0, 1), Stop.LOST_CONTACT), ((1, 1), Stop.FORCE_ABORT), ((0, 1), None)], 1, 0, 1),
    '板外': ([((0, 6), HARD_K), ((0, 1), None)], 1, 0, 1),
    '起点再测': ([((0, 0), HARD_K), ((0, 1), None)], 2, 0, 1),
}


@pytest.mark.parametrize('case', COUNTING)
def test_counting_rules(tmp_path, case):
    """计数以界面、结果文件和从按压表的复算三处一致为准。"""
    actions, *want = COUNTING[case]
    g = Game(tmp_path, load_board(2))
    for cell, what in actions:
        g.press(cell, **({'stop': what} if isinstance(what, Stop) else {'k': what}))
    run = g.finish()
    assert run.errors == [] and g.result['score'] is None            # 没有到达，不给分
    assert [g.result[k] for k in ('effective_probes', 'system_retests', 'probe_moves')] == want
    assert g.result['actual_presses'] == len(actions)


def test_ties_are_ranked_together(tmp_path, capsys):
    from tactile_explorer import experiment
    for name, extra in (('a', ()), ('b', ()), ('c', ((4, 4),))):
        g = Game(tmp_path, load_board(2), name)
        for cell in extra:
            g.press(cell)
        g.play()
        assert g.finish().errors == []
    experiment.print_summary(experiment.summary(tmp_path))
    line = next(v for v in capsys.readouterr().out.splitlines() if '再相同并列' in v)
    assert line.count('第 1 名（并列）') == 2 and '第 3 名 c_' in line


def failing_games(root):
    b = load_board(2)
    g = Game(root, b, 'no_path')
    for cell in ((0, 1), (1, 0)):
        g.press(cell, 0.4)
    yield 'no_path', g
    g = Game(root, b, 'timeout', time_limit=5.0)
    g.press((0, 1))
    g.idle(10)
    yield 'timeout', g
    g = Game(root, b, 'stuck')
    g.press((0, 1))
    g.press((1, 1), 8.0)
    g.idle(5)
    yield 'stuck', g
    g = Game(root, b, 'fault')
    g.press((0, 1))
    g.idle(1)
    g.feed([g.fake.frame(0, 0, 5, 0, AssistState.LOAD, 1, Stop.ROBOT_STOP)])
    yield 'fault', g
    g = Game(root, b, 'false_pass', hazard=None)
    for cell, k in (((0, 1), 8.0), ((0, 2), 8.0), ((0, 1), 0.4), ((0, 1), 0.4)):
        g.press(cell, k)
        g.idle(1.2)
    yield 'false_pass', g
    g = Game(root, b, 'cut_off', hazard=None)
    for cell, k in (((0, 1), 8.0), ((0, 2), 8.0), ((0, 1), 0.4), ((0, 1), UNSURE_K)):
        g.press(cell, k)
        g.idle(1.2)
    yield 'cut_off', g


def test_failed_games_have_time_and_reason_but_no_score(tmp_path):
    seen = set()
    for outcome, g in failing_games(tmp_path):
        run = g.finish()
        assert run.errors == [], outcome
        assert g.result['outcome'] == outcome and run.score is None and run.seconds > 0
        seen.add(outcome)
    assert seen == {o.value for o in Outcome} - {'running', 'done'}       # 六种失败结局都覆盖到
    g = Game(tmp_path, load_board(2), 'quit')
    g.press((0, 1))
    assert g.finish().errors == [] and g.result['outcome'] == 'aborted' and g.result['actual_time'] is None


# ---------------- 规划器无真值输入 ----------------
def test_advice_depends_only_on_what_was_measured(tmp_path):
    """两块板在已按过的格子上相同、其余完全相反：推荐、路线和小车必须一模一样。"""
    a = load_board(2)
    known = [(0, 1), (1, 1), (1, 2), (0, 2)]
    flip = [[{'H': 'M', 'M': 'S', 'S': 'H'}[v] if (r, c) not in known + [(0, 0), (4, 4)] else v for c, v in enumerate(row)]
            for r, row in enumerate(a.materials)]
    games = [Game(tmp_path, a), Game(tmp_path, Board([''.join(r) for r in flip]))]
    for cell in known:
        for g in games:
            g.press(cell)
            g.idle(0.7)
        x, y = games
        assert x.s.options == y.s.options and x.s.car_trail == y.s.car_trail and x.s.routes == y.s.routes
    assert games[0].s.outcome is Outcome.RUNNING


def test_layout_is_not_written_before_the_end(tmp_path):
    g = Game(tmp_path, load_board(2))
    g.press((0, 1))
    assert sorted(f.name for f in g.rec.dir.iterdir()) == ['events.csv', 'levels.csv', 'presses.csv', 'run.json',
                                                           'trajectory.csv']
    text = (g.rec.dir / 'run.json').read_text(encoding='utf-8')
    assert not any(r in text for r in (*g.board.rows, *g.board.materials))
    g.finish()
    truth = json.loads((g.rec.dir / 'truth.json').read_text(encoding='utf-8'))
    assert truth['rows'] == list(g.board.rows) and truth['materials'] == list(g.board.materials)


# ---------------- 小车、暂停和计时 ----------------
@pytest.mark.parametrize('seed', range(25))
def test_random_games_survive_the_audit(tmp_path, seed):
    """随机地图、随机选格、误读、早抬、故障：小车从不穿越未知格，日志总能独立复算。"""
    rng, b = random.Random(seed), random_board(seed, rng_soft(seed), rng_soft(seed) // 2)
    g = Game(tmp_path, b, hazard=None)
    for _ in range(80):
        if g.s.finished:
            break
        cell = g.s.target if g.s.target and rng.random() < 0.7 else (rng.randrange(5), rng.randrange(5))
        roll = rng.random()
        if roll < 0.15:
            g.press(cell, stop=rng.choice([Stop.OPERATOR_LIFT, Stop.FORCE_ABORT, Stop.COMM_LOST, Stop.BAD_DATA]))
        elif roll < 0.25:
            g.press(cell, UNSURE_K)
        elif roll < 0.35:
            g.press(cell, rng.choice([k for k in TRUE_K.values() if k != true_k(b, cell)]))
        else:
            g.press(cell)
        g.idle(rng.choice([0.1, 0.6, 2.0]))
    assert g.finish().errors == []


def rng_soft(seed):
    return (6, 8, 10)[seed % 3]


def test_pause_stops_the_car_but_not_the_clock(tmp_path):
    g = Game(tmp_path, load_board(2))
    g.press((0, 1))
    x, y = g.s.cell_center((0, 1))
    g.feed(g.fake.frame(x, y, 10, 0, AssistState.HOLD_COMM, 1) for _ in range(1000))      # 5 s
    g.play()
    run = g.finish()
    assert run.errors == [] and run.hold_seconds == pytest.approx(5.0, abs=0.02)
    hold, release = (next(t for t, e, _ in run.events if e == k) for k in ('hold', 'release'))
    assert not any(e == 'car' and hold < t < release for t, e, _ in run.events)
    quiet = Game(tmp_path, load_board(2))
    quiet.press((0, 1))
    quiet.play()
    assert run.seconds - quiet.finish().seconds == pytest.approx(5.0, abs=0.6)              # 暂停计入用时


def test_late_messages_after_the_end_change_nothing(tmp_path):
    for outcome, g in failing_games(tmp_path):
        before = (g.s.outcome, g.s.t_end, g.s.car, len(g.s.presses), dict(g.s.planner.cells), len(g.s.events))
        for f in list(g.fake.press(*g.s.cell_center((4, 4)), 8.0)) + list(g.fake.idle(3)):
            assert g.s.update(*f) == []
        g.s.interrupt(g.fake.t)
        g.s.robot_stop(g.fake.t)
        assert before == (g.s.outcome, g.s.t_end, g.s.car, len(g.s.presses), dict(g.s.planner.cells),
                          len(g.s.events)), outcome


# ---------------- 重置隔离 ----------------
def test_reset_keeps_the_previous_run(tmp_path):
    """同一秒内连开三局、同一个名字：目录和 run_id 各不相同，前一局的文件一个字节都不变。"""
    games = [Game(tmp_path, load_board(2), 'SIM_P01_S06_R01') for _ in range(3)]
    assert len({g.rec.run_id for g in games}) == 3
    games[0].play()
    games[0].finish()
    saved = {f: f.read_bytes() for f in games[0].rec.dir.iterdir()}
    carry = list(games[0].fake.press(*games[0].s.cell_center((0, 1)), 8.0))
    games[1].fake.id, games[1].fake.t = games[0].fake.id, games[0].fake.t
    games[1].feed(carry[-2:])                       # 上一局迟到的按压结果
    assert games[1].s.presses == [] and games[1].s.planner.cells[(0, 1)] is Cell.UNKNOWN
    games[1].play()
    games[2].press((0, 1))
    assert games[1].finish().errors == [] and games[2].finish().errors == []
    assert saved == {f: f.read_bytes() for f in games[0].rec.dir.iterdir()}


# ---------------- 校验器自己要能抓到错误 ----------------
def edit_csv(folder, name, change):
    rows = table(folder, name)
    fields = list(rows[0])
    rows = change(rows) or rows
    with open(folder / name, 'w', encoding='utf-8', newline='') as f:
        w = csv.DictWriter(f, fields)
        w.writeheader()
        w.writerows(rows)


def edit_json(folder, name, **values):
    data = json.loads((folder / name).read_text(encoding='utf-8'))
    data.update(values)
    (folder / name).write_text(json.dumps(data), encoding='utf-8')


BROKEN = {
    '重复编号': (lambda d: edit_csv(d, 'presses.csv', lambda r: r[3].update(index='3')), '连续不重复'),
    '漏一次按压': (lambda d: edit_csv(d, 'presses.csv', lambda r: r[:2] + r[3:]), '连续不重复'),
    '缺一级': (lambda d: edit_csv(d, 'levels.csv', lambda r: r[:1] + r[2:]), '级数不连续'),
    '深度单位错': (lambda d: edit_csv(d, 'levels.csv', lambda r: [v.update(depth=float(v['depth']) / 1e3) for v in r] and None),
              '按各级数据'),
    '别局的数据': (lambda d: edit_csv(d, 'levels.csv', lambda r: r[0].update(run_id='other')), 'run_id'),
    '行列写反': (lambda d: edit_csv(d, 'presses.csv', lambda r: [v.update(row=v['col'], col=v['row']) for v in r] and None),
             '行列是否写反'),
    '轨迹用了别的时钟': (lambda d: edit_csv(d, 'trajectory.csv', lambda r: [v.update(t=float(v['t']) + 1e6) for v in r] and None),
                 '时钟是否一致'),
    '路线数': (lambda d: edit_csv(d, 'presses.csv', lambda r: r[1].update(remaining_routes='1511')), '路线数'),
    '无效却改格': (lambda d: edit_csv(d, 'presses.csv', lambda r: r[0].update(quality='invalid')), '却从 UNKNOWN 变成 HARD'),
    '小车穿越未知格': (lambda d: edit_csv(d, 'events.csv', lambda r: next(v for v in r if v['event'] == 'car').update(detail='A2')),
                '是 UNKNOWN'),
    '终局丢失': (lambda d: edit_csv(d, 'events.csv', lambda r: r[:-1]), '一个 finish'),
    '用时': (lambda d: edit_json(d, 'result.json', actual_time=20.0), '用时应为'),
    '复测次数': (lambda d: edit_json(d, 'result.json', system_retests=2), 'system_retests'),
    '计分次数': (lambda d: edit_json(d, 'result.json', effective_probes=8), 'effective_probes'),
    '版本降级': (lambda d: edit_json(d, 'result.json', scoring_version='time_efficiency_v1'), '计分版本'),
    '分数': (lambda d: edit_json(d, 'result.json', score=99.9), '分数应为'),
    '失败填 0': (lambda d: (edit_json(d, 'result.json', outcome='timeout', score=0)), '分数应为 None'),
    '缺文件': (lambda d: (d / 'levels.csv').rename(d / 'levels.bak'), '缺少文件'),
    '换了地图': (lambda d: edit_json(d, 'truth.json', rows=list(load_board(1).rows)), '误通行'),
    '真值里没有路': (lambda d: edit_json(d, 'truth.json', rows=['01000', '11000', '00000', '00000', '00000']), '没有可走的路线'),
}


@pytest.fixture(scope='module')
def good_run(tmp_path_factory):
    g = Game(tmp_path_factory.mktemp('runs'), load_board(2))
    g.play()
    assert g.finish().errors == []
    return g.rec.dir


@pytest.mark.parametrize('what', BROKEN)
def test_audit_catches_broken_logs(tmp_path, good_run, what):
    folder = tmp_path / good_run.name
    shutil.copytree(good_run, folder)
    change, word = BROKEN[what]
    change(folder)
    errors = check_run.Run(folder).errors
    assert any(word in e for e in errors), errors
    assert check_run.main([str(tmp_path)]) == 1


def test_audit_command_line(tmp_path, good_run, capsys):
    assert check_run.main([str(good_run), '--trace']) == 0
    text = capsys.readouterr().out
    assert '8512' in text and '1512' in text and '326' in text and '38.90 s' in text and '小车：A1@0 → B1@' in text
    assert check_run.main([str(tmp_path)]) == 1             # 空目录不能算通过


# ---------------- 终端游戏：从端数据中断 ----------------
class FakeLink:
    """按顺序给出帧；None = 数据中断。"""

    def __init__(self, items):
        self.items = items

    def frames(self, _):
        for v in self.items:
            if isinstance(v, Exception):
                raise v
            yield v


def test_terminal_game_holds_the_car_while_data_is_missing(tmp_path, monkeypatch):
    """中断 3 s：小车不动、计时继续；恢复后等满一步才走。以前恢复的第一帧就会走一步。"""
    clock = [100.0]
    monkeypatch.setattr(mock_game, 'time', type('T', (), {'monotonic': staticmethod(lambda: clock[0])}))
    fake, board = FakePress(t=100.0), load_board(2)

    def items():
        for f in fake.press(-40, 80, 8.0):            # B1
            clock[0] = f[0]
            yield f
        for _ in range(30):
            clock[0] += 0.1
            yield None
        fake.t = clock[0]
        yield from fake.idle(0.8)
        yield RuntimeError('从端退出')
    rec = Recorder(tmp_path)
    with pytest.raises(RuntimeError):
        mock_game.play(board, PressParams(), FakeLink(items()), rec, say=lambda *_: None)
    events = [(float(e['t']), e['event']) for e in table(rec.dir, 'events.csv')]
    assert [e for _, e in events] == ['start', 'hold', 'release', 'car']
    assert events[2][0] - events[1][0] == pytest.approx(2.9, abs=0.05) and events[3][0] - events[2][0] >= 0.5 - 1e-6
    assert json.loads((rec.dir / 'result.json').read_text(encoding='utf-8'))['outcome'] == 'aborted'   # 退出也有记录
    assert check_run.Run(rec.dir).errors == []


def test_terminal_game_times_out_during_an_outage(tmp_path, monkeypatch):
    clock = [100.0]
    monkeypatch.setattr(mock_game, 'time', type('T', (), {'monotonic': staticmethod(lambda: clock[0])}))
    fake = FakePress(t=100.0)

    def items():
        yield from fake.idle(0.05)
        while True:
            clock[0] += 0.5
            yield None
    session, result = mock_game.play(load_board(2), PressParams(), FakeLink(items()), Recorder(tmp_path),
                                     say=lambda *_: None, time_limit=5.0)
    assert result['outcome'] == 'timeout' and result['actual_time'] == pytest.approx(session.time_limit, abs=0.5)


def test_run_records_the_program_and_command(tmp_path):
    g = Game(tmp_path, load_board(2))
    run = json.loads((g.rec.dir / 'run.json').read_text(encoding='utf-8'))
    assert run['run_id'] == g.rec.dir.name and run['times'] == {'press': 4.0, 'car': 0.5, 'travel': 0.8}
    assert len(run['program']['code_sha256']) == 16 and run['program']['command'] and 'git_sha' in run['program']
    assert run['units']['t'] == 's' and abs(run['clock']['monotonic'] - time.monotonic()) < 60
