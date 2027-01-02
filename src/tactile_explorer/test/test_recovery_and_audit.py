"""审查单 E06、E07、E11、E12：保护停止、断线恢复、日志复算的边界。"""
import csv
import json
import shutil

import pytest
from helpers import FakePress
from test_explorer_node import Msg, make_node, node_module, pose, wait  # noqa: F401  （node_module 是 fixture）
from test_runs import Game, edit_csv, edit_json, table

from tactile_explorer import check_run
from tactile_explorer.maps import load_board
from tactile_explorer.planner import Cell
from tactile_explorer.press import AssistState, Stop
from tactile_explorer.recorder import Recorder
from tactile_explorer.session import Outcome

B1, C1, A2 = (0, 1), (0, 2), (1, 0)
STOP = Msg(data=[0, 0, 0, 14] + [0] * 18)


def run_dirs(root):
    return sorted(f.parent for f in root.glob('**/run.json'))


def result_of(folder):
    return json.loads((folder / 'result.json').read_text(encoding='utf-8'))


# ---------------- E06 保护停止与保存 ----------------
def test_stop_as_the_very_first_message(node_module, tmp_path, monkeypatch):    # noqa: F811
    node, fake, clock, feed = make_node(node_module, tmp_path, monkeypatch, truth_map='2')
    node.on_press(STOP)
    folder = node.recorder.dir
    r = result_of(folder)
    assert node.saved and r['outcome'] == 'fault' and r['t_end'] == clock[0]
    assert r['t_start'] is r['actual_time'] is r['score'] is None                # 不虚构起点
    run = check_run.Run(folder)
    assert run.errors == [] and any('没有开始计时' in n for n in run.notes) and '没有移动' in run.trace()
    saved = {f: f.read_bytes() for f in folder.iterdir()}
    for _ in range(3):                                                          # 重复通知、迟到的位姿和定时器
        clock[0] += 0.4
        node.on_press(STOP)
        node.on_pose(pose())
        node.watch()
        node.draw()
    assert [e[1] for e in node.session.events] == ['finish'] and node.session.outcome is Outcome.FAULT
    assert saved == {f: f.read_bytes() for f in folder.iterdir()}
    assert not node.on_reset(None, Msg()).success


def test_stop_in_the_first_complete_frame(tmp_path):
    g = Game(tmp_path, load_board(2))
    g.feed([g.fake.frame(0, 0, 5, 0, AssistState.LOAD, 0, Stop.ROBOT_STOP)])
    assert g.finish().errors == [] and g.result['t_start'] is None and g.result['outcome'] == 'fault'


def test_stop_after_the_start_keeps_the_time(node_module, tmp_path, monkeypatch):   # noqa: F811
    node, fake, clock, feed = make_node(node_module, tmp_path, monkeypatch, truth_map='2')
    feed(fake.idle(2))
    node.on_press(STOP)
    assert result_of(node.recorder.dir)['actual_time'] == pytest.approx(2.0, abs=0.02)
    assert check_run.Run(node.recorder.dir).errors == []


def test_failed_save_is_retried(node_module, tmp_path, monkeypatch):     # noqa: F811
    """磁盘满：saved 保持 False、不许开新局；恢复后自动存好，内容完整且只有一次终局。"""
    node, fake, clock, feed = make_node(node_module, tmp_path, monkeypatch, truth_map='2')
    s = node.session
    feed(fake.press(*s.cell_center(B1), 8.0))
    save, broken = Recorder.save, [True]

    def disk(self, name, data):
        if broken[0] and name == 'result.json':
            raise OSError(28, 'No space left on device')
        save(self, name, data)
    monkeypatch.setattr(Recorder, 'save', disk)
    folder = node.recorder.dir
    node.on_press(STOP)
    assert not node.saved and node.result is None and not (folder / 'result.json').exists()
    assert any('没有保存成功' in v for v in node.lines)
    node.press = None                                                    # 保护停止已人工解除
    assert not node.on_reset(None, Msg()).success and node.session is s   # 没存好就不能丢掉这一局
    wait(node, clock, 3)
    assert not node.saved
    broken[0] = False
    wait(node, clock, 3)
    assert node.saved and check_run.Run(folder).errors == []
    assert [e['event'] for e in table(folder, 'events.csv')].count('finish') == 1
    assert node.on_reset(None, Msg()).success


def test_failed_table_write_is_rewritten(tmp_path):
    """presses.csv 写到一半失败：重试后不重复、不遗漏。"""
    g = Game(tmp_path, load_board(2))
    g.press(B1)

    class Full:
        def __init__(self, f):
            self.f = f

        def flush(self):
            raise OSError(28, 'full')

        def close(self):
            self.f.close()
            raise OSError(28, 'full')
    g.rec._press_file = Full(g.rec._press_file)
    for f in g.fake.press(*g.s.cell_center(C1), 8.0):
        g.s.update(*f)
        g.rec.track(*f[:5])
    for f in g.fake.idle(1):
        g.s.update(*f)
        g.rec.track(*f[:5])
    with pytest.raises(OSError):
        g.rec.finish(g.s, truth=g.board)
    assert not (g.rec.dir / 'result.json').exists()
    first = g.rec.finish(g.s, truth=g.board)
    assert [r['index'] for r in table(g.rec.dir, 'presses.csv')] == ['1', '2']
    assert check_run.Run(g.rec.dir).errors == []
    assert g.rec.finish(g.s, truth=g.board) is first and not list(g.rec.dir.glob('*.part'))


# ---------------- E07 断线恢复 ----------------
OUT = 1.0


def outage(g, seconds=OUT, interrupt=True):
    """数据中断一段时间。interrupt=False：程序自己卡住，连定时器也没运行。"""
    if interrupt:
        for i in range(8, int(seconds / 0.05)):
            g.s.interrupt(g.fake.t + i * 0.05)
        g.rec.sync(g.s)
    g.fake.t += seconds


def start_game(tmp_path):
    g = Game(tmp_path, load_board(2))
    g.idle(0.1)
    return g


def frames_from(g, cell, state, k=8.0):
    frames = list(g.fake.press(*g.s.cell_center(cell), k))
    return frames, next(i for i, f in enumerate(frames) if f[5].state == state)


@pytest.mark.parametrize('interrupt', [True, False])
@pytest.mark.parametrize('state', [AssistState.SETTLE, AssistState.LOAD, AssistState.UNLOAD, AssistState.WAIT_HAND])
def test_press_that_began_during_the_outage_is_lost(tmp_path, state, interrupt):
    g = start_game(tmp_path)
    before = dict(g.s.planner.cells)
    outage(g, interrupt=interrupt)
    frames, i = frames_from(g, B1, state)
    g.feed(frames[i:])
    p = g.s.presses[-1]
    assert len(g.s.presses) == 1 and not p.counted and p.cell is None and p.t_start is None
    assert g.s.planner.cells == before and (g.s.press_count, g.s.invalid, g.s.attempts(B1)) == (0, 0, 0)
    assert g.s.elapsed(g.fake.t) > OUT                                    # 总计时没有停
    if interrupt:
        assert [e[1] for e in g.s.events] == ['start', 'hold', 'release']
    g.play()                                                              # 下一次按压照常，整局能玩完
    run = g.finish()
    assert run.errors == [] and g.s.planner.cells[B1] is Cell.HARD
    assert (g.result['outcome'], g.result['actual_presses'], g.result['lost_presses']) == ('done', 10, 1)


@pytest.mark.parametrize('state', [AssistState.LOAD, AssistState.UNLOAD, AssistState.WAIT_HAND])
def test_press_seen_before_the_outage_still_counts(tmp_path, state):
    g = start_game(tmp_path)
    frames, i = frames_from(g, B1, state)
    first = next(n for n, f in enumerate(frames) if f[5].state == AssistState.SETTLE)
    g.feed(frames[:first + 1])
    for k in range(8, 20):
        g.s.interrupt(frames[first][0] + k * 0.05)
    g.feed((f[0] + OUT, *f[1:]) for f in frames[i:])
    g.fake.t += OUT
    p = g.s.presses[-1]
    assert len(g.s.presses) == 1 and p.counted and p.cell == B1 and g.s.planner.cells[B1] is Cell.HARD
    assert p.t_start == frames[first][0]                                  # 起点是中断前真正看到的接触
    g.play()
    assert g.finish().errors == []


def test_whole_press_lost_and_another_in_progress(tmp_path):
    g = start_game(tmp_path)
    outage(g)
    list(g.fake.press(*g.s.cell_center(A2), 8.0))                          # 整次错过
    frames, i = frames_from(g, B1, AssistState.LOAD)                       # 恢复时正在按下一次
    g.feed(frames[i:])
    assert [p.counted for p in g.s.presses] == [False, False] and g.s.press_count == 0
    assert all(g.s.planner.cells[c] is Cell.UNKNOWN for c in (A2, B1))


@pytest.mark.parametrize('presses_before', [1, 3])
def test_follower_restart_during_the_outage(tmp_path, presses_before):
    """从端重启后编号从 1 开始；包括新旧编号恰好相同的情况。"""
    g = start_game(tmp_path)
    for cell in (B1, C1)[:presses_before - 1]:
        g.press(cell)
    cells = dict(g.s.planner.cells)
    frames, i = frames_from(g, A2, AssistState.UNLOAD)
    g.feed(frames[:i])                                                    # 已看到接触和 3 级数据
    count = g.s.press_count
    outage(g)
    g.fake.id = 0
    frames, i = frames_from(g, (2, 0), AssistState.SETTLE)
    g.feed(frames[i:])
    assert g.s.press_count == count and g.s.planner.cells == cells        # 旧的没有结果，新的没看到接触
    assert [p.counted for p in g.s.presses[-2:]] == [False, False]
    g.press(A2)
    assert g.s.planner.cells[A2] is Cell.HARD and g.finish().errors == []


# ---------------- E11 合法局不误报，改动字段不漏报 ----------------
@pytest.fixture(scope='module')
def good(tmp_path_factory):
    g = Game(tmp_path_factory.mktemp('good'), load_board(2))
    g.play()
    assert g.finish().errors == []
    return g.rec.dir


def damaged(good, tmp_path, change):
    folder = tmp_path / good.name
    shutil.copytree(good, folder)
    change(folder)
    return check_run.Run(folder).errors


def other(v):
    if isinstance(v, bool):
        return not v
    if isinstance(v, (int, float)):
        return v + 1
    if isinstance(v, str):
        return v + 'x'
    if isinstance(v, list):
        return v[:-1] if v else [[4, 4]]
    if isinstance(v, dict):
        return {k: other(x) for k, x in v.items()}
    return 1.0


UNCHECKED = {'faults'}      # 悬空故障没有单独的日志，只能查下限


def test_every_result_field_is_checked(good, tmp_path):
    result = result_of(good)
    for n, (key, value) in enumerate(result.items()):
        errors = damaged(good, tmp_path / str(n), lambda d: edit_json(d, 'result.json', **{key: other(value)}))
        assert errors or key in UNCHECKED, f'改了 {key} 却没有查出'
        assert not any('无法完成' in e for e in errors) or isinstance(value, (list, dict)), (key, errors)


@pytest.mark.parametrize('name,column', [
    ('presses.csv', c) for c in ('t', 't_start', 'stiffness', 'end_force', 'end_depth')] + [
    ('levels.csv', 'force'), ('levels.csv', 'depth'), ('trajectory.csv', 't'), ('events.csv', 't')])
@pytest.mark.parametrize('value', ['nan', 'inf'])
def test_not_a_number_never_passes(good, tmp_path, name, column, value):
    assert damaged(good, tmp_path, lambda d: edit_csv(d, name, lambda r: r[0].update({column: value})))


@pytest.mark.parametrize('key', ['optimal_time', 'actual_time', 'score', 'time_limit', 't_end', 'extra_time'])
def test_nan_in_the_result_never_passes(good, tmp_path, key):
    assert damaged(good, tmp_path, lambda d: edit_json(d, 'result.json', **{key: float('nan')}))


def test_legitimate_gaps_are_not_errors(tmp_path):
    """允许缺的值不误报：无效按压没有刚度，数据异常的终点是 nan，超过上限的刚度记为 ≥15。"""
    g = Game(tmp_path, load_board(2))
    g.press(B1, stop=Stop.OPERATOR_LIFT)
    x, y = g.s.cell_center(B1)
    frames = list(g.fake.press(x, y, stop=Stop.BAD_DATA))
    for f in frames:
        if f[5].stop is Stop.BAD_DATA:
            f[5].__dict__.update(end_force=float('nan'), end_depth=float('nan'))
    g.feed(frames)
    g.idle(0.1)
    g.press(B1, 100.0)
    g.play()
    assert g.finish().errors == [] and g.s.presses[2].result.capped


@pytest.mark.parametrize('offset,outcome', [(-0.005, 'done'), (0.0, 'timeout'), (0.005, 'timeout')])
def test_arrival_around_the_deadline(tmp_path, offset, outcome):
    g = Game(tmp_path, load_board(2), time_limit=145.0)
    s = g.s
    for cell in (B1, C1, (1, 2), (1, 3), (1, 4), (2, 4), (3, 4)):
        g.press(cell)
        g.idle(0.6)
    g.idle(3)
    g.press((4, 4))
    assert not s.finished and s.car == (3, 4)
    g.fake.t = s.t_start + s.time_limit + offset - 0.005
    s._car_time = 0.0
    s._last_frame = g.fake.t     # 前面一直有数据，不是主循环卡住
    g.feed([g.fake.frame(0, 0, 20, 0, AssistState.FREE, g.fake.id)])
    run = g.finish()
    assert g.result['outcome'] == outcome and run.errors == []
    flipped = {'done': 'timeout', 'timeout': 'done'}[outcome]             # 反过来写必须查出
    edit_json(g.rec.dir, 'result.json', outcome=flipped)
    edit_csv(g.rec.dir, 'events.csv', lambda r: r[-1].update(detail=flipped))
    assert any('矛盾' in e for e in check_run.Run(g.rec.dir).errors)


# ---------------- E12 坏日志不影响其他局 ----------------
def rename(folder, name):
    edit = lambda r: [v.update(run_id=name) for v in r] and None      # noqa: E731
    for f in ('run.json', 'result.json', 'truth.json'):
        edit_json(folder, f, run_id=name)
    for f in ('presses.csv', 'levels.csv'):
        edit_csv(folder, f, edit)


def insert(position, event):
    def change(d):
        edit_csv(d, 'events.csv', lambda r: r[:position] + [{'t': r[position - 1]['t'], 'event': event, 'detail': ''}]
                 + r[position:])
    return change


DAMAGE = {
    '孤立的 release': insert(1, 'release'),
    '重复的 hold': lambda d: (insert(1, 'hold')(d), insert(1, 'hold')(d)),
    '无效或倒退': lambda d: edit_csv(d, 'events.csv', lambda r: r[2].update(t='1.0')),
    '不认识的事件': insert(1, 'jump'),
    '格号': lambda d: edit_csv(d, 'events.csv', lambda r: next(e for e in r if e['event'] == 'car').update(detail='Z9')),
    '缺少文件：presses.csv': lambda d: (d / 'presses.csv').rename(d / 'x.bak'),
    '缺少文件：run.json': lambda d: (d / 'run.json').rename(d / 'x.bak'),
    '缺少文件：result.json': lambda d: (d / 'result.json').rename(d / 'x.bak'),
    '读不出来': lambda d: (d / 'result.json').write_text('{"run_id": ', encoding='utf-8'),
    '数据损坏': lambda d: edit_json(d, 'result.json', cells=None),
    '缺少列': lambda d: (d / 'levels.csv').write_text('press\n1\n', encoding='utf-8'),
}


@pytest.mark.parametrize('word', DAMAGE)
def test_one_broken_run_does_not_hide_the_others(good, tmp_path, capsys, word):
    for name in ('a', 'b', 'c'):
        shutil.copytree(good, tmp_path / name)
        rename(tmp_path / name, name)
    DAMAGE[word](tmp_path / 'b')
    assert check_run.main([str(tmp_path), '--trace']) == 1
    text = capsys.readouterr().out
    assert '共 3 局，2 局通过' in text and 'a：通过' in text and 'c：通过' in text
    broken = text.split('\nb：')[1].split('\nc：')[0]
    assert word in broken, broken


def test_roster_reports_missing_and_repeated_runs(good, tmp_path, capsys):
    root = tmp_path / 'runs'
    for name in ('P01_20270101_100000', 'P02_20270101_100000', 'P02_20270101_110000', 'extra'):
        shutil.copytree(good, root / name)
        rename(root / name, name)
    roster = tmp_path / 'roster.csv'
    roster.write_text('run_id,kind\nP01,formal\nP03,formal\n', encoding='utf-8')
    assert check_run.main([str(root), '--roster', str(roster)]) == 1
    text = capsys.readouterr().out
    assert 'P03 在名单里，但没有记录' in text and '不在名单里' in text and '共 4 局，4 局通过' in text
    roster.write_text('run_id,kind\nP02,formal\n', encoding='utf-8')
    assert check_run.main([str(root), '--roster', str(roster)]) == 1
    assert 'P02 对应多个目录' in capsys.readouterr().out
    roster.write_text('run_id,kind\nP01,formal\nP02_20270101_110000,retake\n', encoding='utf-8')
    assert check_run.main([str(root), '--roster', str(roster)]) == 0
