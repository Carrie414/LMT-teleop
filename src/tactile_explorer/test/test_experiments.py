"""审查单 E08、E09、E10：批量采集、标定与盲测、整局汇总。"""
import csv
import json
import os

import pytest
import yaml
from helpers import UNSURE_K, FakePress, levels_for, true_k
from test_runs import Game, edit_csv, edit_json, table

from tactile_explorer import check_collect, experiment, mock_game
from tactile_explorer.calibration import evaluate, fit_c0, read_labeled, release_problems, stiffness_rows
from tactile_explorer.collect import NO_ROUTES, collect, make_plan, resume_plan
from tactile_explorer.maps import MATERIAL_LABEL, load_board
from tactile_explorer.planner import Cell
from tactile_explorer.press import BOUNDS, AssistState, PressParams, PressResult, Quality, Stop, judge_levels
from tactile_explorer.recorder import Recorder
from tactile_explorer.session import PressRecord

A1, D3 = (0, 0), (2, 3)


def center(cell):
    return (cell[1] - 2) * 40.0, (2 - cell[0]) * 40.0


# ================ E08 批量采集 ================
class Operator:
    """按计划格合成按压；script(第几次按压, 计划格) 可以返回另外的 dict(cell=…, …) 或 'gap'、'quit'。"""

    def __init__(self, board, script=lambda n, cell: None):
        self.board, self.script, self.fake, self.n = board, script, FakePress(t=100.0), 0

    def frames(self, goal):
        yield from self.fake.idle(0.05)
        while True:
            cell = goal()
            if cell is None:
                yield from self.fake.idle(0.05)
                continue
            self.n += 1
            do = self.script(self.n, cell) or {}
            if do == 'quit':
                raise RuntimeError('从端退出')
            if do == 'gap':                   # 中断期间开始按，恢复时正在加力
                yield None
                self.fake.t += 1
                frames = list(self.fake.press(*center(cell), 8.0))
                yield from frames[next(i for i, f in enumerate(frames) if f[5].state == AssistState.LOAD):]
                continue
            do = dict(do)
            x, y = do.pop('at', None) or center(do.pop('cell', cell))
            at = min(4, max(0, int(2.5 - y / 40))), min(4, max(0, int(x / 40 + 2.5)))
            if 'stop' not in do:
                do.setdefault('k', true_k(self.board, at) * (1 + 0.002 * self.n))
            yield from self.fake.press(x, y, **do)


def config(reps, part=0, **kw):
    return {'backend': 'mock_follower', 'command': 'collect', 'map': '2', 'seed': 7, 'n_soft': None, 'realistic': True,
            'follower_args': [], 'follower_sha256': 'x', 'reps': reps, 'part': part, 'cell_size': 40.0, 'resumed_from': None, **kw}


def run_collect(root, script=lambda n, cell: None, reps=1, slots=None, part=0, resumed_from=None, name='collect', **kw):
    board, rec = load_board(2), Recorder(root, name)
    rec.begin(config(reps, part, resumed_from=resumed_from), board, PressParams())
    slots = slots or make_plan(reps, 7)
    records = collect(board, PressParams(), Operator(board, script), rec, slots, 40.0, resumed_from=resumed_from,
                      say=lambda *_: None, **kw)
    return rec.dir, slots, records


def audit(root, capsys, *extra):
    code = check_collect.main([str(root), *extra])
    return code, capsys.readouterr().out


def test_plan_has_every_cell_once_per_round():
    slots = make_plan(5, 7)
    assert [s.plan_id for s in slots] == list(range(1, 126))
    for n in range(1, 6):
        assert len({s.cell for s in slots if s.round == n}) == 25
    assert [s.cell for s in slots[:25]] != [s.cell for s in slots[25:50]]


def test_complete_batch_passes_the_audit(tmp_path, capsys):
    folder, slots, records = run_collect(tmp_path, reps=5)
    assert len(records) == 125 and all(s.done_in == folder.name for s in slots)
    code, text = audit(tmp_path, capsys)
    assert code == 0 and '共 125 个计划位，完成 125 个，按压 125 次' in text and text.count('5/5') == 25
    assert all(r['label'] == MATERIAL_LABEL[load_board(2).material((int(r['row']), int(r['col'])))]
               for r in table(folder, 'presses.csv'))


def test_a_press_on_the_wrong_cell_keeps_its_own_cell_and_label(tmp_path, capsys):
    """审查单的例子：计划第一格是软的，却按在 A1（硬）上。"""
    slots = make_plan(1, 7)
    target = slots[0].cell
    wrong = next(c for c in ((0, 0), (0, 1)) if c != target)
    folder, slots, records = run_collect(tmp_path, lambda n, c: {'cell': wrong} if n == 1 else None)
    first, second = table(folder, 'presses.csv')[:2]
    assert (int(first['row']), int(first['col']), first['label']) == (*wrong, 'hard') and first['followed'] == '0'
    assert (int(second['row']), int(second['col'])) == target                      # 同一个计划位重新按
    links = table(folder, 'collect.csv')
    assert [r['status'] for r in links[:3]] == ['off_target', 'ok', 'ok']
    assert [(r['plan_id'], r['attempt']) for r in links[:2]] == [('1', '1'), ('1', '2')] and len(records) == 26
    code, text = audit(tmp_path, capsys)
    assert code == 0 and '按压 26 次' in text


def test_nothing_but_a_real_measurement_fills_a_slot(tmp_path, capsys):
    script = {1: {'at': (150.0, 0.0), 'k': 8.0}, 2: {'stop': Stop.OPERATOR_LIFT}, 3: 'gap',      # 第 1 位：三次都不成
              4: {'stop': Stop.FORCE_ABORT}, 5: 'gap'}                                          # 第 2 位：第三次成功
    folder, slots, records = run_collect(tmp_path, lambda n, c: script.get(n))
    assert [status for _, status, _ in records[:6]] == ['off_board', 'invalid', 'lost', 'invalid', 'lost', 'ok']
    assert slots[0].done_in == '' and slots[0].attempts == 3 and slots[1].done_in == folder.name
    assert records[2][2].cell is None and not records[2][2].counted
    code, text = audit(tmp_path, capsys)
    assert code == 1 and '计划位 1（' in text and 'off_board、invalid、lost' in text and '完成 24 个' in text


def test_uncertain_readings_are_kept(tmp_path, capsys):
    """不确定也是测量结果：占用计划位，不能反复重按直到出现想要的结果。"""
    folder, slots, records = run_collect(tmp_path, lambda n, c: {'k': UNSURE_K} if n == 1 else None)
    assert records[0][1] == 'ok' and records[0][2].result.verdict is Cell.UNKNOWN and len(records) == 25
    assert audit(tmp_path, capsys)[0] == 0


def test_resume_finishes_the_batch_without_touching_the_old_files(tmp_path, capsys):
    with pytest.raises(RuntimeError):
        run_collect(tmp_path, lambda n, c: {'cell': A1} if n == 10 else 'quit' if n == 11 else None, reps=2)
    old = next(tmp_path.iterdir())
    saved = {f: f.read_bytes() for f in old.iterdir()}
    assert json.loads((old / 'collect.json').read_text(encoding='utf-8'))['filled'] in (9, 10)
    code, text = audit(tmp_path, capsys)
    assert code == 1 and '没有按过' in text
    press = PressParams().to_dict()
    with pytest.raises(ValueError, match='realistic、press'):
        resume_plan(old, config(2, realistic=False), {**press, 'c0': 0.1})       # 换了条件，要另立批次
    slots = resume_plan(old, config(2), press)
    new, slots, records = run_collect(tmp_path, reps=2, slots=slots, part=1, resumed_from=old.name)
    assert new != old and saved == {f: f.read_bytes() for f in old.iterdir()}
    code, text = audit(tmp_path, capsys)
    assert code == 0 and f'批次 {old.name} → {new.name}' in text and '完成 50 个' in text
    assert audit(new, capsys)[0] == 1                                             # 只给后半段：说明缺前半段
    third, *_ = run_collect(tmp_path, reps=2, slots=resume_plan(old, config(2), press), part=1, resumed_from=old.name)
    code, text = audit(tmp_path, capsys)
    assert code == 1 and '被续采了两次' in text


def test_batch_survives_a_killed_process(tmp_path, capsys):
    """断电或强行终止：第一段没有 collect.json 和 truth.json，也能续采，整批仍然可以核查。"""
    with pytest.raises(RuntimeError):
        run_collect(tmp_path, lambda n, c: 'quit' if n == 11 else None)
    old = next(tmp_path.iterdir())
    for name in ('collect.json', 'truth.json'):
        (old / name).unlink()
    with open(old / 'trajectory.csv', 'a', encoding='utf-8') as f:
        f.write('123.4567,1.0')                       # 最后一行只写了一半
    code, text = audit(tmp_path, capsys)
    assert code == 1 and '强行终止' in text and '无法核对标签' in text
    slots = resume_plan(old, config(1), PressParams().to_dict())
    assert sum(bool(s.done_in) for s in slots) == 10
    run_collect(tmp_path, slots=slots, part=1, resumed_from=old.name)
    code, text = audit(tmp_path, capsys)
    assert code == 0 and '完成 25 个' in text
    edit_csv(old, 'presses.csv', lambda r: r[2].update(label=flip(r[2])))       # 第一段的标签也照样核对
    assert '标签是' in audit(tmp_path, capsys)[1]


def swap(name, **change):
    return lambda d: edit_csv(d, name, lambda r: r[2].update({k: v(r[2]) for k, v in change.items()}))


def flip(r):
    return {'hard': 'soft', 'soft': 'hard'}[r['label']]


COLLECT_DAMAGE = {
    '标签': swap('presses.csv', label=flip),
    '轨迹显示在': swap('presses.csv', row=lambda r: r['col'] if r['col'] != r['row'] else str((int(r['row']) + 1) % 5)),
    '接触坐标': swap('collect.csv', x_mm=lambda r: str(float(r['x_mm']) + 5)),
    '状态记为': swap('collect.csv', status=lambda r: 'off_target'),
    '计划位': swap('collect.csv', plan_id=lambda r: '9'),
    '一一对应': lambda d: edit_csv(d, 'collect.csv', lambda r: r[:-1]),
    '第 1 轮不是': lambda d: edit_csv(d, 'plan.csv', lambda r: r[0].update(row=r[1]['row'], col=r[1]['col'])),
    'collect.json 的 filled': lambda d: edit_json(d, 'collect.json', filled=99),
    '缺少文件：plan.csv': lambda d: (d / 'plan.csv').rename(d / 'x.bak'),
    '不是有效数字': swap('presses.csv', stiffness=lambda r: 'nan'),
}


@pytest.mark.parametrize('word', COLLECT_DAMAGE)
def test_collect_audit_catches_damage(tmp_path, capsys, word):
    folder, *_ = run_collect(tmp_path)
    COLLECT_DAMAGE[word](folder)
    code, text = audit(tmp_path, capsys)
    assert code == 1 and word in text, text


def test_reused_curve_and_wrong_backend_are_reported(tmp_path, capsys):
    folder, *_ = run_collect(tmp_path)
    levels = table(folder, 'levels.csv')
    n = [r['press'] for r in levels].count
    pair = next((a, b) for a in range(1, 26) for b in range(a + 1, 26) if n(str(a)) == n(str(b)))
    source = [(r['force'], r['depth']) for r in levels if r['press'] == str(pair[0])]

    def copy(rows):
        for r, (f, d) in zip([r for r in rows if r['press'] == str(pair[1])], source):
            r.update(force=f, depth=d)
    edit_csv(folder, 'levels.csv', copy)
    assert '完全相同' in audit(tmp_path, capsys)[1]
    assert '不是 gazebo' in audit(tmp_path, capsys, '--backend', 'gazebo')[1]
    folder.rename(tmp_path / 'other')
    (tmp_path / 'gazebo').mkdir()
    (tmp_path / 'other').rename(tmp_path / 'gazebo' / folder.name)
    assert '放在了 gazebo 目录里' in audit(tmp_path, capsys)[1]
    with pytest.raises(SystemExit):
        mock_game.main(['collect', '--name', 'Gazebo_batch'])


def test_collect_with_the_real_follower(tmp_path, capsys):
    """真实从端进程：采几个就断开，再续采完；同一格子不重不漏。"""
    try:
        follower = mock_game.find_follower(os.environ.get('MOCK_FOLLOWER'))
    except SystemExit:
        pytest.skip('没有编译 mock_follower')
    args = ['collect', '--reps', '1', '--realistic', '--follower', follower, '--port', '54061', '--log_dir', str(tmp_path)]
    link, count = mock_game.Link.frames, [0]

    def cut(self, goal):
        for frame in link(self, goal):
            count[0] += 1
            if count[0] == 3000:
                raise KeyboardInterrupt
            yield frame
    mock_game.Link.frames = cut
    try:
        mock_game.main(args)
    finally:
        mock_game.Link.frames = link
    root = tmp_path / 'mock_follower'
    first = next(root.iterdir())
    done = json.loads((first / 'collect.json').read_text(encoding='utf-8'))
    assert 0 < done['filled'] < 25 and not done['complete']
    mock_game.main([*args, '--resume', str(first)])
    capsys.readouterr()
    code, text = audit(root, capsys, '--backend', 'mock_follower')
    assert code == 0, text


# ================ E09 标定与盲测 ================
def result_for(k, c0=0.0, params=PressParams()):
    levels, stop, end = levels_for(k, c0)
    return judge_levels(levels, stop, params, end)


def labeled(root, name, rows, params=PressParams(), backend='panda'):
    """rows：[(标签, PressResult)]。写成与真实记录相同的 run.json + presses.csv + levels.csv。

    backend 只是测试里填的来源，用来检查放行规则；数据是合成的。"""
    rec = Recorder(root, name)
    rec.begin({'backend': backend}, params=params)
    for i, (label, r) in enumerate(rows, start=1):
        rec.press(PressRecord(i, float(i), (0, 1), (0, 1), True, 1, r, r.verdict, routes=NO_ROUTES, t_start=i - 0.5), label)
    rec.close()
    return rec.dir / 'presses.csv'


C0 = 0.05
FIT = [('steel', 1e6)] * 3 + [('hard', k) for k in (7, 8, 9)] + [('medium', k) for k in (1.6, 1.8, 2.0)] + [
    ('soft', 0.38), ('soft_edge', 0.4), ('soft', 0.55)]      # soft_edge 是旧标签，按 soft 读入


def rows_for(items, params=PressParams(c0=C0)):
    return [(label, result_for(k, C0, params)) for label, k in items]


@pytest.fixture
def calibrated(tmp_path):
    path = labeled(tmp_path, 'calib', rows_for(FIT))
    assert experiment.main(['calibrate', str(path), '--out', str(tmp_path / 'press.yaml')]) == 0
    params = PressParams.from_dict(yaml.safe_load((tmp_path / 'press.yaml').read_text(encoding='utf-8')))
    return path, params, tmp_path / 'press.yaml'


def test_calibrate_recovers_c0_and_freezes_the_config(calibrated, tmp_path):
    path, params, out = calibrated
    assert params.c0 == pytest.approx(C0, abs=1e-4) and 0.55 < params.k_soft_max < params.k_medium_min < 1.6
    assert 2.0 < params.k_medium_max < params.k_hard_min < 7
    assert set(yaml.safe_load(out.read_text(encoding='utf-8'))) == {*BOUNDS, 'c0'}
    presses = read_labeled(path)
    assert fit_c0(presses) == pytest.approx(C0, abs=1e-4)
    assert [k for _, k in stiffness_rows(presses, C0)] == pytest.approx([k for _, k in FIT[3:]], rel=1e-3)
    record = json.loads((tmp_path / 'press.calib.json').read_text(encoding='utf-8'))
    assert record['releasable'] and len(record['presses']) == 12 and record['counts'] == {'steel': 3, 'hard': 3, 'medium': 3, 'soft': 3}
    assert [p.edge for p in presses if p.label == 'soft'] == [False, True, False]      # 邻接信息还在


BLIND = [('hard', 8), ('hard', 7.5), ('medium', 1.7), ('medium', 1.9), ('soft', 0.4), ('soft_edge', 0.52)]


def test_independent_check_set_passes(calibrated, tmp_path, capsys):
    _, params, out = calibrated
    path = labeled(tmp_path, 'blind', rows_for(BLIND, params), params)
    assert experiment.main(['blind', str(path), '--params', str(out)]) == 0
    text = capsys.readouterr().out
    assert '共 6 次：正确 6，错误 0，不确定 0，无效 0' in text and '满足放行条件' in text


def test_check_set_must_be_independent(calibrated, capsys):
    path, _, out = calibrated
    assert experiment.main(['blind', str(path), '--params', str(out)]) == 1       # 拿标定数据当盲测
    assert '已经用过，核对集必须另采' in capsys.readouterr().out
    out.with_suffix('.calib.json').unlink()
    assert experiment.main(['blind', str(path), '--params', str(out)]) == 1
    assert '没有标定记录' in capsys.readouterr().out


def report_for(tmp_path, rows, params=PressParams()):
    presses = read_labeled(labeled(tmp_path, 'b', rows))
    return evaluate(presses, params), presses


def test_only_the_last_step_hard_is_uncertain(tmp_path):
    """审查单的例子：只有末段像硬块，在线判“临界”。盲测不能因为末段数值约 10 就算正确。"""
    r = judge_levels([(1, 0), (2, 2), (3, 4), (4, 6), (5, 6.1)], Stop.MAX_FORCE, PressParams(), (5, 6.1))
    assert r.verdict is Cell.UNKNOWN and r.stiffness == pytest.approx(10)
    report, _ = report_for(tmp_path, [('hard', r), ('hard', result_for(8.0))])
    assert report.matrix['hard'] == {'不确定': 1, '硬': 1} and report.correct('hard') == 1 and not report.changed


def test_every_kind_of_failure_stays_in_the_denominator(tmp_path):
    slip = judge_levels(*levels_for(8.0)[:2], PressParams(), levels_for(8.0)[2], slip=20.0)
    lost = PressResult(Cell.UNKNOWN, '测量无效：断线', quality=Quality.INVALID)
    rows = [('hard', judge_levels([(1, 0)], Stop.TIMEOUT, PressParams(), (1, 0))),            # 超时，没有刚度数值
            ('hard', slip), ('soft', judge_levels([(1, 0)], Stop.COMM_LOST, PressParams())),
            ('soft_edge', result_for(8.0)),                                                   # 邻硬软误判成硬
            ('soft', lost), ('hard', result_for(0.4)), ('steel', result_for(100.0))]
    assert slip.quality is Quality.INVALID and slip.stiffness is not None
    report, presses = report_for(tmp_path, rows)
    assert report.total == 6
    assert report.matrix == {'hard': {'不确定': 1, '无效': 1, '软': 1}, 'medium': {}, 'soft': {'无效': 2, '硬': 1}}
    assert [(p.label, p.edge) for p in report.false_pass] == [('soft', True)] and [p.label for p in report.false_block] == ['hard']
    assert report.recall('hard') == 0 and report.recall('medium') is None and report.balanced() is None
    text = ' '.join(release_problems(report, presses, PressParams(), None))
    assert '软格或中等格误判为硬 1 次：停止整图' in text and '硬格误判为不可通行 1 次' in text and '中判断正确 0 次' in text


def test_replay_with_another_config_is_reported(tmp_path):
    """采核对集时用的配置与冻结配置不同：列出差异，不放行。"""
    report, presses = report_for(tmp_path, [('hard', result_for(4.0))], PressParams(k_hard_min=6.0))
    (press, old, new), = report.changed
    assert (old, new) == ('硬', '不确定') and any('不是这份配置' in v for v in release_problems(report, presses,
                                                                                      PressParams(), None))


def test_old_method_records_cannot_be_replayed(tmp_path):
    old = PressResult(Cell.HARD, '硬（压入很浅，按刚度下限判断）', stiffness=9.0)
    report, presses = report_for(tmp_path, [('hard', old)])
    assert report.matrix['hard'] == {'硬': 1} and report.unreplayable == 1
    assert any('不能重放' in v for v in release_problems(report, presses, PressParams(), None))


@pytest.mark.parametrize('drop,word', [('steel', '钢块 2/3'), ('hard', '硬 2/3'), ('medium', '中 2/3'), ('soft', '软 2/3')])
def test_too_few_presses_give_no_config(tmp_path, capsys, drop, word):
    i = [label for label, _ in FIT].index(drop)
    rows = rows_for(FIT[:i] + FIT[i + 1:]) + [(drop, judge_levels([(1, 0)], Stop.OPERATOR_LIFT, PressParams()))]   # 无效的不算数
    out = tmp_path / 'press.yaml'
    assert experiment.main(['calibrate', str(labeled(tmp_path, 'c', rows)), '--out', str(out)]) == 1
    assert word in capsys.readouterr().err and not out.exists()


def test_without_steel_only_a_simulation_config_is_written(tmp_path, capsys):
    rows = [(label, result_for(k)) for label, k in FIT[3:]]
    path, out = labeled(tmp_path, 'c', rows), tmp_path / 'press.yaml'
    assert experiment.main(['calibrate', str(path), '--out', str(out)]) == 1 and not out.exists()
    assert experiment.main(['calibrate', str(path), '--out', str(out), '--simulation']) == 0
    assert out.read_text(encoding='utf-8').startswith('# 仅供仿真') and '不能用于真机' in capsys.readouterr().out
    params = PressParams.from_dict(yaml.safe_load(out.read_text(encoding='utf-8')))
    check = labeled(tmp_path, 'b', [(label, result_for(k)) for label, k in BLIND])
    assert params.c0 == 0 and experiment.main(['blind', str(check), '--params', str(out)]) == 1
    assert '只能用于仿真' in capsys.readouterr().out


def test_labeled_table_must_be_complete(tmp_path):
    path = labeled(tmp_path, 'c', rows_for(FIT))
    with pytest.raises(ValueError, match='坐标方向'):
        stiffness_rows(read_labeled(path), 1.0)
    edit_csv(path.parent, 'presses.csv', lambda r: r + [dict(r[0])])
    with pytest.raises(ValueError, match='重复'):
        read_labeled(path)
    path = labeled(tmp_path, 'd', rows_for(FIT))
    path.with_name('levels.csv').rename(tmp_path / 'x')
    with pytest.raises(ValueError, match='没有这次按压的逐级数据'):
        read_labeled(path)
    path = labeled(tmp_path, 'e', rows_for(FIT))
    edit_csv(path.parent, 'presses.csv', lambda r: r[0].update(label=''))
    with pytest.raises(ValueError, match='label'):
        read_labeled(path)


@pytest.mark.parametrize('name,row,column,value', [
    ('presses.csv', 0, 'compliance', 'nan'), ('presses.csv', 0, 'compliance', 'inf'), ('presses.csv', 0, 'compliance', '0.9'),
    ('presses.csv', 4, 'stiffness', 'nan'), ('presses.csv', 4, 'end_force', 'nan'), ('levels.csv', 0, 'force', 'nan'),
    ('levels.csv', 9, 'depth', 'inf'), ('presses.csv', 2, 'stop', 'XX')])
def test_bad_numbers_never_give_a_config(tmp_path, capsys, name, row, column, value):
    """标定数据里的无效数字、与逐级数据对不上的柔度：指出是哪一行，不输出配置。"""
    path, out = labeled(tmp_path, 'c', rows_for(FIT)), tmp_path / 'press.yaml'
    edit_csv(path.parent, name, lambda r: r[row].update({column: value}))
    assert experiment.main(['calibrate', str(path), '--out', str(out)]) == 1
    assert '行' in capsys.readouterr().err and not out.exists()


def test_an_invalid_press_may_contain_nan(tmp_path):
    """因数据异常作废的按压，本来就可能带 nan：留在分母里，不报错。"""
    bad = judge_levels([(1, 0)], Stop.BAD_DATA, PressParams(), (float('nan'), float('nan')))
    report, _ = report_for(tmp_path, [('hard', bad), ('hard', result_for(8.0))])
    assert report.matrix['hard'] == {'无效': 1, '硬': 1}


# ================ E10 整局汇总 ================
def wrong_board_game(root, name):
    """8 格都读成硬，其中 D1、E1 实际是软格：能到终点，但核验不通过。"""
    g = Game(root, load_board(2), name, hazard=None)
    for cell in ((0, 1), (0, 2), (0, 3), (0, 4), (1, 4), (2, 4), (3, 4), (4, 4)):
        g.press(cell, 8.0)
        g.idle(0.6)
    g.idle(6)
    g.finish()
    return g


def good_game(root, name):
    g = Game(root, load_board(2), name)
    g.play()
    g.finish()
    return g


def summary(capsys, *args):
    code = experiment.main(['summary', *map(str, args)])
    return code, capsys.readouterr().out


def test_reaching_the_goal_is_not_yet_a_success(tmp_path, capsys):
    g = wrong_board_game(tmp_path, 'P01')
    assert (g.result['outcome'], g.result['correct'], len(g.result['false_pass']), g.result['score']) == ('done', False, 2, None)
    code, text = summary(capsys, tmp_path)
    assert '到达终点 1/1：核验成功 0/1，核验失败 1/1，无法核验 0/1' in text
    assert '用时 无' in text and '按压 无' in text and '得分 无' in text


def test_mixed_folder_is_counted_run_by_run(tmp_path, capsys):
    good = good_game(tmp_path, 'P01')
    wrong_board_game(tmp_path, 'P02')
    late = Game(tmp_path, load_board(2), 'P03', time_limit=5.0)
    late.press((0, 1))
    late.idle(10)
    late.finish()
    blind = Game(tmp_path, load_board(2), 'P04')                     # 没有真实布局
    blind.play()
    blind.rec.finish(blind.s)
    broken = good_game(tmp_path, 'P05')
    (broken.rec.dir / 'result.json').rename(tmp_path / 'x')
    again = good_game(tmp_path, 'P01')                               # 同名重录
    trial = good_game(tmp_path, 'TRIAL')
    code, text = summary(capsys, tmp_path)
    assert '全部 7 局。没有给名单' in text and '到达终点 5/7：核验成功 3/7，核验失败 1/7，无法核验 1/7' in text
    assert '未到达 1/7，没有结果 1/7' in text and '（n = 3）' in text

    roster = tmp_path / 'roster.csv'
    names = [good.rec.run_id, 'P02', 'P03', 'P04', 'P05', 'P06']
    roster.write_text('run_id,kind\n' + ''.join(f'{n},formal\n' for n in names) + f'{again.rec.run_id},retake\nTRIAL,trial\n',
                      encoding='utf-8')
    code, text = summary(capsys, tmp_path, '--roster', roster)
    assert code == 1 and 'P06 在名单里，但没有记录' in text
    assert '正式首测 6 局' in text and '到达终点 3/6：核验成功 1/6，核验失败 1/6，无法核验 1/6' in text
    assert '未到达 1/6，没有结果 2/6' in text
    assert f'平均 {good.result["actual_time"]:.1f}，' in text and '（n = 1）' in text
    assert trial.rec.run_id + ' trial' in text

    roster.write_text('run_id,kind\nP01,formal\n', encoding='utf-8')
    code, text = summary(capsys, tmp_path, '--roster', roster)
    assert code == 1 and 'P01 对应多个目录' in text and '没有结果 1/1' in text


def test_scores_of_another_version_are_left_out(tmp_path, capsys):
    g = good_game(tmp_path, 'P01')                     # 旧格式：没有 run.json，result.json 里也没有 run_id
    (g.rec.dir / 'run.json').unlink()
    old = json.loads((g.rec.dir / 'result.json').read_text(encoding='utf-8'))
    del old['run_id']
    (g.rec.dir / 'result.json').write_text(json.dumps({**old, 'scoring_version': 'old'}), encoding='utf-8')
    assert '得分 无；另有 1 局的计分版本不同，未计入' in summary(capsys, tmp_path)[1]


def test_copied_folder_is_counted_once(tmp_path, capsys):
    import shutil
    g = good_game(tmp_path / 'a', 'P01')
    shutil.copytree(g.rec.dir, tmp_path / 'b' / g.rec.run_id)
    code, text = summary(capsys, tmp_path)
    assert code == 1 and '出现 2 次，只算第一份' in text and '全部 1 局' in text


BAD_RUN = {
    '用时为空': lambda d: edit_json(d, 'result.json', actual_time=None),
    '用时是 nan': lambda d: edit_json(d, 'result.json', actual_time=float('nan')),
    '用时是文字': lambda d: edit_json(d, 'result.json', actual_time='x'),
    '按压数为空': lambda d: edit_json(d, 'result.json', actual_presses=None),
    '得分是文字': lambda d: edit_json(d, 'result.json', score='x'),
    '误通行是数字': lambda d: edit_json(d, 'result.json', false_pass=3),
    '用时被改小': lambda d: edit_json(d, 'result.json', actual_time=1.0),
    '结论与误通行矛盾': lambda d: edit_json(d, 'result.json', false_pass=[[0, 1]]),
    'run.json 损坏': lambda d: (d / 'run.json').write_bytes(b'\xff'),
    'run.json 丢失': lambda d: (d / 'run.json').unlink(),
    '按压表损坏': lambda d: (d / 'presses.csv').write_bytes(b'\xff\x00'),
}


@pytest.mark.parametrize('what', BAD_RUN)
def test_a_run_that_fails_the_audit_is_not_averaged(tmp_path, capsys, what):
    """一局坏数据：不能让整批汇总崩溃，也不能进入平均；仍留在分母里。"""
    good = good_game(tmp_path, 'P01')
    bad = good_game(tmp_path, 'P02')
    BAD_RUN[what](bad.rec.dir)
    roster = tmp_path / 'roster.csv'
    roster.write_text('run_id,kind\nP01,formal\nP02,formal\n', encoding='utf-8')
    code, text = summary(capsys, tmp_path, '--roster', roster)
    assert code == 1 and '核验成功 1/2' in text and '日志检查未通过 1/2' in text, text
    assert f'平均 {good.result["actual_time"]:.1f}，' in text and '（n = 1）' in text and '平均 nan' not in text
    assert any(line.startswith('✗') and bad.rec.run_id in line for line in text.splitlines())


def test_old_format_with_bad_numbers_is_left_out(tmp_path, capsys):
    folder = tmp_path / 'old'
    folder.mkdir()
    (folder / 'result.json').write_text('{"outcome": "done", "correct": true, "duration_s": NaN, "total_presses": 8}',
                                        encoding='utf-8')
    code, text = summary(capsys, tmp_path)
    assert code == 1 and '日志检查未通过 1/1' in text and '用时 无' in text


def test_csv_header_order_is_unchanged(tmp_path):
    """旧脚本按列名或位置读 presses.csv：原有列的顺序不能变。"""
    g = good_game(tmp_path, 'P01')
    with open(g.rec.dir / 'presses.csv', encoding='utf-8', newline='') as f:
        head = next(csv.reader(f))
    assert head[:3] == ['index', 't', 'row'] and head[-3:] == ['label', 't_start', 'run_id']


# ================ 实验 A：三类识别的汇总 ================
def test_materials_report_keeps_every_slot_in_the_denominator(tmp_path, capsys):
    """中等格一次读成硬、一个计划位没完成：都留在分母里，误放行单独列出。"""
    wrong, never = (1, 1), (0, 4)
    run_collect(tmp_path, lambda n, c: {'k': 8.0} if c == wrong else {'stop': Stop.BAD_DATA} if c == never else None)
    assert experiment.main(['materials', str(tmp_path)]) == 0
    text = capsys.readouterr().out
    assert '计划位 25，完成 24；按压 27 次，其中无效 3' in text
    assert '18/18' in text and '2/3' in text and '3/4' in text and '误放行（中或软判成硬）1 次' in text
    assert '三类等权平均召回 80.6%' in text
