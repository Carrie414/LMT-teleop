"""第二轮独立复测（2027-01-01，基线 56eb31a）的反例 E14–E22，以及每一项的边界和正常对照。

数据都是合成的，不连接设备。每个反例只破坏被测的那一个因素，并检查报出的是对应的原因。
"""
import json

import pytest
import yaml
from test_experiments import (BLIND, FIT, audit, calibrated, good_game, labeled, rows_for,  # noqa: F401
                              run_collect)
from test_explorer_node import Msg, make_node, node_module  # noqa: F401
from test_runs import Game, edit_csv, edit_json, table

from tactile_explorer import check_collect, check_run, experiment
from tactile_explorer.maps import load_board
from tactile_explorer.press import DATA_GAP, PressParams, Stop, check_levels
from tactile_explorer.recorder import Recorder
from tactile_explorer.session import Outcome


def test_normal_baseline(tmp_path):
    """对照组：正常整局可以独立复算。"""
    assert not check_run.Run(good_game(tmp_path, 'normal').rec.dir).errors


# ================ E14 活动局重置时写盘失败 ================
def broken_disk(monkeypatch, names=('result.json',)):
    original = Recorder.save

    def fail(self, name, data):
        if name in names:
            raise OSError('synthetic write failure')
        return original(self, name, data)
    monkeypatch.setattr(Recorder, 'save', fail)
    return lambda: monkeypatch.setattr(Recorder, 'save', original)


@pytest.fixture
def reset_failed(node_module, tmp_path, monkeypatch):  # noqa: F811
    """一局进行到一半要求重置，result.json 写不进去。"""
    node, fake, clock, feed = make_node(node_module, tmp_path, monkeypatch, press_source='assist')
    feed(fake.idle(0.1))
    feed(fake.press(*node.session.cell_center(node.session.target), k=8.0))
    repair = broken_disk(monkeypatch)
    assert not node.on_reset(None, Msg()).success
    yield node, fake, clock, feed, repair
    node.recorder.close()


def test_reset_during_recording(reset_failed, tmp_path):
    node, fake, clock, feed, repair = reset_failed
    old, presses = node.recorder, len(node.session.presses)
    feed(fake.press(*node.session.cell_center(node.session.target), k=8.0))     # 还有数据进来：旧局不再更新
    assert node.recorder is old and len(node.session.presses) == presses and not node.saved
    repair()
    clock[0] += 2
    fake.t += 2
    node.watch()
    assert node.saved and node.recorder is old
    saved = {f.name: f.read_bytes() for f in old.dir.iterdir()}
    feed(fake.idle(0.02))
    assert node.on_reset(None, Msg()).success and node.recorder is not old
    feed(fake.idle(0.1))
    assert saved == {f.name: f.read_bytes() for f in old.dir.iterdir()}          # 旧记录没有被追加或覆盖
    assert len([d for d in tmp_path.iterdir() if d.is_dir()]) == 2               # 新局只建了一次
    assert json.loads((old.dir / 'result.json').read_text(encoding='utf-8'))['outcome'] == 'aborted'
    assert check_run.Run(old.dir).errors == []


def test_robot_stop_while_the_save_is_pending(reset_failed):
    """等待保存期间机械臂保护停止：照常终止，不能因为文件已关闭而出错。"""
    node, fake, clock, _, repair = reset_failed
    clock[0] += 0.1
    node.on_press(Msg(data=[fake.id, fake.id, 0, int(Stop.ROBOT_STOP), 0, 0, 0, 0, 0, 0, 0, 0] + [0.0] * 10))
    assert node.session.outcome is Outcome.FAULT and not node.saved
    repair()
    clock[0] += 2
    node.watch()
    assert node.saved and node.result['outcome'] == 'fault'
    assert not node.on_reset(None, Msg()).success                                # 保护停止没有解除，不能开新局
    assert check_run.Run(node.recorder.dir).errors == []


def test_new_folder_cannot_be_created(node_module, tmp_path, monkeypatch):  # noqa: F811
    """旧局存好了，但新目录写不进去：停在旧局，不留下半个新局；修好后可以再开。"""
    node, fake, _, feed = make_node(node_module, tmp_path, monkeypatch, press_source='assist')
    feed(fake.idle(0.1))
    old = node.recorder
    repair = broken_disk(monkeypatch, ('run.json',))
    answer = node.on_reset(None, Msg())
    assert not answer.success and '新的记录目录' in answer.message and node.recorder is old and node.saved
    feed(fake.idle(0.1))
    repair()
    assert node.on_reset(None, Msg()).success and node.recorder is not old
    node.recorder.close()


# ================ E15 主循环自己卡住 ================
def stalled(tmp_path, gap):
    g = Game(tmp_path, load_board(2))
    g.press((0, 1), k=8)
    before, g.fake.t = g.s.car, g.fake.t + gap
    g.feed(g.fake.idle(0.005))
    return g, before


@pytest.mark.parametrize('gap', [DATA_GAP + 0.01, 1.0, 30.0])
def test_stalled_update(tmp_path, gap):
    g, before = stalled(tmp_path, gap)
    try:
        assert g.s.car == before, '恢复首帧不能把中断时间换成一步移动'
        kinds = [e[1] for e in g.s.events]
        assert kinds.count('hold') == kinds.count('release') == 1
        (held,), (released,) = ([e[0] for e in g.s.events if e[1] == k] for k in ('hold', 'release'))
        assert released - held == pytest.approx(gap, abs=0.011)
        g.feed(g.fake.idle(g.s.planner.times.car - 0.02))
        assert g.s.car == before                                # 重新等满一步
        g.feed(g.fake.idle(0.04))
        assert g.s.car != before
        g.play()
        assert g.finish().errors == [] and g.s.seconds > gap    # 停顿照常计时
    finally:
        g.rec.close()


def test_short_jitter_is_not_a_stall(tmp_path):
    g, _ = stalled(tmp_path, DATA_GAP - 0.02)
    g.rec.close()
    assert 'hold' not in [e[1] for e in g.s.events]


def test_stall_after_interrupt_is_recorded_once(tmp_path):
    """定时器先发现中断、随后主循环也卡住：只有一次停车。"""
    g = Game(tmp_path, load_board(2))
    g.press((0, 1), k=8)
    g.s.interrupt(g.fake.t + 0.1)
    g.fake.t += 1.0
    g.feed(g.fake.idle(0.005))
    g.rec.close()
    assert [e[1] for e in g.s.events].count('hold') == 1


# ================ E16 钢块没有逐级数据 ================
def only_levels(path, steel, keep):
    """steel 里的钢块按压只留下前 keep 级。"""
    edit_csv(path.parent, 'levels.csv', lambda rs: [r for r in rs if int(r['press']) not in steel or int(r['level']) < keep])


@pytest.mark.parametrize('steel,keep', [((1, 2, 3), 1), ((1,), 1), ((1, 2, 3), 2)])
def test_missing_steel_levels(tmp_path, capsys, steel, keep):
    path, out = labeled(tmp_path, 'fit', rows_for(FIT)), tmp_path / 'press.yaml'
    only_levels(path, steel, keep)
    assert experiment.main(['calibrate', str(path), '--out', str(out)]) != 0
    err = capsys.readouterr().err
    assert not out.exists() and ('钢块' in err or '柔度记为' in err)


def test_steel_stopped_by_timeout_does_not_count(tmp_path, capsys):
    path, out = labeled(tmp_path, 'fit', rows_for(FIT)), tmp_path / 'press.yaml'
    edit_csv(path.parent, 'presses.csv', lambda r: r[0].update(stop='TIMEOUT', quality='uncertain', compliance=''))
    assert experiment.main(['calibrate', str(path), '--out', str(out)]) != 0
    assert '钢块 2/3' in capsys.readouterr().err and not out.exists()


# ================ E17 冻结后改动参数、采集来源 ================
def blind_with(tmp_path, out, rows, params, capsys, change=None, backend='panda', name='blind'):
    path = labeled(tmp_path, name, rows, params, backend)
    if change:
        values = {**yaml.safe_load(out.read_text(encoding='utf-8')), **change}
        out.write_text(yaml.safe_dump(values), encoding='utf-8')
    code = experiment.main(['blind', str(path), '--params', str(out)])
    return code, capsys.readouterr().out


def test_frozen_parameters_pass(calibrated, tmp_path, capsys):  # noqa: F811
    _, params, out = calibrated
    assert blind_with(tmp_path, out, rows_for(BLIND, params), params, capsys)[0] == 0


@pytest.mark.parametrize('name,value', [('max_slip', 999.0), ('depth_tol', 0.2), ('k_max', 20.0), ('max_depth', 9.0),
                                        ('k_medium_min', 1.3)])
def test_changed_replay_parameter(calibrated, tmp_path, capsys, name, value):  # noqa: F811
    """配置文件里只写了三个标定值，其余用默认值；任何一个生效参数变了都要重新标定。"""
    _, params, out = calibrated
    code, text = blind_with(tmp_path, out, rows_for(BLIND, params), params, capsys, {name: value})
    assert code != 0 and f'与标定记录不符：{name}' in text


def test_check_set_collected_with_other_parameters(calibrated, tmp_path, capsys):  # noqa: F811
    _, params, out = calibrated
    other = PressParams.from_dict({**params.to_dict(), 'max_slip': 20.0})
    code, text = blind_with(tmp_path, out, rows_for(BLIND, params), other, capsys)
    assert code != 0 and '采集时生效的参数与冻结配置不同：max_slip' in text


def test_simulated_or_unknown_data_cannot_release(calibrated, tmp_path, capsys):  # noqa: F811
    _, params, out = calibrated
    code, text = blind_with(tmp_path, out, rows_for(BLIND, params), params, capsys, backend='mock_follower')
    assert code != 0 and '不是真机数据' in text
    path = labeled(tmp_path, 'bare', rows_for(BLIND, params), params)
    (path.parent / 'run.json').unlink()
    assert experiment.main(['blind', str(path), '--params', str(out)]) != 0
    assert '没有 run.json' in capsys.readouterr().out


def test_old_calibration_record_is_not_enough(calibrated, tmp_path, capsys):  # noqa: F811
    """旧格式只存了三个值：不能证明其余参数没变，要求重新标定。"""
    _, params, out = calibrated
    f = out.with_suffix('.calib.json')
    record = json.loads(f.read_text(encoding='utf-8'))
    del record['format']
    f.write_text(json.dumps({**record, 'params': {k: record['params'][k] for k in ('k_soft_max', 'k_hard_min', 'c0')}}),
                 encoding='utf-8')
    code, text = blind_with(tmp_path, out, rows_for(BLIND, params), params, capsys)
    assert code != 0 and '旧格式' in text


# ================ E18 正式局的结果缺失或损坏 ================
@pytest.mark.parametrize('bad', ['{', '[]', None])
def test_missing_formal_result(tmp_path, capsys, bad):
    good_game(tmp_path, 'P01')
    result = good_game(tmp_path, 'P02').rec.dir / 'result.json'
    result.unlink() if bad is None else result.write_text(bad, encoding='utf-8')
    roster = tmp_path / 'roster.csv'
    roster.write_text('run_id,kind\n' + ''.join(f'{d.name},formal\n' for d in sorted(tmp_path.iterdir()) if d.is_dir()),
                      encoding='utf-8')
    assert experiment.main(['summary', str(tmp_path), '--roster', str(roster)]) != 0
    text = capsys.readouterr().out
    assert '到达终点 1/2' in text and '没有结果 1/2' in text and '✗ P02' in text


def test_a_lost_game_is_not_a_broken_log(tmp_path, capsys):
    g = Game(tmp_path, load_board(2), 'P01', time_limit=145.0)
    g.press((0, 1), k=8)
    g.idle(g.s.time_limit)
    g.finish()
    assert g.result['outcome'] == 'timeout' and experiment.main(['summary', str(tmp_path)]) == 0
    assert '未到达 1/1' in capsys.readouterr().out


# ================ E19 级差和位移 ================
@pytest.mark.parametrize('index,change,stop,word', [
    (1, dict(force=1.1, depth=.0125), Stop.BAD_DATA, '力差不足'),
    (2, dict(force=3.0, depth=-0.2), Stop.DEPTH_REVERSED, '反向'),
    (1, dict(depth='nan'), Stop.BAD_DATA, '无效数字')])
def test_invalid_levels_are_rejected(tmp_path, index, change, stop, word):
    d = good_game(tmp_path, 'P01').rec.dir
    points = [(float(r['force']), float(r['depth'])) for r in table(d, 'levels.csv') if r['press'] == '1']
    points[index] = float(change.get('force', points[index][0])), float(change['depth'])
    assert check_levels(points, PressParams()) is stop                     # 在线规则也拒绝
    edit_csv(d, 'levels.csv', lambda rows: rows[index].update(change))
    assert any(word in e for e in check_run.Run(d).errors)


def test_over_corrected_displacement_is_rejected(tmp_path):
    """c0 改大以后，扣除系统变形的位移明显为负。"""
    d = good_game(tmp_path, 'P01').rec.dir
    press = json.loads((d / 'run.json').read_text(encoding='utf-8'))['press']
    edit_json(d, 'run.json', press={**press, 'c0': 0.5})
    assert any('位移明显为负' in e for e in check_run.Run(d).errors)


def test_force_step_at_the_limit_is_accepted(tmp_path):
    """正好 0.3 N、写进日志时舍入到 4 位小数：不能因为精度误报。"""
    d = good_game(tmp_path, 'P01').rec.dir
    run = check_run.Run(d)
    p = dict(index=99, stop='MAX_FORCE', reason='软', capped='0', stiffness=0.5, end_force=1.6, end_depth=1.2)
    run._recompute(p, [(1.0000, 0.0), (1.2999, 0.6), (1.5999, 1.2)], run.run['press'])
    assert not [e for e in run.errors if '力差' in e]


# ================ E20 最终路线 ================
def test_path_is_checked_cell_by_cell(tmp_path):
    d = good_game(tmp_path, 'P01').rec.dir
    path = json.loads((d / 'result.json').read_text(encoding='utf-8'))['path']
    for bad, word in (([[0, 0], [4, 4]], '逐格相邻'), (path[:-1], '终点'), (path[1:][:1] + path[1:], '重复经过'),
                      ([[0, 0], [1, 0], *path[1:]], '逐格相邻'), ([*path[:-1], [4, 5], path[-1]], '板外'),
                      ([[9, 9], *path[1:]], '板外'), ([], '没有 path')):
        edit_json(d, 'result.json', path=bad)
        assert any(word in e for e in check_run.Run(d).errors), bad
    edit_json(d, 'result.json', path=path)
    assert check_run.Run(d).errors == []


# ================ E21 接触帧 ================
def insert_frame(folder, press, dt, **change):
    t = float(table(folder, 'presses.csv')[press]['t_start'])

    def edit(rows):
        i = next(i for i, row in enumerate(rows) if float(row['t']) == t)
        extra = {**rows[i], 't': f'{t + dt:.4f}', 'normal_force': '0.0'}
        extra.update({k: str(v) for k, v in change.items()})
        rows.insert(i + (dt > 0), extra)
    edit_csv(folder, 'trajectory.csv', edit)


def test_collect_before_contact(tmp_path):
    """接触前 1 ms 的接近帧不能代替准确的接触帧。"""
    d, _, _ = run_collect(tmp_path)
    x = float(next(r for r in table(d, 'trajectory.csv') if r['t'] == table(d, 'presses.csv')[0]['t_start'])['x_mm'])
    insert_frame(d, 0, -0.001, x_mm=x + 0.005)
    assert not check_collect.Part(d).errors


@pytest.mark.parametrize('dt', [-0.001, 0.001])
def test_neighbouring_frame_does_not_move_the_contact(tmp_path, dt):
    d = good_game(tmp_path, 'P01').rec.dir
    insert_frame(d, 0, dt, x_mm=-999.0)          # 旁边一帧在板外，接触帧本身正确
    assert check_run.Run(d).errors == []


def test_two_frames_at_the_contact_time_are_ambiguous(tmp_path):
    d = good_game(tmp_path, 'P01').rec.dir
    insert_frame(d, 0, 0.0, x_mm=-90.0)
    assert any('无法确定按的是哪一格' in e for e in check_run.Run(d).errors)


def test_contact_in_another_cell_is_still_reported(tmp_path):
    d = good_game(tmp_path, 'P01').rec.dir
    t = table(d, 'presses.csv')[0]['t_start']
    edit_csv(d, 'trajectory.csv', lambda rows: next(r for r in rows if r['t'] == t).update(x_mm='80.0'))
    assert any('轨迹显示在' in e for e in check_run.Run(d).errors)


# ================ E22 续采关系 ================
def link(folder, parent):
    cfg = json.loads((folder / 'run.json').read_text(encoding='utf-8'))['config']
    edit_json(folder, 'run.json', config={**cfg, 'resumed_from': parent})
    edit_json(folder, 'collect.json', resumed_from=parent)


def test_collect_cycle(tmp_path, capsys):
    d, _, _ = run_collect(tmp_path)
    assert audit(tmp_path, capsys)[0] == 0
    link(d, d.name)
    code, text = audit(tmp_path, capsys)
    assert code != 0 and '续采自它自己' in text and '完整，通过' not in text


def test_two_folders_in_a_cycle(tmp_path, capsys):
    a, b = (run_collect(tmp_path, name=n)[0] for n in ('a', 'b'))
    link(a, b.name)
    link(b, a.name)
    code, text = audit(tmp_path, capsys)
    assert code != 0 and '不属于任何完整的批次' in text


def test_orphan_beside_a_good_batch(tmp_path, capsys):
    """好的一批旁边有一个找不到起始段的目录：不能被忽略。"""
    run_collect(tmp_path, name='good')
    d, _, _ = run_collect(tmp_path, name='lost')
    link(d, 'nowhere')
    code, text = audit(tmp_path, capsys)
    assert code != 0 and 'lost' in text.split('不属于任何完整的批次')[0].splitlines()[-1]


def test_the_same_folder_twice(tmp_path, capsys):
    d, _, _ = run_collect(tmp_path)
    assert check_collect.main([str(tmp_path), str(d)]) != 0
    assert '出现了 2 次' in capsys.readouterr().out


def test_no_batches_is_never_a_pass(tmp_path, capsys):
    (tmp_path / 'empty').mkdir()
    assert audit(tmp_path, capsys)[0] != 0
