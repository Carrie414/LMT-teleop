"""标定页面、板档案，以及正式画面与日志的逐项核对。数据是合成的。"""
import json
import sys

import pytest
import yaml
from helpers import UNSURE_K, FakePress, levels_for, true_k
from test_explorer_node import Msg, make_node, node_module  # noqa: F401

from tactile_explorer import board_record, experiment
from tactile_explorer.calib_session import CalibrationSession
from tactile_explorer.check_run import Run
from tactile_explorer.maps import load_board
from tactile_explorer.press import PressParams, Stop, judge_levels
from tactile_explorer.recorder import Recorder
from tactile_explorer.view import RAMP, STATE_COLOR, heat_color

CELLS = [(0, 0), (0, 1), (0, 2), (0, 3), (1, 1), (2, 3), (0, 4), (2, 2), (3, 1)]     # 硬、中、软各三格


def calibrate(root, purpose='fit', params=PressParams(), backend='panda', cells=CELLS, scale=1.0, steel=3):
    """backend 只是测试里填的来源，用来检查放行规则。"""
    board = load_board(2)
    s = CalibrationSession(board, params, Recorder(root, f'B01_{purpose}'), 40.0, 'B01', purpose, backend)
    fake, said = FakePress(t=10.0), []

    def press(cell, k=None, **kw):
        for frame in fake.press((cell[1] - 2) * 40.0, (2 - cell[0]) * 40.0, k, **kw):
            said.extend(s.update(*frame))
    s.steel = True
    for _ in range(steel):
        press((2, 2), 1e6, c0=0.05)
    s.steel = False
    for i, cell in enumerate(cells):
        press(cell, true_k(board, cell) * scale * (1 + 0.01 * i), c0=0.05)
    return s, press, said


def test_samples_are_labelled_by_the_actual_cell(tmp_path):
    s, press, said = calibrate(tmp_path)
    press((0, 5), 8.0)                                  # 板外：留在记录里，不用于标定
    press((0, 1), stop=Stop.OPERATOR_LIFT)              # 无效：计入尝试，不计入有效
    s.recorder.close()
    v = s.view()
    assert s.count == 14 and '不用于标定' in said[-3] + said[-2] + said[-1]
    assert v['c0'] == pytest.approx(0.05, abs=1e-4) and v['steel'] == {'tries': 3, 'valid': 3}
    assert {m['label']: (m['valid'], m['tries']) for m in v['materials']} == {'hard': (3, 4), 'medium': (3, 3), 'soft': (3, 3)}
    cells = {tuple(c['cell']): c for c in v['cells']}
    assert set(cells) == set(CELLS)                     # 没有采集的格子不出现，不用同类平均值补
    assert cells[1, 1]['median'] == pytest.approx(1.8 * 1.04, rel=1e-2) and cells[0, 1]['tries'] == 2
    assert v['bounds']['k_soft_max'] < v['bounds']['k_medium_min'] and v['unit'] == 'N/mm'


def test_page_draws_while_collecting_and_when_inseparable(tmp_path):
    figure = pytest.importorskip('matplotlib.figure')
    from tactile_explorer.calib_page import CalibrationPage
    fig = figure.Figure(figsize=(14.5, 8.2))
    page = CalibrationPage(fig)

    def text():
        fig.canvas.draw()
        return ' '.join(t.get_text() for a in (page.board, page.curve, page.table) for t in a.texts)
    s, press, _ = calibrate(tmp_path, cells=[], steel=0)
    page.render(json.loads(json.dumps(s.view())))       # 还没有任何数据
    assert '还没有数据' in text() and '板档案只存' not in text()
    assert 'C0 未得到' in text() and '类别边界未给出' in text()
    s, press, _ = calibrate(tmp_path)
    page.render(s.view())
    assert '软 Soft ≤' in text() and '厚钢块有效 3/3' in text()
    press((1, 1), 7.9, c0=0.05)                         # 中等格读得和木块一样硬
    page.render(s.view())
    assert '类别边界未给出' in text() and '重叠' in text()
    assert 'Medium and Hard overlap' in text()
    s.recorder.close()


def test_window_process_keeps_the_last_calibration_view():
    import queue

    from tactile_explorer.dashboard import WindowProcess
    w, got = WindowProcess.__new__(WindowProcess), []

    class Full:
        def put_nowait(self, view):
            raise queue.Full

        def put(self, view, timeout):
            got.append(view)
    w._queue, w._process = Full(), Msg(is_alive=lambda: True)
    w.send({'n': 5})                                    # 标定页面的快照没有 final
    w.send({'n': 5}, last=True)
    w.send({'final': {'score': 1}})
    assert got == [{'n': 5}, {'final': {'score': 1}}]


def test_every_hint_on_the_page_has_english():
    import re

    from tactile_explorer import calib_session, calibration
    from tactile_explorer.english import calib_en

    def message(make):
        with pytest.raises(ValueError) as e:
            make()
        return str(e.value)
    good = {'hard': 8.0, 'medium': 1.8, 'soft': 0.4}

    def rows(**change):
        return [(k, v) for k, v in {**good, **change}.items() for _ in range(3)]
    texts = [*calib_session.PURPOSES.values(), '已冻结的板档案', '采集中，尚未冻结', '来源不明', 'B01_fit_1 第 3 次，钢块', 'B01_fit_1 第 3 次，中',
             message(lambda: calibration.fit_c0([])), message(lambda: calibration.compute_thresholds([('hard', 8.0)])),
             message(lambda: calibration.compute_thresholds(rows(soft=-1.0))),
             message(lambda: calibration.compute_thresholds(rows(medium=7.9))),
             message(lambda: calibration.compute_thresholds(rows(soft=1.7))),
             '厚钢块的柔度为 -0.200 mm/N，明显为负：请检查位移测量和坐标方向',
             '第 3 行：扣除 c0 后柔度为 -0.200 mm/N，明显为负：请检查 c0 和坐标方向',
             '标定时没有钢块数据，c0 按 0 处理', '用 --simulation 生成',
             *calibration.source_problems({'a': None, 'b': {'backend': 'mock_follower'}})]
    for text in texts:
        assert calib_en(text) and not re.search('[\u3000-\u9fff\uff00-\uffef]', calib_en(text)), (text, calib_en(text))


@pytest.fixture
def archive(tmp_path):
    fit, *_ = calibrate(tmp_path)
    fit.recorder.close()
    table, out = fit.recorder.dir / 'presses.csv', tmp_path / 'press.yaml'
    assert experiment.main(['calibrate', str(table), '--out', str(out)]) == 0
    assert board_record.main(['build', str(table), '--id', 'B01', '--params', str(out), '--out', str(tmp_path / 'boards')]) == 0
    return tmp_path / 'boards' / 'B01.json', out, table


def test_calibrate_then_check_then_archive(archive, tmp_path, capsys):
    path, out, _ = archive
    params = PressParams.from_dict(yaml.safe_load(out.read_text(encoding='utf-8')))
    check, *_ = calibrate(tmp_path, 'check', params, cells=[c for c in CELLS if c not in ((0, 0), (0, 3), (0, 4))], scale=1.02)
    check.recorder.close()
    assert experiment.main(['blind', str(check.recorder.dir / 'presses.csv'), '--params', str(out)]) == 0
    assert '三类等权平均 100%' in capsys.readouterr().out
    data = board_record.load(path)
    from tactile_explorer.calib_page import CalibrationPage
    page = CalibrationPage(pytest.importorskip('matplotlib.figure').Figure())
    page.render(board_record.to_view(data))
    assert any('板档案只存统计值' in t.get_text() for t in page.curve.texts)
    assert board_record.press_params(data) == params and data['releasable'] and len(data['cells']) == 9
    board_record.main(['list', str(path.parent)])
    assert 'B01' in capsys.readouterr().out


def test_archive_refuses_edits_overwrites_and_mismatches(archive, tmp_path, capsys):
    path, out, table = archive
    args = ['build', str(table), '--id', 'B01', '--params', str(out), '--out', str(path.parent)]
    assert board_record.main(args) == 1 and '不覆盖旧档案' in capsys.readouterr().err
    data = json.loads(path.read_text(encoding='utf-8'))
    with pytest.raises(ValueError, match='max_slip'):
        board_record.press_params(data, PressParams(max_slip=3.0))
    data['params']['k_hard_min'] = 3.1
    path.write_text(json.dumps(data), encoding='utf-8')
    with pytest.raises(ValueError, match='指纹'):
        board_record.load(path)
    out.write_text(out.read_text(encoding='utf-8') + 'max_slip: 20.0\n', encoding='utf-8')
    args[3] = 'B02'
    assert board_record.main(args) == 1
    assert '请先运行 experiment calibrate' in capsys.readouterr().err


def test_game_uses_the_archive_without_showing_it(archive, node_module, tmp_path, monkeypatch):  # noqa: F811
    path, out, _ = archive
    node, *_ = make_node(node_module, tmp_path / 'logs', monkeypatch, board_record=str(path))
    want = PressParams.from_dict(yaml.safe_load(out.read_text(encoding='utf-8')))
    assert node.session.detector.params == want
    run = json.loads((node.recorder.dir / 'run.json').read_text(encoding='utf-8'))
    assert run['press'] == want.to_dict() and run['config']['press.c0'] == want.c0
    node.draw()
    state = json.loads(node.published['/explore/state'][-1].data)
    assert all(c['text'] == '--' for c in state['cells'])          # 正式局不显示档案里的逐格参考值
    assert node.meta['board_id'] == 'B01'
    node.recorder.close()


# ---------------- 标定节点 ----------------
def test_calibration_node(node_module, tmp_path, monkeypatch):  # noqa: F811
    monkeypatch.setattr(sys.modules['rclpy.node'].Node, 'overrides', {'log_dir': str(tmp_path), 'board_id': 'B01', 'backend': 'panda'})
    sys.modules['std_srvs.srv'].SetBool = Msg
    monkeypatch.delitem(sys.modules, 'tactile_explorer.calibration_node', raising=False)
    from tactile_explorer import calibration_node as m
    node, fake, clock = m.CalibrationNode(), FakePress(), [50.0]
    monkeypatch.setattr(m.time, 'monotonic', lambda: clock[0])

    def press(k, x=0.0, y=0.0):
        for t, px, py, h, f, p in fake.press(x, y, k):
            clock[0] = 50.0 + t
            n = list(p.levels) + [(0.0, 0.0)] * (5 - len(p.levels))
            node.on_press(Msg(data=[p.press_id, p.done_id, p.state, p.stop, len(p.levels), p.bounces, p.target, p.force,
                                    p.depth, p.peak, p.end_force, p.end_depth, *(a for a, _ in n), *(b for _, b in n)]))
            bx, by, bz = node.frame.to_base((px / 1e3, py / 1e3, h / 1e3))
            node.on_pose(Msg(pose=Msg(position=Msg(x=bx, y=by, z=bz), orientation=Msg(x=0., y=0., z=0., w=1.))))
    press(1.8, -40.0, 40.0)
    assert node.on_steel(Msg(data=True), Msg()).success
    press(1e5)
    state = json.loads(node.published['/calibration/state'][-1].data)
    assert state['steel']['valid'] == 1 and state['cells'][0]['name'] == 'B2' and state['cells'][0]['label'] == 'medium'
    node.session.recorder.close()
    sys.modules.pop('tactile_explorer.calibration_node', None)


# ---------------- 正式画面 ----------------
def test_screen_matches_the_log(node_module, tmp_path, monkeypatch):  # noqa: F811
    """一局里每次按压之后的画面，与日志独立复算的格子、数值、次数、颜色和时间一致。"""
    node, fake, clock, feed = make_node(node_module, tmp_path, monkeypatch, truth_map='2', backend='mock_follower')
    s, screens = node.session, []
    ks = iter([8.0, 1.8, 0.4, UNSURE_K, 1.9, 60.0])
    for cell in ((0, 1), (1, 1), (2, 2), (1, 2), (1, 1), (0, 2)):
        feed(fake.press(*s.cell_center(cell), next(ks)))
        node.draw()
        screens.append((clock[0], json.loads(node.published['/explore/state'][-1].data)))
    zero = s.t_start
    node.finish()
    run = Run(node.recorder.dir)
    assert run.errors == []
    for n, (t, screen) in enumerate(screens, start=1):
        cells = {c['name']: c for c in screen['cells']}
        assert screen['info']['elapsed'] == pytest.approx(t - zero, abs=0.06) and screen['info']['press_count'] == n
        for (r, c), name in (((r, c), f'{"ABCDE"[c]}{r + 1}') for r in range(5) for c in range(5)):
            mine = [p for p in run.presses[:n] if p['cell'] == (r, c)]
            shown = cells[name]
            assert shown['count'] == len(mine)
            if not mine:
                assert shown['text'] == '--' and (name == 'A1' or shown['color'] == [0.93, 0.93, 0.94])      # 未测：灰白
                continue
            levels = [(v['force'], v['depth']) for v in run.levels if v['press'] == mine[-1]['index']]
            k = min(15.0, (levels[-1][0] - levels[-2][0]) / max(levels[-1][1] - levels[-2][1], 1e-9))
            assert shown['text'] == ('>=15' if mine[-1]['capped'] == '1' else f'{k:.2f}')
            assert shown['color'] == pytest.approx(heat_color(k, PressParams()), abs=0.02)
            assert shown['state'] == mine[-1]['decision']
    last = {c['name']: c for c in screens[-1][1]['cells']}
    assert last['B2']['history'] == dict(valid=2, capped=0, median=pytest.approx(1.85), low=pytest.approx(1.8), high=pytest.approx(1.9))
    assert last['C1']['history'] == dict(valid=1, capped=1, median=None, low=None, high=None)
    assert '模拟板' in screens[0][1]['source']


def test_invalid_reading_does_not_replace_the_last_good_one(node_module, tmp_path, monkeypatch):  # noqa: F811
    node, fake, _, feed = make_node(node_module, tmp_path, monkeypatch, truth_map='2')
    x, y = node.session.cell_center((1, 1))
    feed(fake.press(x, y, 1.8))
    feed(fake.press(x, y, 8.0, slip=12.0))                  # 滑动：有刚度数值，但无效
    feed(fake.press(x, y, stop=Stop.BAD_DATA))
    cell = next(c for c in json.loads(node.published['/explore/state'][-1].data)['cells'] if c['name'] == 'B2')
    assert cell['text'] == '1.80' and cell['count'] == 3 and cell['history']['valid'] == 1 and cell['state'] == 'MEDIUM'
    node.recorder.close()


def test_pending_cells_do_not_look_passable(node_module, tmp_path, monkeypatch):  # noqa: F811
    node, fake, _, feed = make_node(node_module, tmp_path, monkeypatch, truth_map='2')
    for _ in range(2):
        feed(fake.press(*node.session.cell_center((1, 1)), UNSURE_K))
    cell = next(c for c in json.loads(node.published['/explore/state'][-1].data)['cells'] if c['name'] == 'B2')
    assert cell['pending'] and cell['color'] == list(STATE_COLOR[node.session.planner.cells[(1, 1)]])
    assert heat_color(1.75, PressParams()) == pytest.approx(RAMP[2], abs=0.05)           # 中等是橙色
    node.recorder.close()


def test_clicking_a_cell_shows_its_history(tmp_path):
    figure = pytest.importorskip('matplotlib.figure')
    from test_view import new_game, play

    from tactile_explorer.dashboard import Dashboard
    from tactile_explorer.view import snapshot
    _, s, fake = new_game()
    board = Dashboard(figure.Figure(figsize=(14.5, 8.2)))
    board.render(snapshot(s, fake.t))
    for cell, k in (((0, 1), 8.0), ((1, 1), 1.8), ((1, 1), 1.9)):
        play(s, fake, cell, k)
    board.render(snapshot(s, fake.t))

    def text():
        return ' '.join(t.get_text() for t in board.lower.texts)
    assert 'B2 中：本次 1.90 N/mm，有效 2 次 / 按过 2 次，中位 1.85' in text()
    board._click(Msg(inaxes=board.board, xdata=1.1, ydata=-0.1))
    assert 'B1 硬：本次 8.00 N/mm' in text()


def test_levels_helper_matches_the_rules():
    for k in (0.4, 1.8, 8.0):
        levels, stop, end = levels_for(k)
        assert judge_levels(levels, stop, PressParams(), end).stiffness == pytest.approx(k)
