"""显示数据和游戏窗口（用无界面的后端画图）。"""
import json
import math

import pytest
from helpers import FakePress, true_k

from tactile_explorer.maps import load_board
from tactile_explorer.planner import Cell
from tactile_explorer.press import AssistState, PressDetector, PressParams, Stop
from tactile_explorer.recorder import Recorder
from tactile_explorer.route_planner import RoutePlanner
from tactile_explorer.session import Outcome, Session
from tactile_explorer.view import RAMP, CurveBuffer, heat_color, snapshot


def new_game():
    b = load_board(2)
    return b, Session(RoutePlanner(b.start, b.goal), PressDetector(PressParams()), 40.0, hazard=b.is_blocked), FakePress()


def play(s, fake, cell, k):
    for frame in fake.press(*s.cell_center(cell), k):
        s.update(*frame)


def test_heat_color_is_continuous_and_follows_thresholds():
    p = PressParams()
    assert heat_color(0.01, p) == RAMP[0] and heat_color(100, p) == RAMP[-1]
    for k, want in ((1.0, RAMP[1]), (math.sqrt(3), RAMP[2]), (3.0, RAMP[3]), (15.0, RAMP[4])):
        assert heat_color(k, p) == pytest.approx(want)
    ks = [0.05 * 1.02 ** i for i in range(320)]
    colors = [heat_color(k, p) for k in ks]
    assert max(abs(a - b) for u, v in zip(colors, colors[1:]) for a, b in zip(u, v)) < 0.03
    assert heat_color(1.1, PressParams(k_soft_max=1.1)) == pytest.approx(RAMP[1])       # 跟着标定阈值变


def test_snapshot_never_leaks_the_truth(tmp_path):
    b, s, fake = new_game()
    while s.target:
        v = json.loads(json.dumps(snapshot(s, fake.t)))
        assert v['final'] is None and 'truth' not in json.dumps(v)
        assert len(v['options']) <= 3 and v['info']['remaining_routes'] >= 326
        play(s, fake, s.target, true_k(b, s.target))
    for frame in fake.idle(5):
        s.update(*frame)
    result = Recorder(tmp_path).finish(s, truth=b)
    v = snapshot(s, fake.t, result=result)
    assert v['final']['truth'] == b.materials and v['final']['score'] == result['score'] and v['final']['reason'] == ''
    assert v['info']['elapsed'] == pytest.approx(s.seconds, abs=0.1)
    cells = {c['name']: c for c in v['cells']}
    assert cells['B1']['text'] == '8.00' and cells['B2']['text'] == '1.80' and cells['C3']['text'] == '--' and cells['A5']['text'] == '--'
    assert cells['B1']['count'] == 1 and cells['A5']['count'] == 0


@pytest.mark.parametrize('outcome', [o for o in Outcome if o not in (Outcome.DONE, Outcome.RUNNING)])
def test_failure_screen_gives_reason_and_no_score(tmp_path, outcome):
    b, s, fake = new_game()
    s.update(*next(iter(fake.idle(0.01))))
    s._finish(fake.t, outcome)
    f = snapshot(s, fake.t, result=Recorder(tmp_path).finish(s, truth=b))['final']
    assert f['score'] is None and f['reason'] and not f['reached']


def curve_press(buffer, fake, pid, k):
    """一次按压的状态帧：每级 1 N 加载，然后卸载。"""
    fake.id = pid
    levels = []
    for i in range(41):
        f = 1 + i * 0.1
        d = (f - 1) / k
        if i % 10 == 0:
            levels.append((f, d))
        frame = fake.frame(0, 0, -d, f, AssistState.LOAD, pid - 1, levels=levels)
        press = frame[-1].__class__(**{**frame[-1].__dict__, 'force': f, 'depth': d})
        buffer.feed_assist(press, -d, 'B1')
    for i in range(20):
        f = 5 - i * 0.25
        frame = fake.frame(0, 0, -(f - 1) / k, f, AssistState.UNLOAD, pid - 1, Stop.MAX_FORCE, levels=levels)
        buffer.feed_assist(frame[-1], -(f - 1) / k, 'B1')


def test_curve_loading_unloading_and_reset():
    c, fake = CurveBuffer(), FakePress()
    curve_press(c, fake, 1, 2.0)
    first = c.to_dict()
    assert len(first['levels']) == 5 and first['loading'][-1] == pytest.approx((2.0, 5.0)) and first['unloading']
    assert max(p[0] for p in first['unloading']) == pytest.approx(2.0, abs=0.02)        # 卸载段用同一个零点
    for frame in fake.idle(1):
        c.feed_assist(frame[-1], 20.0)
    assert c.to_dict() == first                                                        # 保留到下一次按压
    curve_press(c, fake, 2, 4.0)
    assert c.to_dict()['loading'][-1] == pytest.approx((1.0, 5.0)) and len(c.levels) == 5
    c.clear()
    assert c.to_dict() == CurveBuffer().to_dict()


def test_curve_is_bounded():
    c = CurveBuffer(limit=100)
    c.start(1, '')
    for i in range(1000):
        c._add(c.loading, i, i)
    c._add(c.loading, float('nan'), 1.0)
    assert len(c.loading) == 100


def test_window_draws_every_stage(tmp_path):
    matplotlib = pytest.importorskip('matplotlib')
    matplotlib.use('Agg')
    from matplotlib.figure import Figure
    from tactile_explorer.dashboard import Dashboard, use_chinese_font
    use_chinese_font()
    fig = Figure(figsize=(14.5, 8.2))
    window, curve = Dashboard(fig), CurveBuffer()
    b, s, fake = new_game()
    window.render(snapshot(s, 0.0))
    fig.canvas.draw()
    s.planner.cells[(3, 3)] = Cell.PENDING
    curve_press(curve, FakePress(), 1, 2.0)
    while s.target:
        play(s, fake, s.target, true_k(b, s.target))
        window.render(json.loads(json.dumps(snapshot(s, fake.t, curve=curve))))
    assert window.upper.get_xlabel().startswith('Indentation')
    drawn = list(window.board.texts)
    window.render(json.loads(json.dumps(snapshot(s, fake.t, curve=curve))))
    assert list(window.board.texts) == drawn                                           # 内容没变就不重画
    for frame in fake.idle(5):
        s.update(*frame)
    window.render(snapshot(s, fake.t, curve=curve, result=Recorder(tmp_path).finish(s, truth=b)))
    fig.canvas.draw()
    assert any('探索分' in t.get_text() for t in window.lower.texts) and any('旧版时间分' in t.get_text() for t in window.lower.texts) and '真实地图' in window.upper.get_title('left')


def test_every_hint_in_the_window_has_english(tmp_path):
    """会变的中文提示都要有英文；英文里不能混进中文。"""
    import re
    from itertools import chain
    from types import SimpleNamespace

    from tactile_explorer import press, view
    from tactile_explorer.english import WORDS as SHORT
    from tactile_explorer.english import en
    from tactile_explorer.session import WORDS, Outcome

    source = ''.join(open(m.__file__, encoding='utf-8').read() for m in (press,))
    literals = re.findall(r"PressResult\(Cell\.\w+, '([^']+)'", source)               # 直接写在代码里的原因
    assert len(literals) >= 7
    texts = [*literals, *press.REASONS.values(), *view.FAILURE.values(), *view.SOURCES.values(), view.source_text('x'),
             *(f'不确定：{w}' for w in ('接触一直不稳定', '加载超时', '没有停止原因')), '测量无效：只有 3 个采样点，请放慢再按',
             '硬（未拟合刚度，按终点力和深度分类）', *re.findall(r"reason = '([^']+)'", open(view.__file__, encoding='utf-8').read())]
    faults = [f'设备故障：{w}' for w in chain(press.FAULT_STOPS.values(), press.HOLD_REASONS.values())]
    texts += faults + [f'测量无效：{w}' for w in press.MEASURE_STOPS.values()] + [f'无效：{w}' for w in press.INVALID_STOPS.values()]
    aborts = [f'本次无效：{w}' for w in press.ABORT_STOPS.values()]
    texts += aborts
    _, s, _ = new_game()
    texts.append(s.advice_text())
    for why in faults + aborts:
        s.paused = why
        assert en(why) in en(s.advice_text())
        texts.append(s.advice_text())
    s.paused, s.passed_blocked = None, [(0, 1), (1, 1)]
    s.route = [(0, 0)]
    texts.append(s.advice_text())
    for outcome in Outcome:
        s.outcome = outcome
        if s.finished:
            texts.append(s.advice_text())
    for changes, last in (([], None), ([('unlinked', 1)], 9.0), ([('unlinked', 1)], None), ([], 2.0)):
        for first in (None, 2.0):
            times = dict(first_linked=first, final_linked=last, changes=changes)
            texts.append(view.link_text(SimpleNamespace(link_times=lambda t=times: t)))
    for text in texts:
        assert en(text) and not re.search('[\u3000-\u9fff\uff00-\uffef]', en(text)), text
    assert set(WORDS.values()) <= set(SHORT)
    assert en('没有登记的提示') == ''
