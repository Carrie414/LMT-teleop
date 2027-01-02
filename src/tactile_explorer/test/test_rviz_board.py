"""RViz 棋盘和信息栏：内容正确、结束之前不含真值、各种状态都能画。"""
import json

import pytest

from tactile_explorer import rviz_board as rb
from tactile_explorer.planner import Cell


def view(**change):
    names = [(r, c) for r in range(5) for c in range(5)]
    cells = [dict(cell=x, name='ABCDE'[x[1]] + str(x[0] + 1), state='UNKNOWN', word='', color=(.93, .93, .94), text='--',
                  count=0, pending=False, recommended=x == (0, 1)) for x in names]
    route = [(0, 0), (0, 1), (1, 1), (1, 2), (2, 2), (2, 3), (3, 3), (3, 4), (4, 4)]
    v = dict(cells=cells, n=5, start=(0, 0), goal=(4, 4), car=(0, 0), car_trail=[(0, 0)], confirmed_route=[], final=None,
             options=[dict(rank=i + 1, name=n, cell=(0, 1), route=route, unknown=8 - i, steps=8, seconds=38.9)
                      for i, n in enumerate(('B1', 'A2', 'B3'))],
             info=dict(press_count=3, invalid_presses=0, remaining_routes=326, total_routes=8512, contact_force=-0.01,
                       indentation=None, elapsed=56.4, time_limit=143.0, loading_level='--'),
             text='', paused=False, finished=False, outcome='running')
    v.update(change)
    return json.loads(json.dumps(v))         # 节点收到的是 JSON：元组变成列表


def final(score=62.4, **kw):
    return dict(score=score, reason='', truth=['HHHMS', 'HMHHH', 'HHSMH', 'HSHHH', 'HHHSH'], **kw)


def test_panel_text():
    p = rb.panel_view(view(), '请按压 B1')
    assert p['head'][0] == 'PRESS B1' and p['head'][2] == 'Alternatives: A2 or B3' and p['time'] == (56, 143)
    rows = dict(p['rows'])
    assert rows['Car position'] == 'A1' and rows['Contact force'] == '0.0 N' and rows['Indentation'] == '--'
    assert p['options'][0] == (1, 'B1', '8', '8', '39 s') and p['note'] == ''


@pytest.mark.parametrize('change,hint,title', [
    (dict(paused=True), '', 'PAUSED'), ({}, '测量完成，请抬起', 'LIFT'),
    (dict(info={**view()['info'], 'loading_level': '3/5 -> 3 N'}), '请按压 B1', 'MEASURING'),
    (dict(finished=True, outcome='done', final=final()), '', 'GOAL REACHED'),
    (dict(finished=True, outcome='done', final=final(None)), '', 'GOAL REACHED'),
    (dict(finished=True, outcome='timeout', final=None, text='结束：超过时间限制'), '', 'GAME OVER'),
    (dict(confirmed_route=[(0, 0), (0, 1)], options=[]), '', 'ROUTE OPEN')])
def test_every_state_can_be_drawn(change, hint, title):
    v = view(**change)
    p = rb.panel_view(v, hint)
    assert p['head'][0] == title
    assert json.dumps(p, ensure_ascii=False).isascii()          # 画面上不出现中文
    assert rb.draw_panel(p).size == rb.PANEL and rb.draw_board(v).width == rb.draw_board(v).height


def test_truth_is_not_drawn_before_the_end():
    plain = rb.draw_board(view()).tobytes()
    assert rb.draw_board(view(final=final())).tobytes() == plain          # 还没结束：即使混进来也不画
    assert rb.draw_board(view(finished=True, options=[], final=final())).tobytes() != \
        rb.draw_board(view(finished=True, options=[])).tobytes()


def test_redraw_only_when_something_changed():
    a, b = view(), view(info={**view()['info'], 'contact_force': 2.0})
    assert rb.board_key(a) == rb.board_key(b) and rb.panel_view(a, '') != rb.panel_view(b, '')
    b['cells'][7].update(state=Cell.PENDING.name, pending=True)
    assert rb.board_key(a) != rb.board_key(b) and rb.draw_board(a).tobytes() != rb.draw_board(b).tobytes()


@pytest.mark.parametrize('trail,degrees', [([(0, 0)], 0), ([(0, 0), (1, 0)], -90), ([(1, 0), (0, 0)], 90), ([(0, 1), (0, 0)], 180)])
def test_car_points_where_it_goes(trail, degrees):
    assert rb.heading(view(car_trail=trail)) * 57.29578 == pytest.approx(degrees, abs=0.01)


def test_time_bar_at_every_second():
    for t in range(0, 160):
        rb.draw_panel(rb.panel_view(view(info={**view()['info'], 'elapsed': float(t)}), ''))
