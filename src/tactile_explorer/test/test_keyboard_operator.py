"""键盘手动控制在无设备环境下的回归。"""
import struct
from unittest.mock import Mock

import pytest

from tactile_explorer.keyboard_operator import KeyboardProbe, LocalLink
from tactile_explorer.press import AssistState
from tactile_explorer import protocol as wire


def probe():
    panel = KeyboardProbe([0.5, 0.0, 0.30], -90, 0.08, 0.04)
    panel.keys.add('return')
    return panel


def test_board_motion_and_offset():
    panel = probe()
    start = (0.50, 0.0, 0.4)
    assert panel.step(0, start, AssistState.FREE, True) == pytest.approx(start)
    assert panel.actual == pytest.approx((0, 0, 0.02))
    panel.keys.add('d')
    for i in range(1, 150):
        panel.step(i * 0.01, start, AssistState.FREE, True)
    assert panel.goal == pytest.approx((0.08, 0, 0.02))
    panel.keys = {'w', 'shift'}
    target = panel.step(1.50, start, AssistState.FREE, True)
    assert target == pytest.approx((0.50012, -0.08, 0.4))
    panel.keys.clear()
    assert panel.step(1.51, start, AssistState.FREE, True) == target


def test_press_and_release():
    panel = probe()
    start = (0.50, 0.0, 0.381)
    panel.step(0, start, AssistState.FREE, True)
    panel.keys = {'w'}
    panel.step(0.01, start, AssistState.FREE, True)
    assert panel.goal[1] == pytest.approx(0)
    panel.keys = {'e'}
    contact = panel.step(0.02, start, AssistState.APPROACH, True)
    assert contact[2] < start[2]
    panel.keys.add('d')
    for i, stage in enumerate((AssistState.SETTLE, AssistState.LOAD, AssistState.UNLOAD, AssistState.WAIT_HAND)):
        assert panel.step(0.03 + i*0.01, start, stage, True) == contact
    panel.keys.add('q')
    assert panel.step(0.07, start, AssistState.LOAD, True)[2] > contact[2]


def test_enter_from_outside_and_no_press():
    panel = probe()
    start = (0.31, 0.0, 0.5)
    assert panel.step(0, start, AssistState.FREE, True) == pytest.approx(start)
    panel.keys = {'e'}
    assert panel.step(0.01, start, AssistState.FREE, True) == pytest.approx(start)
    panel.keys = {'w'}
    assert 0.31 < panel.step(0.02, start, AssistState.FREE, True)[0] < 0.311


@pytest.mark.parametrize('time,position,state,focus', [
    (0.31, (0.5, 0, 0.4), AssistState.FREE, True),
    (0.02, (0.5, 0, 0.4), AssistState.FREE, False),
    (0.02, (0.5, 0, 0.4), None, True),
    (0.02, (0.5, 0, float('nan')), AssistState.FREE, True),
    (0.02, None, AssistState.FREE, True),
])
def test_interrupt_requires_new_enter(time, position, state, focus):
    panel = probe()
    start = (0.50, 0, 0.4)
    panel.step(0, start, AssistState.FREE, True)
    panel.keys.add('e')
    assert panel.step(time, position, state, focus) is None
    assert not panel.keys
    assert panel.step(time+0.01, start, AssistState.FREE, True) is None


def view(elapsed, paused=False, finished=False):
    return {'info': {'elapsed': elapsed}, 'paused': paused, 'finished': finished}


def test_restart_and_finish_release_the_clutch():
    panel, start = probe(), (0.50, 0, 0.4)
    assert panel.follow({}) and panel.follow(view(12.4))
    panel.step(0, start, AssistState.FREE, True)
    assert panel.follow(view(12.5)) and panel.goal is not None
    assert panel.follow(view(0.0)) and panel.goal is None                # /explore/reset
    assert panel.step(0.01, start, AssistState.FREE, True) is None
    assert not panel.follow(view(1.0, finished=True))


def test_paused_game_can_be_recovered_by_lifting():
    """设备故障后从端停在“请抬起”，游戏要等抬起才解除暂停：暂停期间必须能重新接合并抬起。"""
    panel, start = probe(), (0.50, 0, 0.385)
    panel.step(0, start, AssistState.LOAD, True)
    assert panel.follow(view(3.0, paused=True)) and panel.goal is None    # 暂停时先松开一次
    assert panel.step(0.01, start, AssistState.WAIT_HAND, True) is None
    panel.keys.add('return')
    assert panel.follow(view(3.1, paused=True))
    low = panel.step(0.02, start, AssistState.WAIT_HAND, True)
    panel.keys = {'q'}
    assert panel.follow(view(3.2, paused=True)) and panel.step(0.03, start, AssistState.WAIT_HAND, True)[2] > low[2]


def test_local_simulation_only():
    sock = Mock()
    link = LocalLink(sock)
    sock.bind.assert_called_once_with(('127.0.0.1', 50002))
    sock.connect.assert_called_once_with(('127.0.0.1', 50001))
    link.send(None)
    sock.send.assert_not_called()

    def frame(flags):
        return struct.pack(wire.STATE, wire.MAGIC, wire.VERSION, wire.TYPE_STATE, 0, 1, 0, 0, 0, 0,
                           0.5, 0.0, 0.4, *([0.0]*10), flags)
    ok = wire.STATUS_FORCE_VALID | wire.STATUS_SIMULATED
    sock.recv.side_effect = [frame(ok), BlockingIOError(), BlockingIOError(),
                             frame(ok | wire.STATUS_WATCHDOG), BlockingIOError(),
                             frame(wire.STATUS_SIMULATED), BlockingIOError(), frame(wire.STATUS_FORCE_VALID)]
    point = link.read(0)
    assert point == (0.5, 0.0, 0.4)
    assert link.read(0.3) is None
    assert link.read(0.31) is None
    assert link.read(0.32) is None
    with pytest.raises(RuntimeError):
        link.read(0.33)
    link.send(None)
    assert struct.unpack(wire.COMMAND, sock.send.call_args.args[0])[10:12] == (0, 1)
    link.send(point)
    assert struct.unpack(wire.COMMAND, sock.send.call_args.args[0])[10:12] == (1, 0)
