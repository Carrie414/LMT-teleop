"""端到端：真实的 mock_follower 进程 + UDP + 自动操作者玩一局（约 1 分钟）。没有编译 mock_follower 时跳过。

  MOCK_FOLLOWER=<路径> python3 -m pytest test/test_mock_game.py
"""
import os

import pytest

from tactile_explorer.maps import MATERIAL_CELL, load_board
from tactile_explorer.mock_game import Link, REALISTIC, SIM_C0, find_follower, play
from tactile_explorer.press import PressParams
from tactile_explorer.recorder import Recorder
from tactile_explorer.scene import make_scene
from tactile_explorer.scoring import time_score

try:
    FOLLOWER = find_follower(os.environ.get('MOCK_FOLLOWER'))
except SystemExit:
    pytest.skip('没有编译 mock_follower', allow_module_level=True)


def test_auto_game_with_real_robot_gains(tmp_path):
    """真机增益 + 读数噪声 + 海绵盖硬块：旧方法在这组增益下按 4 次全部无效。"""
    board = load_board(2)
    scene = make_scene(board, property_seed=5)
    with Link(scene, FOLLOWER, True, 54001, REALISTIC + ['--board_cover_mm=3']) as link:
        session, result = play(board, PressParams(c0=SIM_C0), link, Recorder(tmp_path), say=lambda *_: None)
    assert result['outcome'] == 'done' and result['correct'] and result['actual_presses'] == 10
    assert result['false_block'] == [] and session.invalid == 0
    for p in session.presses:
        assert p.decision is MATERIAL_CELL[board.material(p.cell)]
        assert p.result.stiffness == pytest.approx(scene.true_stiffness(p.cell), rel=0.15) and p.result.peak_force < 6.5


@pytest.mark.parametrize('extra,word', [(['--sim_c0=-1'], '反向移动'), (['--assist_c0=0.6'], 'c0 标定')])
def test_bad_depth_never_becomes_passable(tmp_path, extra, word):
    """位移方向相反或 c0 标定过大：一直提示重按，小车不动。"""
    board, said = load_board(2), []

    class Enough(Exception):
        pass

    def say(m):
        said.append(m)
        if sum('测量无效' in v for v in said) >= 3:
            raise Enough
    recorder = Recorder(tmp_path)
    seen = []
    with Link(make_scene(board), FOLLOWER, True, 54011, REALISTIC + extra) as link, pytest.raises(Enough):
        play(board, PressParams(c0=SIM_C0), link, recorder, say=say, choose=lambda s: (seen.append(s), (0, 1))[1])
    s = seen[-1]
    assert any(word in m for m in said) and '停下检查' in said[-1]
    assert s.car == (0, 0) and not any(v.name in ('HARD', 'SOFT') for c, v in s.planner.cells.items() if c != (0, 0))


@pytest.mark.parametrize('fault,word', [('force_spike', '力超过保护值'), ('force_lost', '力信号失效'),
                                        ('force_frozen', '力信号失效'), ('pose_frozen', '数据异常'),
                                        ('pose_jump', '数据异常'), ('comm_lost', '通信中断')])
def test_game_continues_after_recovery(tmp_path, fault, word):
    """第 2 次按压时注入 2 s 故障：故障期间不能再按，恢复后接着玩完并有成绩。"""
    said = []
    with Link(make_scene(load_board(2)), FOLLOWER, True, 54021, REALISTIC + [f'--sim_fault={fault}', '--sim_fault_s=2']) as link:
        session, result = play(load_board(2), PressParams(c0=SIM_C0), link, Recorder(tmp_path), say=said.append)
    text = '\n'.join(said)
    assert word in text and '已暂停' in text and '已恢复正常' in text
    assert result['outcome'] == 'done' and result['correct'] and result['actual_presses'] == 11
    if fault != 'pose_jump':                                    # 突跳只有一瞬间
        assert session.presses[2].t - session.presses[1].t > 2.0    # 故障期间没有新的按压
    assert result['legacy_time_score'] == time_score(session.seconds, 38.9) < 85 and session.paused is None
    assert result['score'] == 80.0


@pytest.mark.parametrize('fault,word', [('comm_lost', '通信中断'), ('force_frozen', '数据失效'), ('pose_frozen', '数据失效')])
def test_fault_while_moving_pauses_and_resumes(tmp_path, fault, word):
    said, extra = [], [f'--sim_fault={fault}', '--sim_fault_air=true', '--sim_fault_s=2']
    with Link(make_scene(load_board(2)), FOLLOWER, True, 54041, REALISTIC + extra) as link:
        session, result = play(load_board(2), PressParams(c0=SIM_C0), link, Recorder(tmp_path), say=said.append)
    assert any(word in m and '已暂停' in m for m in said) and '已恢复正常，可以重新按压' in said
    assert result['outcome'] == 'done' and result['correct'] and result['actual_presses'] == 10 and session.faults == 1


def test_display_link_lost_during_a_press(tmp_path):
    """显示端 3 s 收不到数据，期间按压还在继续：不崩溃，也不会记错格子。"""
    with Link(make_scene(load_board(2)), FOLLOWER, True, 54051, REALISTIC + ['--sim_fault=monitor_lost', '--sim_fault_s=3']) as link:
        session, result = play(load_board(2), PressParams(c0=SIM_C0), link, Recorder(tmp_path), say=lambda *_: None)
    assert result['outcome'] == 'done' and result['correct'] and result['false_block'] == []
    assert result['actual_presses'] + result['lost_presses'] == len(session.presses) and result['actual_presses'] <= 10


def test_robot_stop_ends_the_game(tmp_path):
    with Link(make_scene(load_board(2)), FOLLOWER, True, 54031, REALISTIC + ['--sim_fault=robot_stop']) as link:
        session, result = play(load_board(2), PressParams(c0=SIM_C0), link, Recorder(tmp_path), say=lambda *_: None)
    assert result['outcome'] == 'fault' and result['score'] is None and result['actual_presses'] == 1
