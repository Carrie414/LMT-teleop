"""端到端：真实的 mock_follower 进程 + UDP + 自动操作者玩一局（约 1 分钟）。没有编译 mock_follower 时跳过。

  MOCK_FOLLOWER=<路径> python3 -m pytest test/test_mock_game.py
"""
import os

import pytest

from tactile_explorer.maps import load_board
from tactile_explorer.mock_game import Link, REALISTIC, SIM_C0, find_follower, play
from tactile_explorer.press import PressParams
from tactile_explorer.recorder import Recorder

try:
    FOLLOWER = find_follower(os.environ.get('MOCK_FOLLOWER'))
except SystemExit:
    pytest.skip('没有编译 mock_follower', allow_module_level=True)


def test_auto_game_with_real_robot_gains(tmp_path):
    """真机增益 + 读数噪声 + 海绵盖硬块：旧方法在这组增益下按 4 次全部无效。"""
    board = load_board(2)
    with Link(board, FOLLOWER, True, 54001, REALISTIC + ['--board_cover_mm=3']) as link:
        session, result = play(board, PressParams(c0=SIM_C0), link, Recorder(tmp_path), say=lambda *_: None)
    assert result['outcome'] == 'done' and result['correct'] and result['total_presses'] == 10
    assert result['false_block'] == [] and session.invalid == 0
    for p in session.presses:
        true = 0.4 if board.is_soft(p.cell) else 8.0
        assert p.result.stiffness == pytest.approx(true, rel=0.15) and p.result.peak_force < 6.5
