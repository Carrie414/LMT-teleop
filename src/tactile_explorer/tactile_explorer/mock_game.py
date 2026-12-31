"""不需要 ROS、Gazebo 和机械臂：启动 mock_follower，在终端里玩一局或批量采集按压数据。

  python3 -m tactile_explorer.mock_game play --auto                      # 自动操作者玩地图 2
  python3 -m tactile_explorer.mock_game play --map random --seed 7 --n_soft 8   # 用 Falcon 玩，另开终端运行 leader_falcon
  python3 -m tactile_explorer.mock_game collect --reps 5                 # 每格按 5 次，共 125 次，顺序随机

  --follower 指定 mock_follower 的路径（默认依次找 build/leader/teleop_common 和 PATH）
  --realistic 使用真机的从端增益，并加入读数噪声、零偏和系统变形
  最后面可以用 -- 追加 mock_follower 的参数，例如 -- --board_cover_mm=3
"""
import argparse
import json
import random
import shutil
import socket
import statistics
import subprocess
import sys
import time
from pathlib import Path

from .autopilot import Autopilot
from .geometry import BoardFrame
from .maps import make_board
from .press import AssistState, AssistTracker, PressDetector, PressParams
from .provenance import file_sha256
from .protocol import pack_command, parse_monitor, parse_state
from .recorder import Recorder
from .route_planner import RouteStats, RoutePlanner, Times
from .session import PressRecord, Session, fmt
from .view import CurveBuffer, snapshot

ORIGIN, YAW, CELL = (0.5, 0.0, 0.40), -90.0, 0.04   # 与 mock_follower 的 board_* 默认值一致
SIM_C0 = 0.05
SILENT = 0.3   # 超过这么久没有监视包就算中断 (s)，与 explorer_node 相同
NO_ROUTES = RouteStats(0, 0, 0, 0)   # 批量采集不规划路线
REALISTIC = ['--stiffness=200', '--damping=30', '--max_target_speed=0.1', '--sim_noise_mm=0.05', '--sim_noise_n=0.1',
             '--sim_bias_n=0.3', f'--sim_c0={SIM_C0}', f'--assist_c0={SIM_C0}']


def find_follower(path):
    if path:
        return path
    for root in Path(__file__).resolve().parents:
        candidate = root / 'build/leader/teleop_common/mock_follower'
        if candidate.is_file():
            return str(candidate)
    found = shutil.which('mock_follower')
    if not found:
        raise SystemExit('找不到 mock_follower：先运行 tools/setup/build_leader.sh，或用 --follower 指定路径')
    return found


class Link:
    """mock_follower 进程 + 监视包接收 +（可选）自动操作者的命令发送。"""

    def __init__(self, board, follower, auto, port=50001, extra=()):
        self.frame = BoardFrame.from_yaw(ORIGIN, YAW)
        self.pilot = Autopilot() if auto else None
        self.monitor_sock = self._socket(port + 2)
        self.state_sock = self._socket(port + 1) if auto else None
        self.port, self.seq, self.pos, self.state = port, 0, None, AssistState.FREE
        self.process = subprocess.Popen(
            [follower, '--leader_ip=127.0.0.1', '--monitor_ip=127.0.0.1', f'--cmd_port={port}',
             f'--state_port={port + 1}', f'--monitor_port={port + 2}', f'--board_map={board.as_text()}',
             '--log=false', *extra], stdout=subprocess.DEVNULL)

    @staticmethod
    def _socket(port):
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.bind(('127.0.0.1', port))
        s.setblocking(False)
        return s

    @staticmethod
    def _drain(sock):
        while True:
            try:
                yield sock.recv(1024)
            except BlockingIOError:
                return

    def frames(self, goal_of):
        """逐帧产出 (时间, x, y, 高度 mm, 法向力, PressTelemetry)。goal_of() 返回要按的格子或 None。

        从端数据中断期间产出 None，让调用者继续计时、停住小车。
        """
        dt, tick, heard, quiet = 0.002, time.monotonic(), time.monotonic(), False
        while True:
            if self.process.poll() is not None:
                raise RuntimeError(f'mock_follower 已退出（代码 {self.process.returncode}），检查端口是否被占用')
            for data in self._drain(self.monitor_sock):
                m = parse_monitor(data)
                if m is None:
                    raise RuntimeError('监视包格式不符：mock_follower 和 Python 不是同一版代码，请重新编译')
                heard, self.state = time.monotonic(), m.press.state
                x, y, h = (float(v) * 1e3 for v in self.frame.to_board(m.position))
                yield heard, x, y, h, self.frame.normal_force(m.force), m.press
            silence = time.monotonic() - heard
            if silence > 1 and not quiet:
                quiet = True
                print('从端数据中断，已暂停：恢复后自动继续（计时不停）')
            elif silence < 1 and quiet:
                quiet = False
                print('从端数据已恢复，继续')
            if silence > 30:
                raise RuntimeError('30 秒没有收到 mock_follower 的监视包')
            if silence > SILENT:
                yield None
            if self.pilot:
                for data in self._drain(self.state_sock):
                    parsed = parse_state(data)
                    if parsed:
                        self.pos = parsed[0]
                cell, target = goal_of(), None
                if self.pos is not None:
                    goal = None if cell is None else [float(v) for v in self.frame.to_base(
                        ((cell[1] - 2) * CELL, (2 - cell[0]) * CELL, 0))]
                    target = self.pilot.step(dt, self.pos, goal, self.state)
                self.seq += 1
                self.state_sock.sendto(pack_command(self.seq, target), ('127.0.0.1', self.port))
            tick = max(tick + dt, time.monotonic() - 0.05)
            time.sleep(max(0.0, tick - time.monotonic()))

    def close(self):
        self.process.terminate()
        try:
            self.process.wait(2)
        except subprocess.TimeoutExpired:
            self.process.kill()
        for s in (self.monitor_sock, self.state_sock):
            if s:
                s.close()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()


def play(board, params, link, recorder, times=Times(), say=print, choose=None, window=None, config=None):
    """玩一局，返回 (Session, 结果字典)。choose(session) 可以代替首选格，模拟玩家自己选格。window：WindowProcess。

    config：写进 run.json 的设置。从端程序中途退出时也先保存记录（结局 aborted），再抛出异常。
    """
    session = Session(RoutePlanner(board.start, board.goal, times), PressDetector(params), CELL * 1e3,
                      hazard=board.is_soft)
    recorder.begin(config or {}, board, session=session)
    choose = choose or (lambda s: s.target)
    say(f'>>> {session.advice_text()}')
    pick, curve, shown = {'n': -1, 'cell': None}, CurveBuffer(), 0.0

    def goal():
        if pick['n'] != len(session.presses):
            pick.update(n=len(session.presses), cell=choose(session))
        return pick['cell']

    try:
        for frame in link.frames(goal):
            if frame is None:
                session.interrupt(time.monotonic())
                recorder.sync(session)
                if session.finished:
                    break
                continue
            count = len(session.presses)
            messages = session.update(*frame)
            recorder.track(*frame[:5])
            recorder.sync(session)
            t, x, y, height, _, press = frame
            curve.feed_assist(press, height, _name(session, x, y))
            if window and t - shown >= 0.1:
                shown = t
                window.send(snapshot(session, t, press, press.force, press.depth, curve))
            for m in messages:
                say(m)
            if len(session.presses) > count and not session.finished:
                say(f'>>> {session.advice_text()}')
            if session.finished:
                break
    except KeyboardInterrupt:
        say('已中断')
    except RuntimeError:
        recorder.finish(session, truth=board)
        raise
    result = recorder.finish(session, truth=board)
    if window:
        window.send(snapshot(session, time.monotonic(), curve=curve, result=result))
    if session.finished:
        say(session.advice_text())
    if result['score'] is not None:
        say(f"得分 {result['score']:.1f}：用时 {result['actual_time']:.1f} s，理想用时 {result['optimal_time']:.1f} s，"
            f"多用 {result['extra_time']:.1f} s")
    return session, result


def _name(session, x, y):
    cell = session.cell_at(x, y)
    return fmt(cell) if cell else '板外'


def collect(board, params, link, recorder, reps, seed, say=print):
    """每格按 reps 次，返回 [PressRecord]。标签来自真值板，写进 presses.csv 供标定使用。"""
    order = [(r, c) for r in range(5) for c in range(5)] * reps
    random.Random(seed).shuffle(order)
    tracker, records = AssistTracker(params), []
    for frame in link.frames(lambda: order[len(records)] if len(records) < len(order) else None):
        if frame is None:
            continue
        t, x, y, h, f, press = frame
        recorder.track(t, x, y, h, f)
        _, result = tracker.update(t, x, y, press)
        if result is None:
            continue
        cell = order[len(records)]
        attempt = 1 + sum(r.cell == cell for r in records)
        records.append(PressRecord(len(records) + 1, t, cell, cell, True, attempt, result, result.verdict,
                                   routes=NO_ROUTES, t_start=tracker.began if tracker.origin else None))
        label = 'hard' if not board.is_soft(cell) else 'soft'
        recorder.press(records[-1], label)
        if len(records) % 25 == 0:
            say(f'已采集 {len(records)}/{len(order)} 次')
        if len(records) == len(order):
            break
    recorder.close()
    return records


def report(board, records, say=print):
    say('格子  真值  次数  均值(N/mm)  标准差  判断正确')
    for r in range(5):
        for c in range(5):
            mine = [p.result for p in records if p.cell == (r, c)]
            ks = [p.stiffness for p in mine if p.stiffness is not None]
            good = sum(p.verdict.name == ('SOFT' if board.is_soft((r, c)) else 'HARD') for p in mine)
            mean = f'{statistics.mean(ks):.2f}' if ks else '—'
            sd = f'{statistics.stdev(ks):.3f}' if len(ks) > 1 else '—'
            say(f"{fmt((r, c))}    {'软' if board.is_soft((r, c)) else '硬'}   {len(mine)}    {mean:>6}    {sd:>6}   {good}/{len(mine)}")


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    extra = argv[argv.index('--') + 1:] if '--' in argv else []
    argv = argv[:argv.index('--')] if '--' in argv else argv
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('command', choices=['play', 'collect'])
    ap.add_argument('--map', default='2', help='1、2 或 random')
    ap.add_argument('--seed', type=int, default=0, help='随机地图编号；collect 时也决定按压顺序')
    ap.add_argument('--n_soft', type=int, default=8)
    ap.add_argument('--auto', action='store_true', help='自动操作者（collect 总是自动）')
    ap.add_argument('--window', action='store_true', help='打开游戏窗口（需要 python3-matplotlib 和 python3-tk）')
    ap.add_argument('--reps', type=int, default=5)
    ap.add_argument('--realistic', action='store_true')
    ap.add_argument('--follower')
    ap.add_argument('--port', type=int, default=50001, help='命令端口，状态和监视端口为 +1、+2')
    ap.add_argument('--log_dir', default='logs/explore')
    ap.add_argument('--name', help='记录目录的前缀，例如 SIM_P01_S06_R01；后面自动加时间，不会重名')
    a = ap.parse_args(argv)
    board = make_board(a.map, a.seed, a.n_soft)
    params = PressParams(c0=SIM_C0 if a.realistic else 0.0)
    options = (REALISTIC if a.realistic else []) + extra
    auto = a.auto or a.command == 'collect'
    recorder = Recorder(a.log_dir, a.name or a.command)
    follower = find_follower(a.follower)
    config = {'backend': 'mock_follower', 'command': a.command, 'operator': 'auto' if auto else 'human',
              'map': a.map, 'seed': a.seed, 'n_soft': a.n_soft if a.map == 'random' else None, 'quarter_turns': 0,
              'swap': False, 'realistic': a.realistic, 'follower_args': options, 'follower_sha256': file_sha256(follower)}
    with Link(board, follower, auto, a.port, options) as link:
        if a.command == 'play':
            if not auto:
                print('等待 leader_falcon（P-F 配置见 leader_stage3_pf.conf）……')
            window = None
            if a.window:
                from .dashboard import WindowProcess   # 只有要窗口时才需要 matplotlib
                window = WindowProcess()
            play(board, params, link, recorder, window=window, config=config)
        else:
            recorder.begin({**config, 'reps': a.reps}, board, params)
            records = collect(board, params, link, recorder, a.reps, a.seed)
            report(board, records)
            (recorder.dir / 'collect.json').write_text(json.dumps(
                {'board': board.name, 'truth': board.rows, 'reps': a.reps, 'seed': a.seed, 'follower': options},
                ensure_ascii=False, indent=2), encoding='utf-8')
    print(f'记录目录：{recorder.dir}')
    if a.command == 'play' and window:
        print('关闭窗口后退出')
        window.wait()


if __name__ == '__main__':
    main()
