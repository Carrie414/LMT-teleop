"""不需要 ROS、Gazebo 和机械臂：启动 mock_follower，在终端里玩一局、批量采集，或演练一次标定。

  python3 -m tactile_explorer.mock_game play --auto                      # 自动操作者玩地图 2
  python3 -m tactile_explorer.mock_game play --map random --seed 7 --n_blocked 8   # 用 Falcon 玩，另开终端运行 leader_falcon
  python3 -m tactile_explorer.mock_game collect --reps 5                 # 5 轮，每轮 25 格各一次，共 125 个计划位
  python3 -m tactile_explorer.mock_game collect --reps 5 --resume <上一批的目录>   # 接着采没完成的计划位，写进新目录

  python3 -m tactile_explorer.mock_game calibrate --board_id SIM-B01      # 先按钢块，再按三种材料；--purpose check 采核对集

  --follower 指定 mock_follower 的路径（默认依次找 build/leader/teleop_common 和 PATH）
  --realistic 使用真机的从端增益，并加入读数噪声（幅值见材料配置）、零偏和系统变形；不加时没有噪声
  --materials、--property_seed 决定每格的真实刚度和阻尼，局内固定
  最后面可以用 -- 追加 mock_follower 的参数，例如 -- --board_cover_mm=3
"""
import argparse
import shutil
import socket
import statistics
import subprocess
import sys
import time
from dataclasses import replace
from pathlib import Path

from .autopilot import Autopilot
from .collect import collect, make_plan, part_of, resume_plan
from .geometry import BoardFrame
from .maps import MATERIAL_CELL, MATERIAL_WORD, MEDIUM_SHARE, Board, make_board
from .press import DATA_GAP, AssistState, PressDetector, PressParams
from .provenance import file_sha256
from .protocol import pack_command, parse_monitor, parse_state
from .recorder import Recorder
from .route_planner import RoutePlanner, Times
from .scene import DEFAULT_MATERIALS, make_scene
from .session import Session, fmt
from .view import CurveBuffer, snapshot

ORIGIN, YAW, CELL = (0.5, 0.0, 0.40), -90.0, 0.04   # 与 mock_follower 的 board_* 默认值一致
SIM_C0 = 0.05
STEEL_K = 200.0        # 演练标定时的厚钢块 (N/mm)。模拟器把末端当成刚性质点，更硬时碰撞峰值会超过保护力
BACKEND = 'mock_follower'   # 这个程序只会启动模拟板；写进每份记录，不能改成别的
REALISTIC = ['--stiffness=200', '--damping=30', '--max_target_speed=0.1',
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

    def __init__(self, scene, follower, auto, port=50001, extra=()):
        self.frame = BoardFrame.from_yaw(ORIGIN, YAW)
        self.pilot = Autopilot() if auto else None
        self.monitor_sock = self._socket(port + 2)
        self.state_sock = self._socket(port + 1) if auto else None
        self.port, self.seq, self.pos, self.state = port, 0, None, AssistState.FREE
        self.process = subprocess.Popen(
            [follower, '--leader_ip=127.0.0.1', '--monitor_ip=127.0.0.1', f'--cmd_port={port}',
             f'--state_port={port + 1}', f'--monitor_port={port + 2}', '--log=false',
             *scene.follower_args(), *extra], stdout=subprocess.DEVNULL)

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
            if silence > DATA_GAP:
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


def play(board, params, link, recorder, times=Times(), say=print, choose=None, window=None, config=None, scene=None,
         time_limit=None):
    """玩一局，返回 (Session, 结果字典)。choose(session) 可以代替首选格，模拟玩家自己选格。window：WindowProcess。

    config：写进 run.json 的设置。从端程序中途退出时也先保存记录（结局 aborted），再抛出异常。
    """
    session = Session(RoutePlanner(board.start, board.goal, times), PressDetector(params), CELL * 1e3,
                      hazard=board.is_blocked, time_limit=time_limit)
    recorder.begin(config or {}, board, session=session, scene=scene)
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
                window.send(snapshot(session, t, press, press.force, press.depth, curve, backend=BACKEND))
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
        window.send(snapshot(session, time.monotonic(), curve=curve, result=result, backend=BACKEND))
    if session.finished:
        say(session.advice_text())
    if result['score'] is not None:
        say(f"探索得分 {result['score']:.1f}：有效探测 {result['effective_probes']} 次，"
            f"移动 {result['probe_moves']} 格，用时 {result['actual_time']:.1f} s")
    return session, result


def calibrate(board_id, board, scene, follower, port, options, recorder, params, purpose='fit', reps=3, window=None, say=print):
    """自动操作者演练标定流程：厚钢块 reps 次，然后每种材料各按 reps 次（换不同的格子）。返回 CalibrationSession。"""
    from .calib_session import CalibrationSession
    session = CalibrationSession(board, params, recorder, CELL * 1e3, board_id, purpose, BACKEND)
    steel = replace(scene, board=Board(['HHHHH'] * 5), stiffness=(STEEL_K,) * 25, damping=(20.0,) * 25)
    cells = [(r, c) for r in range(5) for c in range(5)]
    plan = [] if purpose == 'check' else [(True, steel, [(2, 2)] * reps)]
    if window:
        window.send(session.view())
    offset = 0 if purpose == 'fit' else 3        # 核对集尽量换别的格子
    chosen = [c for m in MATERIAL_CELL for c in _spread([c for c in cells if board.material(c) == m], reps, offset)]
    for on_steel, what, todo in [*plan, (False, scene, chosen)]:
        session.steel = on_steel
        session.reconnect()
        start, left, tries = session.count, list(todo), 0
        with Link(what, follower, True, port, options) as link:
            for frame in link.frames(lambda: left[0] if left else None):
                if frame is None:
                    session.gap()
                    continue
                for m in session.update(*frame):
                    say(m)
                if session.count > start:
                    start = session.count
                    tries += 1
                    if session.last_ok or tries >= 3:      # 无效的照样留在记录里，原地重按
                        left.pop(0)
                        tries = 0
                    if window:
                        window.send(session.view())
                if not left:
                    break
    if window:
        window.send(session.view(), last=True)
    recorder.close()
    return session


def _spread(cells, n, offset):
    return [cells[(offset + i) % len(cells)] for i in range(n)]


def _name(session, x, y):
    cell = session.cell_at(x, y)
    return fmt(cell) if cell else '板外'


def report(board, records, slots, say=print):
    """只统计填进计划位的首个有效测量；其他尝试单列次数。"""
    say('格子  真值  有效/计划  均值(N/mm)  标准差  判断正确  未采用的尝试')
    for r in range(5):
        for c in range(5):
            mine = [p.result for s, status, p in records if s.cell == (r, c) and status == 'ok']
            other = sum(s.cell == (r, c) and status != 'ok' for s, status, _ in records)
            planned = sum(s.cell == (r, c) for s in slots)
            ks = [p.stiffness for p in mine if p.stiffness is not None and not p.capped]
            good = sum(p.verdict is MATERIAL_CELL[board.material((r, c))] for p in mine)
            mean = f'{statistics.mean(ks):.2f}' if ks else '—'
            sd = f'{statistics.stdev(ks):.3f}' if len(ks) > 1 else '—'
            say(f"{fmt((r, c))}    {MATERIAL_WORD[board.material((r, c))]}   {len(mine)}/{planned}    {mean:>6}    {sd:>6}   "
                f"{good}/{len(mine)}   {other}")


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    extra = argv[argv.index('--') + 1:] if '--' in argv else []
    argv = argv[:argv.index('--')] if '--' in argv else argv
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('command', choices=['play', 'collect', 'calibrate'])
    ap.add_argument('--map', default='2', help='1、2 或 random')
    ap.add_argument('--seed', type=int, default=0, help='随机地图编号；collect 时也决定按压顺序')
    ap.add_argument('--n_blocked', type=int, help='随机地图里不可通行的格数，6、8 或 10；默认 8')
    ap.add_argument('--medium_share', type=float, default=MEDIUM_SHARE, help='不可通行格里中等材料的比例')
    ap.add_argument('--n_soft', type=int, help='旧参数，含义不变：全部不可通行格都是软格。不能与 --n_blocked 同时用')
    ap.add_argument('--materials', default=DEFAULT_MATERIALS, help='材料配置：sim_v1、legacy_v0 或 JSON 文件')
    ap.add_argument('--property_seed', type=int, help='每格物性的种子，默认与 --seed 相同')
    ap.add_argument('--auto', action='store_true', help='自动操作者（collect 总是自动）')
    ap.add_argument('--time_limit', type=float, default=0.0, help='play 整局限时（秒），默认 0 关闭')
    ap.add_argument('--window', action='store_true', help='play 打开游戏窗口，calibrate 打开标定页面（需要 python3-matplotlib 和 python3-tk）')
    ap.add_argument('--reps', type=int, default=5)
    ap.add_argument('--realistic', action='store_true')
    ap.add_argument('--follower')
    ap.add_argument('--port', type=int, default=50001, help='命令端口，状态和监视端口为 +1、+2')
    ap.add_argument('--resume', help='只用于 collect：接着采这个目录里没有完成的计划位，其他参数必须与上一批相同')
    ap.add_argument('--max_attempts', type=int, default=3, help='只用于 collect：每个计划位最多按几次')
    ap.add_argument('--log_dir', help='默认 play 用 logs/explore，collect 用 logs/collect；collect 会再按从端类型分目录')
    ap.add_argument('--board_id', help='只用于 calibrate：板号')
    ap.add_argument('--purpose', default='fit', choices=['fit', 'check'], help='只用于 calibrate：标定拟合或独立核对')
    ap.add_argument('--params', help='experiment calibrate 写出的参数，代替默认边界和 C0')
    ap.add_argument('--name', help='记录目录的前缀，例如 SIM_P01_S06_R01；后面自动加时间，不会重名')
    a = ap.parse_args(argv)
    if not 0 <= a.time_limit < float('inf') or (a.time_limit and a.command != 'play'):
        ap.error('--time_limit 只适用于 play，必须为非负有限秒数')
    try:
        board = make_board(a.map, a.seed, a.n_blocked, medium_share=a.medium_share, n_soft=a.n_soft)
    except ValueError as e:
        ap.error(str(e))
    property_seed = a.seed if a.property_seed is None else a.property_seed
    a.realistic = a.realistic or a.command == 'calibrate'
    params = PressParams(c0=SIM_C0 if a.realistic else 0.0)
    if a.params:
        import yaml
        params = PressParams.from_dict(yaml.safe_load(Path(a.params).read_text(encoding='utf-8')))
    # 标定时从端先不扣 C0（还不知道）；之后从端用的边界和 C0 必须与探索程序相同
    options = (REALISTIC if a.realistic else []) + [f'--{k}={v}' for k, v in params.assist_values().items()] + extra
    auto = a.auto or a.command == 'collect'
    if a.command == 'collect' and (a.reps < 1 or a.max_attempts < 1):
        ap.error('--reps 和 --max_attempts 必须 >= 1')
    if 'gazebo' in (a.name or '').lower() or 'panda' in (a.name or '').lower():
        ap.error('这里的数据来自模拟板，名字里不能写 gazebo 或 panda')
    follower = find_follower(a.follower)
    config = {'backend': BACKEND, 'command': a.command, 'operator': 'auto' if auto else 'human',
              'map': a.map, 'seed': a.seed, 'n_soft': a.n_soft, 'n_blocked': a.n_blocked, 'medium_share': a.medium_share, 'quarter_turns': 0,
              'swap': False, 'realistic': a.realistic, 'follower_args': options, 'follower_sha256': file_sha256(follower)}
    scene = make_scene(board, a.materials, a.seed, property_seed, a.seed + 1, noise=a.realistic)
    config['physics_sha'] = scene.physics_sha()
    if a.command == 'calibrate':
        if not a.board_id:
            ap.error('calibrate 需要 --board_id')
        window = None
        if a.window:
            from .calib_page import TITLE, CalibrationPage
            from .dashboard import WindowProcess
            window = WindowProcess(CalibrationPage, TITLE)
        recorder = Recorder(a.log_dir or 'logs/calib', a.name or f'{a.board_id}_{a.purpose}')
        session = calibrate(a.board_id, board, replace(scene, seeds={**scene.seeds, 'noise': a.seed + (1 if a.purpose == 'fit' else 501)}),
                            follower, a.port, options, recorder, params, a.purpose, 3 if a.purpose == 'fit' else 2, window)
        print(f'记录目录：{session.recorder.dir}')
        if window:
            print('关闭窗口后退出')
            window.wait()
        return
    slots = None
    if a.command == 'collect':
        config['reps'] = a.reps
        config['resumed_from'] = Path(a.resume).resolve().name if a.resume else None
        try:
            slots = resume_plan(a.resume, config, params.to_dict()) if a.resume else make_plan(a.reps, a.seed)
        except (OSError, KeyError, ValueError) as e:
            ap.error(f'无法续采：{e}')
        config['part'] = part_of(a.resume) + 1 if a.resume else 0
        # 每一批换一个噪声种子，否则续采会重复上一批的噪声；自己用 -- --sim_seed 指定时以它为准
        config['sim_seed'] = a.seed + 1 + 1000 * config['part']
        scene = make_scene(board, a.materials, a.seed, property_seed, config['sim_seed'], noise=a.realistic)
        if all(s.done_in for s in slots):
            ap.error('上一批已经全部完成')
        recorder = Recorder(Path(a.log_dir or 'logs/collect') / BACKEND, a.name or a.command)
    else:
        recorder = Recorder(a.log_dir or 'logs/explore', a.name or a.command)
    with Link(scene, follower, auto, a.port, options) as link:
        if a.command == 'play':
            if not auto:
                print('等待 leader_falcon（P-F 配置见 leader_stage3_pf.conf）……')
            window = None
            if a.window:
                from .dashboard import WindowProcess   # 只有要窗口时才需要 matplotlib
                window = WindowProcess()
            play(board, params, link, recorder, window=window, config=config, scene=scene,
                 time_limit=a.time_limit or None)
        else:
            recorder.begin({**config, 'max_attempts': a.max_attempts, 'cell_size': CELL * 1e3}, board, params, scene=scene)
            try:
                report(board, collect(board, params, link, recorder, slots, CELL * 1e3, a.max_attempts,
                                      config['resumed_from']), slots)
            except KeyboardInterrupt:
                print('已中断')
            missing = [s.plan_id for s in slots if not s.done_in]
            if missing:
                print(f'还有 {len(missing)} 个计划位没有完成：{missing}\n接着采：同样的参数加 --resume {recorder.dir}')
            print('核查：python3 -m tactile_explorer.check_collect ' + str(recorder.dir.parent))
    print(f'记录目录：{recorder.dir}')
    if a.command == 'play' and window:
        print('关闭窗口后退出')
        window.wait()


if __name__ == '__main__':
    main()
