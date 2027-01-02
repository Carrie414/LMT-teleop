"""探索推荐 + 数字孪生显示节点。

订阅：/teleop/ee_pose、/teleop/ee_wrench（环境作用在末端上的力，基座系）
      /teleop/press（从端逐级加力的状态和结果，press_source = assist 时必需）
      /board/pose、/board/start_goal（use_vision:=true 时由 vision_node 发布）
发布：/explore/markers（RViz）、/explore/state（整局快照 JSON，dashboard 窗口用）、
      /explore/advice（JSON）、/explore/text（中文提示）
服务：/explore/reset（保存当前记录并重新开始）

真值地图（truth_map）只用于核验、评分，以及仿真里判断小车是否陷车，不参与推荐；结束之后才公布。

时间：位姿、力、按压状态各自记录收到的时刻，游戏计时也用同一个本机单调时钟 time.monotonic()，不用消息里的时间戳
（来自别的机器或仿真时钟，速度可能不同）。需要的数据有一项过期就暂停，由独立的定时器继续计时和判断超时。
"""
import json
import time
from collections import deque

import rclpy
from geometry_msgs.msg import Point, PoseStamped, WrenchStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import ColorRGBA, Float64MultiArray, Int32MultiArray, String
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray

from .board_record import load as load_record, press_params
from .geometry import BoardFrame
from .maps import HARD, MEDIUM, MEDIUM_SHARE, make_board
from .planner import N
from .press import DATA_GAP, AssistState, Phase, PressDetector, PressParams, Stop, assist_mismatch
from .protocol import PressTelemetry
from .recorder import Recorder
from .route_planner import RoutePlanner, Times
from .scene import Scene
from .session import ABORT_MESSAGE, LIFT_MESSAGE, Outcome, Session, fmt
from .view import RAMP, ROUTE_STYLE, CurveBuffer, cell_view, snapshot

POSE_TIMEOUT = PRESS_TIMEOUT = DATA_GAP   # 超过这么久没有更新就算中断 (s)；力用参数 wrench_timeout_ms
WARN_AFTER = 1.0      # 中断持续这么久才提示，短暂抖动只暂停不提示 (s)
SAVE_RETRY = 1.0      # 记录写入失败后隔多久再试 (s)
DISPLAY_PERIOD = 0.1  # RViz 和窗口的刷新周期 (s)
TRUTH_COLOR = {HARD: RAMP[-1], MEDIUM: (0.95, 0.52, 0.15), 'S': (0.85, 0.1, 0.1)}
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class ExplorerNode(Node):
    def __init__(self):
        super().__init__('explorer')
        self.config = {}             # 全部参数的实际取值，写进 run.json

        def p(name, default):
            v = self.declare_parameter(name, default)
            self.config[name] = list(v.value) if isinstance(default, list) else v.value
            return v
        self.frame_id = p('base_frame', 'base').value
        self.cell = float(p('cell_size', 0.04).value)
        self.use_vision = bool(p('use_vision', False).value)
        origin = [float(v) for v in p('board_origin', [0.5, 0.0, 0.40]).value]
        yaw = float(p('board_yaw_deg', -90.0).value)
        self.start = tuple(int(v) for v in p('start', [0, 0]).value)
        self.goal = tuple(int(v) for v in p('goal', [N - 1, N - 1]).value)
        self.probe_offset = float(p('probe_offset', 0.0).value)  # 末端坐标原点到探头尖端的距离 (m)
        self.wrench_timeout = float(p('wrench_timeout_ms', 100.0).value) / 1e3
        p('backend', 'ros2')         # 数据来自哪种从端：mock_follower / gazebo / panda。只写进记录，标定放行时检查
        self.max_rate = float(p('max_rate_hz', 250.0).value)
        self.log_dir = p('log_dir', 'logs/explore').value
        self.name = p('trial_name', '').value
        truth_map = str(p('truth_map', '0').value)      # '0' = 不核验，'1'、'2' 或 'random'
        seed, n_soft = int(p('map_seed', 0).value), int(p('n_soft', 0).value)    # n_soft：旧参数，0 = 不用
        n_blocked, share = int(p('n_blocked', 0).value), float(p('medium_share', MEDIUM_SHARE).value)
        turns, swap = int(p('quarter_turns', 0).value), bool(p('swap', False).value)
        scene_file = p('scene_file', '').value          # 仿真场景快照：启动文件生成，从端用的是同一份
        self.scene = Scene.load(scene_file) if scene_file else None
        self.truth = self.scene.board if self.scene else None if truth_map == '0' else make_board(
            truth_map, seed, n_blocked or None, turns, swap, share, n_soft or None)
        self.simulated = bool(p('simulated', False).value)   # 仿真：小车开上误判的软格时当场陷车
        self.press_source = p('press_source', 'assist').value
        if self.press_source not in ('assist', 'stream'):
            raise ValueError('press_source 只能是 assist（从端逐级加力）或 stream（旧方法）')
        self.time_limit = float(p('time_limit', 0.0).value) or None   # 0 = 无整局限时
        self.wait_for_engage = bool(p('wait_for_engage', False).value)
        self.times = Times(*(float(p(f'times.{k}', getattr(Times, k)).value) for k in ('press', 'car', 'travel')))
        self.meta = {'layout': {'quarter_turns': turns, 'swap': swap}, 'press_source': self.press_source}
        defaults = PressParams().to_dict()
        self.press_params = PressParams.from_dict(
            {k: type(v)(p(f'press.{k}', v).value) for k, v in defaults.items()})
        record = p('board_record', '').value      # 实体板的标定档案：换用它的 C0 和类别边界，不读逐格参考值
        if record:
            data = load_record(record)
            self.press_params = press_params(data, self.press_params)
            self.meta.update(board_id=data['board_id'], params_version=data['params_version'])
            self.config.update({f'press.{k}': v for k, v in self.press_params.to_dict().items()})
        conf = p('assist_conf', '').value         # 从端的配置文件：真机和 Gazebo 必须给出，两边参数不一致就不开局
        if conf and self.press_source == 'assist':
            wrong = assist_mismatch(conf, self.press_params)
            if wrong:
                raise ValueError(f'从端配置 {conf} 与探索程序不一致：{"；".join(wrong)}')
        elif self.press_source == 'assist' and self.config['backend'] in ('panda', 'gazebo'):
            raise ValueError('逐级加力需要 assist_conf：写明从端用的配置文件，用来核对参数版本')
        if self.cell <= 0:
            raise ValueError('cell_size 必须 > 0')
        if self.truth and not self.use_vision and (self.truth.start, self.truth.goal) != (self.start, self.goal):
            raise ValueError(f'起终点参数 {self.start}->{self.goal} 与布局不符，应为 '
                             f'{self.truth.start}->{self.truth.goal}')

        self.frame = None if self.use_vision else BoardFrame.from_yaw(origin, yaw)
        self.session = self.recorder = None
        self.force = self.press = None
        # 各路数据最近一次收到的时刻；None = 还没有收到过
        self.pose_time = self.force_time = self.press_time = None
        self.last_t = 0.0
        self.missing_since = None    # 数据从什么时候开始不全
        self.silent = False          # 已提示数据中断
        self.curve = CurveBuffer()
        self.result = None
        self.clear_markers = True
        self.tip = None
        self.trail = deque(maxlen=1500)
        self.saved, self.retry_at = False, 0.0
        self.closing = False         # 已要求重开，这一局不再更新，等记录保存成功

        self.markers = self.create_publisher(MarkerArray, '/explore/markers', LATCHED)
        self.advice_pub = self.create_publisher(String, '/explore/advice', LATCHED)
        self.state_pub = self.create_publisher(String, '/explore/state', LATCHED)
        self.text_pub = self.create_publisher(String, '/explore/text', LATCHED)
        self.create_subscription(WrenchStamped, '/teleop/ee_wrench', self.on_wrench, qos_profile_sensor_data)
        self.create_subscription(Float64MultiArray, '/teleop/press', self.on_press, qos_profile_sensor_data)
        self.create_subscription(PoseStamped, '/teleop/ee_pose', self.on_pose, qos_profile_sensor_data)
        if self.wait_for_engage:
            self.create_subscription(Float64MultiArray, '/teleop/operator', self.on_operator, 1)
        if self.use_vision:
            self.create_subscription(PoseStamped, '/board/pose', self.on_board, LATCHED)
            self.create_subscription(Int32MultiArray, '/board/start_goal', self.on_start_goal, LATCHED)
            self.create_subscription(String, '/board/status', self.on_board_status, LATCHED)
            self.get_logger().info('等待 board_vision 给出板的位姿、起终点，并通过 5 点验收')
        self.vision_cells = self.next_frame = None
        self.board_stale = False     # 这一局开始之后板动过或重新定位过：即使又验收通过，也要重新开局
        self.board = {'state': 'searching', 'passed': False}     # 视觉定位的状态；不用视觉时不看它
        self.create_service(Trigger, '/explore/reset', self.on_reset)
        self.create_timer(0.05, self.watch)
        self.create_timer(DISPLAY_PERIOD, self.draw)
        if not self.use_vision:
            self.begin()

    # ---------------- 流程 ----------------
    def on_operator(self, msg):
        # 桥接只对有目标且离合接合的命令置 1。重开后要求新的接合反馈。
        engaged = len(msg.data) >= 3 and msg.data[1] == 1 and msg.data[2] == 0
        self.released |= not engaged
        self.engaged = engaged and self.released

    def begin(self):
        self.engaged = self.released = False     # 重开时可能还接合着：先看到松开，再接合才算
        session = Session(RoutePlanner(self.start, self.goal, self.times), PressDetector(self.press_params),
                          self.cell * 1e3, self.time_limit,
                          self.truth.is_blocked if self.simulated and self.truth else None)
        recorder = Recorder(self.log_dir, self.name)
        recorder.begin(dict(self.config), self.truth, session=session, scene=self.scene)
        self.session, self.recorder = session, recorder      # 记录目录建好之后才换成新的一局
        self.saved, self.closing, self.result = False, False, None
        self.board_stale = False
        self.trail.clear()
        self.curve.clear()
        self.clear_markers = True    # 清掉上一局留下的标记
        self.get_logger().info(f'开始探索，记录目录 {self.recorder.dir}')
        self.announce()
        if self.wait_for_engage:
            self.set_text('仿真就绪后，在键盘控制窗口按 Enter 开始计时')

    def announce(self, messages=()):
        for m in messages:
            self.get_logger().info(m)
        text = self.session.advice_text()
        self.get_logger().info(f'>>> {text}')
        s = self.session
        action = 'finished' if s.finished else 'press' if s.target else 'drive'
        self.advice_pub.publish(String(data=json.dumps({
            'action': action, 'paused': s.paused, 'outcome': s.outcome.value, 'cell': s.target, 'text': text,
            'target': self.cell_point(s.target, 0.0) if s.target else None,
            'options': [{'cell': o.cell, 'name': fmt(o.cell), 'route': o.route, 'seconds': round(o.seconds, 1),
                         'unknown': o.unknown} for o in s.options],
            'surface_normal': [float(v) for v in self.frame.rotation[:, 2]],
            'press_index': len(self.session.presses)}, ensure_ascii=False)))
        self.set_text(' | '.join([*messages, text]))

    def set_text(self, text):
        self.text_pub.publish(String(data=text))

    def finish(self):
        """保存本局记录，返回是否已保存。写入失败时不算保存，由 watch() 定时重试。"""
        if self.saved or self.recorder is None:
            return True
        try:
            r = self.recorder.finish(self.session, self.meta, self.truth)
        except OSError as e:
            self.retry_at = time.monotonic() + SAVE_RETRY
            text = f'记录没有保存成功（{e}），正在重试：请检查磁盘空间和目录权限 {self.recorder.dir}'
            if not self.context.ok():
                print(f'[explorer] {text}', flush=True)
                return False
            self.get_logger().error(text)
            self.set_text(text)
            return False
        self.saved, self.result = True, r
        line = f"已保存：按压 {r['actual_presses']} 次，无效 {r['invalid_presses']} 次，小车 {r['car_steps']} 步"
        if r['outcome'] == 'aborted':
            line += '（未完成，记为 aborted）'
        elif 'correct' in r:
            line += f"，核验{'通过' if r['correct'] else '未通过'}，误通行 {len(r['false_pass'])} 格"
            line += '，本轮无成绩' if r['score'] is None else (
                f"，探索得分 {r['score']:.1f}（有效探测 {r['effective_probes']} 次，移动 {r['probe_moves']} 格）")
        if not self.context.ok():  # Ctrl+C 之后 ROS 已关闭，只能直接打印
            print(f'[explorer] {line}', flush=True)
            return True
        self.get_logger().info(line)
        self.set_text(f'{self.session.advice_text()} | {line}')
        return True

    def on_reset(self, _, response):
        if self.session is None:
            response.success, response.message = False, '还没有板的位姿'
            return response
        if self.board_problem():
            response.success, response.message = False, f'{self.board_problem()}：先 /board/relocate，再用 /board/check_point 验收'
            return response
        if self.robot_stopped():
            response.success = False
            response.message = '机械臂保护停止还没有解除：人工检查、在 Desk 里解除、重新启动从端程序之后再开局'
            return response
        self.closing = True          # 从这里起上一局不再更新；没存好就停在这里，由 watch() 定时重试
        if not self.finish():
            response.success, response.message = False, '上一局的记录还没有保存成功，正在重试：先检查磁盘空间和目录权限，再重开一次'
            return response
        if self.use_vision and self.vision_cells:
            self.start, self.goal = self.vision_cells
            self.frame = self.next_frame
        try:
            self.begin()
        except OSError as e:
            response.success, response.message = False, f'上一局已保存，但新的记录目录建不了：{e}'
            return response
        response.success, response.message = True, str(self.recorder.dir)
        return response

    # ---------------- 输入 ----------------
    def on_board(self, msg):
        p, q = msg.pose.position, msg.pose.orientation
        self.next_frame = BoardFrame.from_pose((p.x, p.y, p.z), (q.x, q.y, q.z, q.w))
        self.try_vision_start()      # 一局开始后坐标冻结：新的位姿只在下一局使用，按压途中不会突然切换

    def on_board_status(self, msg):
        before, self.board = self.board, json.loads(msg.data)
        self.board_stale = self.board_stale or self.session is not None and not self.board['passed']
        if self.board['state'] == 'moved' and before['state'] != 'moved':
            text = '实验板被移动，本局已暂停（计时不停）：请固定好板，重新定位并验收，再重新开局'
            self.get_logger().error(text)
            self.set_text(text)
        self.try_vision_start()

    def board_problem(self):
        """视觉定位不允许现在探索的原因；没有问题返回 None。短时遮挡不算问题。"""
        if not self.use_vision or self.board['passed']:
            return None
        return '实验板被移动' if self.board['state'] == 'moved' else '板的定位还没有通过验收'

    def board_changed(self):
        """本局的坐标是否已经作废。"""
        return self.use_vision and self.session is not None and self.board_stale

    def on_start_goal(self, msg):
        if len(msg.data) == 4:
            self.vision_cells = (tuple(msg.data[:2]), tuple(msg.data[2:]))
            self.try_vision_start()

    def try_vision_start(self):
        if self.session is None and self.next_frame is not None and self.vision_cells and self.board_problem() is None:
            self.start, self.goal = self.vision_cells
            self.frame = self.next_frame
            if self.truth and (self.truth.start, self.truth.goal) != (self.start, self.goal):
                self.get_logger().warn('视觉识别的起终点与 truth_map 布局不符，核验结果不可信')
            self.begin()

    def on_wrench(self, msg):
        f = msg.wrench.force
        self.force, self.force_time = (f.x, f.y, f.z), time.monotonic()

    def on_press(self, msg):
        self.press, self.press_time = PressTelemetry.from_values(msg.data), time.monotonic()
        if self.robot_stopped() and self.session is not None and not self.session.finished and not self.saved:
            self.session.robot_stop(self.press_time)   # 之后不会再有位姿，在这里直接结束
            self.announce()
            self.finish()

    def robot_stopped(self):
        return self.press is not None and self.press.stop is Stop.ROBOT_STOP

    # ---------------- 数据是否齐全 ----------------
    def missing(self, now):
        """现在缺哪几路数据。逐级加力时力由从端判断并随按压状态上报，所以不要求单独的力话题。"""
        needed = [('位姿', self.pose_time, POSE_TIMEOUT)]
        if self.press_source == 'assist':
            needed.append(('按压状态', self.press_time if self.press else None, PRESS_TIMEOUT))
        else:
            needed.append(('力', self.force_time, self.wrench_timeout))
        names = [name for name, at, limit in needed if at is None or now - at > limit]
        # 板动了之后，坐标和格子对不上：和数据中断一样停住小车、作废按压，直到重新开局
        return [*names, '板定位'] if self.board_changed() else names

    def watch(self):
        """定时检查，不依赖任何一路数据到达：计时、超时，以及数据中断时的暂停。"""
        s, now = self.session, time.monotonic()
        if s is None:
            return
        if s.finished or self.closing:
            if not self.saved and now >= self.retry_at:
                self.finish()
            return
        names = self.missing(now)
        if names:
            self.recorder.sync(s)
            if self.missing_since is None:
                self.missing_since = now
            if s.interrupt(now):
                self.get_logger().warn(f"{'、'.join(names)}数据中断，本次按压作废，请抬起后重按")
            seen = self.pose_time or self.force_time or self.press_time
            if seen and not self.silent and now - self.missing_since > WARN_AFTER:
                self.silent = True
                text = ('板动过或重新定位过，本局已暂停（计时不停）：验收通过后请重新开局' if self.board_changed() else
                        f"从端数据中断（{'、'.join(names)}），已暂停：请检查从端程序和网络，恢复后自动继续（计时不停）")
                self.get_logger().warn(text)
                self.set_text(text)
        else:
            s.tick(now)
        if s.finished:
            self.announce()
            self.finish()

    def recovered(self):
        if self.silent:
            self.get_logger().info('从端数据已恢复，继续')
            if not self.session.finished:
                self.set_text(self.session.advice_text())
        self.silent, self.missing_since = False, None

    def on_pose(self, msg):
        now = time.monotonic()
        self.pose_time = now
        if self.robot_stopped() and now - self.press_time > 1.0:
            self.press = None   # 通知早已发完又有了位姿：从端已重新启动
        if self.session is None or self.frame is None or now - self.last_t < 1.0 / self.max_rate:
            return
        self.last_t = now
        p = msg.pose
        tip = (p.position.x, p.position.y, p.position.z)
        if self.probe_offset:
            q = (p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w)
            tip = tuple(BoardFrame.from_pose(tip, q).to_base((0, 0, self.probe_offset)))
        self.tip = tip
        if self.missing(now):
            self.watch()         # 位姿还在，但力或按压状态断了：不能用旧数据继续
            return
        self.recovered()
        if self.session.finished or self.closing:
            return
        x, y, h = (float(v) * 1e3 for v in self.frame.to_board(tip))
        press = self.press if self.press_source == 'assist' else None
        fn = press.force if press else self.frame.normal_force(self.force)
        starting = self.wait_for_engage and self.session.t_start is None
        if starting and not self.engaged and not (press and press.stop is Stop.ROBOT_STOP):
            return
        messages = self.session.update(now, x, y, h, fn, press)
        if starting and not messages and not self.session.finished:
            self.set_text(self.session.advice_text())
        self.recorder.sync(self.session)
        self.recorder.track(now, x, y, h, fn)
        cell = self.session.cell_at(x, y)
        name = fmt(cell) if cell else '板外'
        if press:
            self.curve.feed_assist(press, h, name)
        else:
            self.curve.feed_stream(self.session.detector, len(self.session.presses), fn, name)
        if not self.trail or sum((a - b) ** 2 for a, b in zip(self.trail[-1], tip)) > 1e-6:
            self.trail.append(tip)
        if messages:
            if messages in ([LIFT_MESSAGE], [ABORT_MESSAGE]):
                self.get_logger().info(messages[0])
                self.set_text(messages[0])
            else:
                self.announce(messages)
        if self.session.finished:
            self.announce()
            self.finish()

    # ---------------- 显示 ----------------
    def cell_point(self, cell, height):
        x, y = ((cell[1] - (N - 1) / 2) * self.cell, ((N - 1) / 2 - cell[0]) * self.cell)
        return [float(v) for v in self.frame.to_base((x, y, height))]

    def marker(self, ns, mid, kind, color, scale, position=None, alpha=1.0):
        m = Marker()
        m.header.frame_id = self.frame_id
        m.ns, m.id, m.type, m.action = ns, mid, kind, Marker.ADD
        m.color = ColorRGBA(r=float(color[0]), g=float(color[1]), b=float(color[2]), a=float(alpha))
        m.scale.x, m.scale.y, m.scale.z = (float(s) for s in scale)
        m.pose.orientation.w = 1.0
        if position is not None:
            m.pose.position = Point(x=float(position[0]), y=float(position[1]), z=float(position[2]))
        return m

    def draw(self):
        if self.session is None or self.frame is None:
            return
        s, arr, now = self.session, MarkerArray(), time.monotonic()
        if self.clear_markers:       # 新的一局：先清空，不留旧路线和旧文字
            self.clear_markers = False
            arr.markers.append(self.marker('', 0, Marker.CUBE, (0, 0, 0), (0, 0, 0)))
            arr.markers[-1].action = Marker.DELETEALL
        self.draw_cells(arr)
        self.draw_routes(arr)
        bad = s.finished and s.outcome is not Outcome.DONE
        arr.markers.append(self.marker('car', 0, Marker.CUBE, (0.8, 0.1, 0.1) if bad else (0.95, 0.55, 0.1),
                                       (self.cell * 0.4, self.cell * 0.4, 0.008), self.cell_point(s.car, 0.006)))
        self.line(arr, 'car_trail', 0, s.car_trail, (0.95, 0.55, 0.1), 0.06, 0.010, shift=-0.06)
        if self.tip is not None:
            arr.markers.append(self.marker('probe', 0, Marker.SPHERE, (0.15, 0.15, 0.2), (0.012,) * 3, self.tip))
            fresh = self.force is not None and now - self.force_time < self.wrench_timeout
            size = sum(v * v for v in self.force) ** 0.5 if fresh else 0.0
            force = self.marker('force', 0, Marker.ARROW, (0.85, 0.1, 0.6), (0.005, 0.011, 0.012))
            if size > 0.2:  # 10 mm / N
                tail = [t + 0.01 * v for t, v in zip(self.tip, self.force)]
                force.points = [Point(x=float(v[0]), y=float(v[1]), z=float(v[2])) for v in (self.tip, tail)]
            else:
                force.action = Marker.DELETE
            arr.markers.append(force)
        trail = self.marker('trail', 0, Marker.LINE_STRIP, (0.4, 0.4, 0.45), (0.0015, 0, 0), alpha=0.7)
        if len(self.trail) > 1:
            trail.points = [Point(x=float(v[0]), y=float(v[1]), z=float(v[2])) for v in self.trail]
        else:
            trail.action = Marker.DELETE
        arr.markers.append(trail)
        # RViz 三维文字的限制：没有中文字体，空格会让文字错位。所以用英文、不含空格，每行一个标记；
        # 中文提示看终端或 /explore/text
        p = self.press if self.press_source == 'assist' else None
        lifting = p and p.state in (AssistState.UNLOAD, AssistState.WAIT_HAND) or s.detector.phase is Phase.LIFT
        hint = (s.outcome.value.upper() if s.finished else 'PAUSED' if s.paused or self.silent else
                'LIFT' if lifting else
                f'PRESS>{fmt(s.target)}' if s.target else 'DRIVE')
        depth = p.depth if p else s.detector.depth
        lines = [hint, f'routes={s.routes.remaining}/{s.routes.total}', f'presses={s.press_count}', f'car={fmt(s.car)}',
                 (f'time={s.elapsed(now):.0f}/{s.time_limit:.0f}s' if s.time_limit else f'time={s.elapsed(now):.0f}s'), f'depth={depth:.1f}mm']
        if s.finished and self.result:
            lines[1:] = ['score=--' if self.result['score'] is None else f"score={self.result['score']:.1f}", *lines[1:]]
        if p and p.state is AssistState.LOAD:
            lines.append(f'load={p.target:.0f}N')
        for i, o in enumerate(s.options):
            lines.append(f'{i + 1:02d}>{fmt(o.cell)}|{o.unknown}todo|{o.steps}steps|{o.seconds:.0f}s')
        colors = [(0.05, 0.1, 0.3)] * (len(lines) - len(s.options)) + list(ROUTE_STYLE[:len(s.options)])
        for i in range(12):          # 固定的编号：用不到的一律删除，不会残留
            line = lines[i] if i < len(lines) else None
            size = self.cell * (0.45 if i == 0 else 0.30)
            text = self.marker('status', i, Marker.TEXT_VIEW_FACING, colors[i] if line else (0, 0, 0), (0, 0, size),
                               self.frame.to_base((self.cell * (N / 2 + 1.9), self.cell * (2.2 - 0.48 * i), 0.01)))
            self.keep(arr, text, line is not None)
            text.text = line or ''
        self.markers.publish(arr)
        force = p.force if p else self.frame.normal_force(self.force) if self.force is not None else None
        self.state_pub.publish(String(data=json.dumps(
            snapshot(s, now, p, force, depth, self.curve, self.silent, self.result, self.config['backend']),
            ensure_ascii=False)))

    @staticmethod
    def keep(arr, m, visible):
        """加入标记；不需要显示时改为删除，避免残留。"""
        if not visible:
            m.action = Marker.DELETE
        arr.markers.append(m)

    def line(self, arr, ns, mid, cells, color, width, height, shift=0.0, kind=None, size=0.0):
        """沿格心画折线；kind 不为 None 时改为在格心画形状。width、size、shift 以格宽为单位。"""
        k = self.cell
        scale = (width * k, 0, 0) if kind is None else (size * k, size * k, size * k * 0.3)
        m = self.marker(ns, mid, Marker.LINE_STRIP if kind is None else kind, color, scale)
        points = []
        for r, c in cells or ():
            x, y = (c - (N - 1) / 2 + shift) * k, ((N - 1) / 2 - r - shift) * k
            if kind == Marker.TRIANGLE_LIST:    # 每个格子一个三角形
                h = size * k / 2
                m.scale.x = m.scale.y = m.scale.z = 1.0
                points += [(x, y + h), (x - h, y - h), (x + h, y - h)]
            else:
                points.append((x, y))
        m.points = [Point(x=float(v[0]), y=float(v[1]), z=float(v[2])) for v in
                    (self.frame.to_base((x, y, height)) for x, y in points)]
        self.keep(arr, m, len(points) > 1 or (kind is not None and len(points) > 0))

    def draw_cells(self, arr):
        s, k, readings = self.session, self.cell, self.session.stiffness()
        q = [float(v) for v in self.frame.quat()]
        truth = self.truth if s.finished and self.result and 'correct' in self.result else None
        for (r, c) in s.planner.cells:
            i, v = r * N + c, cell_view(s, (r, c), readings)
            m = self.marker('cells', i, Marker.CUBE, v['color'], (k * 0.94, k * 0.94, 0.004),
                            self.cell_point((r, c), -0.002), 0.95)
            o = m.pose.orientation
            o.x, o.y, o.z, o.w = q
            arr.markers.append(m)
            x, y = (c - (N - 1) / 2) * k, ((N - 1) / 2 - r) * k
            ink = (1.0, 1.0, 1.0) if sum(v['color']) < 1.35 else (0.05, 0.05, 0.05)
            ends = {s.planner.start: '(S)', s.planner.goal: '(G)'}
            # RViz 三维文字没有中文，不能有空格，也不能是空字符串（会崩溃）
            for ns, text, dy, size in (('name', v['name'] + ends.get((r, c), ''), 0.32, 0.17),
                                       ('labels', v['text'], 0.0, 0.26), ('count', f"x{v['count']}", -0.32, 0.17)):
                t = self.marker(ns, i, Marker.TEXT_VIEW_FACING, ink, (0, 0, k * size),
                                self.frame.to_base((x, y + dy * k, 0.008)))
                t.text = text
                arr.markers.append(t)
            hatch = self.marker('pending', i, Marker.LINE_LIST, (0.35, 0.25, 0.0), (k * 0.03, 0, 0))
            for a, b in (((-.45, 0), (0, .45)), ((-.45, -.45), (.45, .45)), ((0, -.45), (.45, 0))):
                hatch.points += [Point(x=float(w[0]), y=float(w[1]), z=float(w[2])) for w in
                                 (self.frame.to_base((x + u * k, y + w * k, 0.002)) for u, w in (a, b))]
            self.keep(arr, hatch, v['pending'])
            # 结束后公布真实布局：每格右上角一个小方块，绿 = 硬，橙 = 中，红 = 软
            real = self.marker('truth', i, Marker.CUBE, TRUTH_COLOR[truth.material((r, c)) if truth else HARD],
                               (k * 0.16, k * 0.16, 0.006), self.frame.to_base((x + 0.36 * k, y + 0.36 * k, 0.004)))
            self.keep(arr, real, truth is not None)

    def draw_routes(self, arr):
        s, k = self.session, self.cell
        shapes = (Marker.SPHERE_LIST, Marker.CUBE_LIST, Marker.TRIANGLE_LIST)
        showing = not s.finished and not s.route
        for i in range(3):           # 三条路线错开画，形状和颜色都不同；失效的立即删除
            o = s.options[i] if showing and i < len(s.options) else None
            shift = (i - 1) * 0.10
            self.line(arr, 'route', i, o and o.route, ROUTE_STYLE[i], 0.05, 0.008 + 0.002 * i, shift)
            self.line(arr, 'route_mark', i, o and o.route, ROUTE_STYLE[i], 0, 0.009 + 0.002 * i, shift, shapes[i], 0.16)
        box = self.marker('next', 0, Marker.LINE_STRIP, ROUTE_STYLE[0], (k * 0.07, 0, 0))
        if s.target and not s.finished:
            x, y = (s.target[1] - (N - 1) / 2) * k, ((N - 1) / 2 - s.target[0]) * k
            box.points = [Point(x=float(w[0]), y=float(w[1]), z=float(w[2])) for w in
                          (self.frame.to_base((x + u * k, y + v * k, 0.007))
                           for u, v in ((-.44, -.44), (.44, -.44), (.44, .44), (-.44, .44), (-.44, -.44)))]
        self.keep(arr, box, bool(box.points))
        # 已确认的完整路线：未到终点前是计划，到达后是最终通行路线
        self.line(arr, 'path', 0, s.route, (0.04, 0.48, 0.29), 0.17, 0.007)
        best = self.result.get('optimal_path') if s.finished and self.result else None
        self.line(arr, 'optimal', 0, best, (0.1, 0.1, 0.1), 0.05, 0.014, 0.12)


def main():
    rclpy.init()
    node = None
    try:
        node = ExplorerNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node is not None and node.session is not None:
            node.finish()  # 中途退出也保存，结果标为 aborted
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
