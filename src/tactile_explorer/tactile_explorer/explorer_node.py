"""探索推荐 + 数字孪生显示节点。

订阅：/teleop/ee_pose、/teleop/ee_wrench（环境作用在末端上的力，基座系）
      /board/pose、/board/start_goal（use_vision:=true 时由 vision_node 发布）
发布：/explore/markers（RViz）、/explore/advice（JSON）、/explore/text（中文提示）
服务：/explore/reset（保存当前记录并重新开始）

真值地图只在 truth_map > 0 时读取，且只用于结束后的核验，不参与推荐。
"""
import json
import time
from collections import deque

import rclpy
from geometry_msgs.msg import Point, PoseStamped, WrenchStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import ColorRGBA, Int32MultiArray, String
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray

from .geometry import BoardFrame
from .maps import load_board
from .planner import Action, Cell, N, Planner
from .press import Phase, PressDetector, PressParams
from .recorder import Recorder
from .session import Session

COLORS = {Cell.UNKNOWN: (0.95, 0.95, 0.95), Cell.HARD: (0.25, 0.75, 0.35),
          Cell.SOFT: (0.90, 0.25, 0.25), Cell.PENDING: (0.98, 0.80, 0.15)}
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class ExplorerNode(Node):
    def __init__(self):
        super().__init__('explorer')
        p = self.declare_parameter
        self.policy = p('policy', 'A0').value
        self.frame_id = p('base_frame', 'base').value
        self.cell = float(p('cell_size', 0.04).value)
        self.use_vision = bool(p('use_vision', False).value)
        origin = [float(v) for v in p('board_origin', [0.5, 0.0, 0.40]).value]
        yaw = float(p('board_yaw_deg', -90.0).value)
        self.start = tuple(int(v) for v in p('start', [0, 0]).value)
        self.goal = tuple(int(v) for v in p('goal', [N - 1, N - 1]).value)
        self.probe_offset = float(p('probe_offset', 0.0).value)  # 末端坐标原点到探头尖端的距离 (m)
        self.wrench_timeout = float(p('wrench_timeout_ms', 100.0).value) / 1e3
        self.max_rate = float(p('max_rate_hz', 250.0).value)
        self.log_dir = p('log_dir', 'logs/explore').value
        self.name = p('trial_name', '').value
        truth_map = int(p('truth_map', 0).value)
        turns, swap = int(p('quarter_turns', 0).value), bool(p('swap', False).value)
        self.truth = load_board(truth_map, turns, swap) if truth_map else None
        self.meta = {'layout': {'quarter_turns': turns, 'swap': swap}}
        defaults = PressParams().to_dict()
        self.press_params = PressParams.from_dict(
            {k: type(v)(p(f'press.{k}', v).value) for k, v in defaults.items()})
        if self.cell <= 0:
            raise ValueError('cell_size 必须 > 0')
        if self.truth and not self.use_vision and (self.truth.start, self.truth.goal) != (self.start, self.goal):
            raise ValueError(f'起终点参数 {self.start}->{self.goal} 与布局不符，应为 '
                             f'{self.truth.start}->{self.truth.goal}')

        self.frame = None if self.use_vision else BoardFrame.from_yaw(origin, yaw)
        self.session = self.recorder = None
        self.force, self.force_time = None, 0.0
        self.last_t = 0.0
        self.tip = None
        self.trail = deque(maxlen=1500)
        self.saved = False
        self.no_force_warned = False

        self.markers = self.create_publisher(MarkerArray, '/explore/markers', LATCHED)
        self.advice_pub = self.create_publisher(String, '/explore/advice', LATCHED)
        self.text_pub = self.create_publisher(String, '/explore/text', LATCHED)
        self.create_subscription(WrenchStamped, '/teleop/ee_wrench', self.on_wrench, qos_profile_sensor_data)
        self.create_subscription(PoseStamped, '/teleop/ee_pose', self.on_pose, qos_profile_sensor_data)
        if self.use_vision:
            self.create_subscription(PoseStamped, '/board/pose', self.on_board, LATCHED)
            self.create_subscription(Int32MultiArray, '/board/start_goal', self.on_start_goal, LATCHED)
            self.get_logger().info('等待 vision_node 给出板的位姿和起终点')
        self.vision_cells = None
        self.create_service(Trigger, '/explore/reset', self.on_reset)
        self.create_timer(0.05, self.draw)
        if not self.use_vision:
            self.begin()

    # ---------------- 流程 ----------------
    def begin(self):
        self.session = Session(Planner(self.start, self.goal, self.policy), PressDetector(self.press_params),
                               self.cell * 1e3)
        self.recorder = Recorder(self.log_dir, self.name)
        self.saved = False
        self.trail.clear()
        self.get_logger().info(f'开始探索：策略 {self.policy}，记录目录 {self.recorder.dir}')
        self.announce()

    def announce(self, messages=()):
        for m in messages:
            self.get_logger().info(m)
        text = self.session.advice_text()
        self.get_logger().info(f'>>> {text}')
        a = self.session.advice
        target = self.cell_point(a.cell, 0.0) if a.cell else None
        self.advice_pub.publish(String(data=json.dumps({
            'action': a.action.value, 'cell': a.cell, 'target': target, 'text': text,
            'surface_normal': [float(v) for v in self.frame.rotation[:, 2]],
            'press_index': len(self.session.presses)}, ensure_ascii=False)))
        self.set_text(' | '.join([*messages, text]))

    def set_text(self, text):
        self.text_pub.publish(String(data=text))

    def finish(self):
        if self.saved or self.recorder is None:
            return
        self.saved = True
        r = self.recorder.finish(self.session, self.meta, self.truth)
        line = f"已保存：按压 {r['total_presses']} 次，移动 {r['moves']} 格，折返 {r['backtracks']} 次"
        if r['outcome'] == 'aborted':
            line += '（未完成，记为 aborted）'
        elif 'correct' in r:
            line += f"，核验{'正确' if r['correct'] else '错误'}，误通行 {len(r['false_pass'])} 格"
        if not self.context.ok():  # Ctrl+C 之后 ROS 已关闭，只能直接打印
            print(f'[explorer] {line}', flush=True)
            return
        self.get_logger().info(line)
        self.set_text(f'{self.session.advice_text()} | {line}')

    def on_reset(self, _, response):
        if self.session is None:
            response.success, response.message = False, '还没有板的位姿'
            return response
        self.finish()
        if self.use_vision and self.vision_cells:
            self.start, self.goal = self.vision_cells
        self.begin()
        response.success, response.message = True, str(self.recorder.dir)
        return response

    # ---------------- 输入 ----------------
    def on_board(self, msg):
        p, q = msg.pose.position, msg.pose.orientation
        if self.session is not None and self.session.presses:
            return  # 已开始按压：冻结标定，避免中途跳变；移动板之后调用 /explore/reset
        self.frame = BoardFrame.from_pose((p.x, p.y, p.z), (q.x, q.y, q.z, q.w))
        self.try_vision_start()

    def on_start_goal(self, msg):
        if len(msg.data) == 4:
            self.vision_cells = (tuple(msg.data[:2]), tuple(msg.data[2:]))
            self.try_vision_start()

    def try_vision_start(self):
        if self.session is None and self.frame is not None and self.vision_cells:
            self.start, self.goal = self.vision_cells
            if self.truth and (self.truth.start, self.truth.goal) != (self.start, self.goal):
                self.get_logger().warn('视觉识别的起终点与 truth_map 布局不符，核验结果不可信')
            self.begin()

    def on_wrench(self, msg):
        f = msg.wrench.force
        self.force, self.force_time = (f.x, f.y, f.z), time.monotonic()

    def on_pose(self, msg):
        now = time.monotonic()
        if self.session is None or self.frame is None or now - self.last_t < 1.0 / self.max_rate:
            return
        self.last_t = now
        p = msg.pose
        tip = (p.position.x, p.position.y, p.position.z)
        if self.probe_offset:
            q = (p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w)
            tip = tuple(BoardFrame.from_pose(tip, q).to_base((0, 0, self.probe_offset)))
        self.tip = tip
        if self.force is None or now - self.force_time > self.wrench_timeout:
            # 力数据中断：放弃当前按压，不用旧力判断软硬
            if self.session.detector.phase is not Phase.AIR:
                self.session.detector.reset()
                self.get_logger().warn('力数据中断，本次按压作废，请抬起后重按')
            elif not self.no_force_warned:
                self.no_force_warned = True
                self.get_logger().warn('没有收到 /teleop/ee_wrench，暂时不能判断软硬')
            return
        self.no_force_warned = False
        if self.session.finished:
            return
        x, y, h = (float(v) * 1e3 for v in self.frame.to_board(tip))
        fn = self.frame.normal_force(self.force)
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9 or now
        count = len(self.session.presses)
        messages = self.session.update(stamp, x, y, h, fn)
        self.recorder.track(stamp, x, y, h, fn)
        if not self.trail or sum((a - b) ** 2 for a, b in zip(self.trail[-1], tip)) > 1e-6:
            self.trail.append(tip)
        if len(self.session.presses) > count:
            rec = self.session.presses[-1]
            self.recorder.press(rec)
            k = rec.result.stiffness
            messages.append(f'刚度 {k:.2f} N/mm' if k is not None else
                            f'未拟合刚度，终点 {rec.result.end_force:.1f} N / {rec.result.end_depth:.1f} mm')
        if messages:
            if messages == ['测量完成，请抬起']:
                self.get_logger().info(messages[0])
                self.set_text(messages[0])
            else:
                self.announce(messages)
        if self.session.finished:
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
        s, arr = self.session, MarkerArray()
        q = self.frame.quat()
        stiffness = {r.cell: r.result.stiffness for r in s.presses if r.cell and r.result.stiffness}
        for (r, c), state in s.planner.cells.items():
            i = r * N + c
            m = self.marker('cells', i, Marker.CUBE, COLORS[state], (self.cell * 0.94, self.cell * 0.94, 0.004),
                            self.cell_point((r, c), -0.002), 0.9)
            o = m.pose.orientation
            o.x, o.y, o.z, o.w = (float(v) for v in q)
            arr.markers.append(m)
            label = 'S' if (r, c) == s.planner.start else 'G' if (r, c) == s.planner.goal else ''
            if stiffness.get((r, c)):
                label = f'{label}:{stiffness[(r, c)]:.1f}' if label else f'{stiffness[(r, c)]:.1f}'
            t = self.marker('labels', i, Marker.TEXT_VIEW_FACING, (0.05, 0.05, 0.05), (0, 0, self.cell * 0.3),
                            self.cell_point((r, c), 0.008))
            if label:
                t.text = label
            else:
                t.action = Marker.DELETE  # 空白文字会让 RViz 崩溃（顶点数为 0），没有标签就不画
            arr.markers.append(t)
        # 下一步箭头：从当前格指向建议格，按压为蓝色、移动为橙色
        a = s.advice
        arrow = self.marker('next', 0, Marker.ARROW, (0.1, 0.35, 0.95) if a.action is Action.PRESS else
                            (0.95, 0.55, 0.1), (self.cell * 0.12, self.cell * 0.28, self.cell * 0.25))
        if a.cell:
            arrow.points = [Point(x=v[0], y=v[1], z=v[2]) for v in
                            (self.cell_point(s.planner.position, 0.015), self.cell_point(a.cell, 0.015))]
        else:
            arrow.action = Marker.DELETE
        arr.markers.append(arrow)
        path = self.marker('path', 0, Marker.LINE_STRIP, (0.1, 0.3, 0.9), (self.cell * 0.15, 0, 0))
        if len(a.path) > 1:
            path.points = [Point(x=v[0], y=v[1], z=v[2]) for v in (self.cell_point(c, 0.012) for c in a.path)]
        else:
            path.action = Marker.DELETE
        arr.markers.append(path)
        if self.tip is not None:
            arr.markers.append(self.marker('probe', 0, Marker.SPHERE, (0.15, 0.15, 0.2), (0.012,) * 3, self.tip))
            fresh = self.force is not None and time.monotonic() - self.force_time < self.wrench_timeout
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
        where = f'>R{a.cell[0] + 1}C{a.cell[1] + 1}' if a.cell else ''
        hint = 'LIFT' if s.detector.phase is Phase.LIFT else a.action.value.upper() + where
        lines = (hint, f'presses={len(s.presses)}', f'moves={s.moves}', f'depth={s.detector.depth:.1f}mm')
        for i, line in enumerate(lines):
            size = self.cell * (0.45 if i == 0 else 0.32)
            text = self.marker('status', i, Marker.TEXT_VIEW_FACING, (0.05, 0.1, 0.3), (0, 0, size),
                               self.frame.to_base((self.cell * (N / 2 + 1.6), self.cell * (2.0 - 0.7 * i), 0.01)))
            text.text = line
            arr.markers.append(text)
        self.markers.publish(arr)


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
