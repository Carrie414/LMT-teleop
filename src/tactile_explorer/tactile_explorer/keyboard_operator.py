"""Gazebo 键盘主端。按板坐标手动移动，接触后由从端逐级加载。"""
import json
import math
import socket
import time

import numpy as np

from .geometry import BoardFrame
from .planner import N
from .press import AssistState
from .protocol import PressTelemetry, pack_command, parse_state, STATUS_FORCE_VALID, STATUS_WATCHDOG
from .session import cell_at, fmt

DIRECTIONS = {'w': (0, 1), 's': (0, -1), 'a': (-1, 0), 'd': (1, 0)}
ALIASES = {'up': 'w', 'down': 's', 'left': 'a', 'right': 'd', 'shift_l': 'shift', 'shift_r': 'shift'}
PHASE = ('自由移动', '接近板面', '稳定接触', '逐级加载', '卸载中', '请抬起', '通信暂停', '传感器暂停')
TIMEOUT = 0.2   # 秒，超过时清除输入并重新等待手动接合


class KeyboardProbe:
    """位置均为板坐标系的探头尖端，单位 m。只有输出时才转换为法兰位置。"""

    def __init__(self, origin, yaw, offset, cell):
        self.frame = BoardFrame.from_yaw(origin, yaw)
        self.offset = offset
        self.cell = cell
        self.edge = (N - 1) * cell / 2
        self.keys = set()
        self.goal = None
        self.actual = None
        self.last = None
        self.message = '等待 Gazebo 状态'
        self.elapsed = 0
        self.paused = False

    def follow(self, view):
        """对局结束、暂停或重开时松开离合。返回现在能否接合。

        暂停要等从端回到自由移动才解除，所以暂停期间必须允许重新接合、抬起探头。
        """
        elapsed = view.get('info', {}).get('elapsed') or 0
        restarted, self.elapsed = elapsed < self.elapsed, elapsed
        began, self.paused = bool(view.get('paused')) and not self.paused, bool(view.get('paused'))
        if view.get('finished'):
            self.release('本局已结束')
            return False
        if restarted or began:
            self.release('新的一局' if restarted else '探索暂停')
        return True

    def release(self, message):
        self.keys.clear()
        self.goal = None
        self.message = message

    def step(self, now, position, state, focused):
        dt = 0 if self.last is None else now - self.last
        self.last = now
        if position is None or state is None or not np.isfinite(position).all():
            self.release('等待仿真位姿、力和按压状态')
            return None
        self.actual = self.frame.to_board(position)
        self.actual[2] -= self.offset
        if not focused or dt > TIMEOUT:
            self.release('点击此窗口，按 Enter 接合')
            return None
        if self.goal is None:
            if 'return' not in self.keys:
                self.message = '探索暂停 · 按 Enter 接合，再按 Q' if self.paused else '仿真已就绪 · 按 Enter 接合'
                return None
            self.keys.clear()
            self.goal = self.actual.copy()
        dt = min(dt, 0.03)
        g = self.goal
        fine = 'shift' in self.keys
        # 按压中冻结手柄的横向目标；从端接管加载，允许主动上抬退出。
        if state in (AssistState.HOLD_COMM, AssistState.HOLD_SENSOR):
            self.message = '等待控制器恢复'
        elif 'q' in self.keys:
            g[2] = min(max(0.10, g[2]), g[2] + dt * (0.012 if fine else 0.08))
            self.message = '抬起'
        elif state in (AssistState.SETTLE, AssistState.LOAD):
            self.message = '保持测量 · Q 提前退出'
        elif state in (AssistState.UNLOAD, AssistState.WAIT_HAND):
            self.message = '按住 Q 抬起，等待自由移动'
        elif 'e' in self.keys:
            if np.max(np.abs(self.actual[:2])) > self.edge + 0.005 or np.max(np.abs(g[:2])) > self.edge + 0.005:
                self.message = '先移到板内再下压'
            else:
                g[2] = max(-0.02, g[2] - dt * (0.005 if fine else 0.045))
                self.message = '下压'
        elif self.keys.intersection(DIRECTIONS):
            if min(g[2], self.actual[2]) < 0.008:
                self.message = '先按 Q 抬到 8 mm 以上再平移'
            else:
                direction = np.sum([DIRECTIONS[k] for k in DIRECTIONS if k in self.keys], axis=0)
                step = direction * (dt * (0.012 if fine else 0.065) / max(1, np.linalg.norm(direction)))
                # 初始位姿可能在板外，允许逐步进入，禁止一接合就跳到板边。
                g[:2] = np.clip(g[:2] + step, np.minimum(-self.edge, g[:2]), np.maximum(self.edge, g[:2]))
                self.message = '精调' if fine else '平移'
        else:
            self.message = '已接合 · 松键保持'
        return tuple(self.frame.to_base((g[0], g[1], g[2] + self.offset)))


class LocalLink:
    """只接收本机仿真桥接的反馈。未接合时发无目标包，松开离合。"""

    def __init__(self, sock):
        self.sock = sock
        sock.bind(('127.0.0.1', 50002))
        sock.connect(('127.0.0.1', 50001))
        sock.setblocking(False)
        self.seq = 0
        self.received = -math.inf
        self.position = None

    def read(self, now):
        for _ in range(256):
            try:
                data = self.sock.recv(512)
            except (BlockingIOError, ConnectionRefusedError):
                break
            packet = parse_state(data)
            if packet is None:
                continue
            position, simulated = packet
            if not simulated:
                raise RuntimeError('从端未声明仿真，键盘主端退出')
            flags = int.from_bytes(data[-4:], 'little')
            valid = flags & STATUS_FORCE_VALID and not flags & STATUS_WATCHDOG
            self.position = position if valid else None
            self.received = now
        return self.position if now - self.received < TIMEOUT else None

    def send(self, target):
        # leader_ip 在启动时显式指定，桥接会先发状态；握手前不发送任何包。
        if self.received == -math.inf:
            return
        self.seq = (self.seq + 1) & 0xFFFFFFFF
        try:
            self.sock.send(pack_command(self.seq, target, target is not None))
        except ConnectionRefusedError:  # 仿真桥接进程可能仍在启动
            self.position = None


def main():
    import tkinter as tk

    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from std_msgs.msg import Float64MultiArray, String

    rclpy.init()
    node = rclpy.create_node('keyboard_operator')
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    root = None
    try:
        try:
            link = LocalLink(sock)
        except OSError as exc:
            raise RuntimeError('无法独占本机 UDP 50002，请先退出其他主端') from exc
        panel = KeyboardProbe(node.declare_parameter('origin', [0.5, 0.0, 0.3]).value,
                              node.declare_parameter('yaw', -90.0).value,
                              node.declare_parameter('offset', 0.08).value,
                              node.declare_parameter('cell', 0.04).value)
        press, last_press, view, last_view = None, -math.inf, {}, -math.inf

        def on_press(msg):
            nonlocal press, last_press
            value = PressTelemetry.from_values(msg.data)
            if math.isfinite(value.force):
                press, last_press = value, time.monotonic()
            else:
                press = None

        def on_view(msg):
            nonlocal view, last_view
            view, last_view = json.loads(msg.data), time.monotonic()

        # 只取最新一帧，避免窗口卡顿后积压的测量被当成新数据。
        node.create_subscription(Float64MultiArray, '/teleop/press', on_press,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        node.create_subscription(String, '/explore/state', on_view, 1)
        try:
            root = tk.Tk()
        except tk.TclError as exc:
            raise RuntimeError('需要图形桌面，请从本机桌面终端启动键盘模式') from exc
        root.title('Gazebo · 键盘操控探头')
        root.configure(bg='#132737')
        root.resizable(False, False)
        canvas = tk.Canvas(root, width=368, height=514, bg='#132737', highlightthickness=0)
        canvas.pack()
        canvas.focus_set()
        focused = False
        releases = {}

        def label(y, text='', size=11, color='#e8f2f5'):
            return canvas.create_text(184, y, text=text, fill=color, font=('sans-serif', size))

        status = label(23, panel.message, 13, '#73ebcf')
        pose = label(52)
        for i in range(N):
            for j in range(N):
                x, y = 44 + 56 * j, 77 + 56 * i
                canvas.create_rectangle(x, y, x + 54, y + 54, fill='#264459', outline='')
                canvas.create_text(x + 5, y + 4, text=fmt((i, j)), anchor='nw', fill='#b2cad5')
        mark = canvas.create_oval(0, 0, 0, 0, fill='#64efd0', state='hidden')
        phase = label(378, color='#ffcd75')
        label(408, 'WASD / 方向键   平移     Shift   慢速')
        label(434, 'E   下压      Q   抬起      松键   保持')
        label(460, 'Enter   接合      空格   松离合      Esc   退出')
        hint = label(490, '点击此窗口后按 Enter', color='#9ebfce')

        def disengage(_event=None):
            panel.release('离合松开 · 按 Enter 接合')
            for job in releases.values():
                root.after_cancel(job)
            releases.clear()

        def focus(event):
            nonlocal focused
            focused = event.type == tk.EventType.FocusIn
            if not focused:
                disengage()

        def key(event):
            name = event.keysym.lower()
            name = ALIASES.get(name, name)
            if name in releases:
                root.after_cancel(releases.pop(name))
            if event.type == tk.EventType.KeyRelease:
                # Enter 是一次性请求，即使在下一次控制循环前松开也要处理。
                if name == 'return':
                    return
                # X11 自动重复会产生一对同时间戳的松开和按下事件。
                def up():
                    releases.pop(name, None)
                    panel.keys.discard(name)
                releases[name] = root.after_idle(up)
            elif name == 'escape':
                root.quit()
            elif name == 'space':
                disengage()
            elif name == 'return':
                if panel.goal is None:
                    panel.keys.add(name)
            elif panel.goal is not None and name in (*DIRECTIONS, 'q', 'e', 'shift'):
                panel.keys.add(name)

        for event in ('<KeyPress>', '<KeyRelease>'):
            root.bind(event, key)
        for event in ('<FocusIn>', '<FocusOut>'):
            canvas.bind(event, focus)
        canvas.bind('<Button-1>', lambda _: canvas.focus_set())
        root.protocol('WM_DELETE_WINDOW', root.quit)
        drawn = -math.inf

        def tick():
            nonlocal drawn
            if not rclpy.ok():
                root.quit()
                return
            try:
                for _ in range(4):
                    rclpy.spin_once(node, timeout_sec=0)
                now = time.monotonic()
                position = link.read(now)
                live = press is not None and now - last_press < TIMEOUT and now - last_view < 0.6
                target = None
                if panel.follow(view):
                    target = panel.step(now, position, press.state if live else None, focused)
                link.send(target)
            except Exception as exc:
                node.get_logger().error(str(exc))
                root.quit()
                return
            if now - drawn > 0.05:
                drawn = now
                canvas.itemconfigure(status, text=panel.message)
                if live and position is not None and panel.actual is not None:
                    x, y, h = panel.actual
                    cell = cell_at(x, y, panel.cell)
                    at = fmt(cell) if cell else '板外'
                    canvas.itemconfigure(pose, text=f'{at}    距板面 {h*1000:+.1f} mm    接触力 {press.force:.2f} N')
                    u, v = 183 + 56*x/panel.cell, 216 - 56*y/panel.cell
                    canvas.coords(mark, u-7, v-7, u+7, v+7)
                    canvas.itemconfigure(mark, state='normal' if cell else 'hidden')
                    canvas.itemconfigure(phase, text=PHASE[press.state])
                    choices = [o['name'] for o in view.get('options', [])]
                    if cell is None:
                        arrows = ('D →' if x < -panel.edge else 'A ←' if x > panel.edge else '',
                                  'W ↑' if y < -panel.edge else 'S ↓' if y > panel.edge else '')
                        note = '移向棋盘    ' + '    '.join(arrows)
                    else:
                        note = '推荐    ' + '    /    '.join(choices) if choices else '请查看对局窗口'
                    canvas.itemconfigure(hint, text=note)
                else:
                    canvas.itemconfigure(mark, state='hidden')
                    canvas.itemconfigure(pose, text='正在等待本机仿真反馈')
                    canvas.itemconfigure(phase, text='未接合')
                    canvas.itemconfigure(hint, text='等待位姿、接触力及游戏状态')
            root.after(8, tick)

        tick()
        root.mainloop()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if root is not None:
            root.destroy()
        sock.close()
        node.destroy_node()
        rclpy.try_shutdown()
