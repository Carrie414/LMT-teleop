"""自动操作者：代替“人 + Falcon + Leader”，按 /explore/advice 的建议移动和按压。

直接用 UDP 协议给从端发命令包，用来在没有 Falcon 时自动跑完一次探索，验证整条链路。
只允许连模拟从端：收到的状态包没有 kStatusSimulated 标志时立即退出，不会驱动真机。
"""
import json
import socket
import struct
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

MAGIC, VERSION = 0x4C4D5431, 1
HEADER = '<IHBBIQIQI'                  # 36 字节，对应 protocol.hpp 的 PacketHeader
COMMAND, STATE = HEADER + 'BBH10d', HEADER + '13dI'
STATUS_SIMULATED = 1 << 5
assert struct.calcsize(COMMAND) == 120 and struct.calcsize(STATE) == 144


class AutoOperator(Node):
    def __init__(self):
        super().__init__('auto_operator')
        self.target_ip = self.declare_parameter('follower_ip', '127.0.0.1').value
        self.speed = float(self.declare_parameter('speed', 0.08).value)            # 水平移动 (m/s)
        self.press_speed = float(self.declare_parameter('press_speed', 0.02).value)
        self.hover = float(self.declare_parameter('hover', 0.02).value)
        self.advice, self.lift = None, False
        self.simulated = None
        self.pos = None
        qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/explore/advice', self.on_advice, qos)
        self.create_subscription(String, '/explore/text', self.on_text, qos)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(('0.0.0.0', 50002))
        self.sock.settimeout(0.5)
        self.done = threading.Event()
        threading.Thread(target=self.receive, daemon=True).start()
        threading.Thread(target=self.run, daemon=True).start()

    def on_advice(self, msg):
        self.advice, self.lift = json.loads(msg.data), False

    def on_text(self, msg):
        if msg.data.startswith('测量完成'):
            self.lift = True

    def receive(self):
        while rclpy.ok():
            try:
                data, _ = self.sock.recvfrom(512)
            except socket.timeout:
                continue
            if len(data) != struct.calcsize(STATE):
                continue
            f = struct.unpack(STATE, data)
            if f[0] == MAGIC and f[1] == VERSION and f[2] == 2:
                self.simulated = bool(f[-1] & STATUS_SIMULATED)
                self.pos = f[9:12]

    def run(self):
        seq, target, dt = 0, None, 0.002
        press_z = 0.0
        tick = time.monotonic()
        while rclpy.ok() and not self.done.is_set():
            if self.simulated is False:
                self.get_logger().error('从端不是模拟器，自动操作者拒绝工作')
                break
            if target is None and self.pos is not None:
                target = list(self.pos)
            a = self.advice
            if target is not None and a is not None:
                if a['target'] is None:
                    self.get_logger().info('探索结束')
                    break
                gx, gy, surface = a['target']
                dx, dy = gx - target[0], gy - target[1]
                dist = (dx * dx + dy * dy) ** 0.5
                up = surface + self.hover
                if dist > 5e-4 or self.lift:
                    press_z = up
                    if target[2] < up - 1e-3 or self.lift:   # 先抬起，再平移
                        target[2] = min(up, target[2] + 0.1 * dt)
                        if target[2] >= up - 1e-6:
                            self.lift = False if a['action'] == 'move' else self.lift
                    elif target[2] > up + 1e-3:
                        target[2] -= 0.1 * dt
                    if target[2] >= up - 1e-3 and dist > 5e-4:
                        s = min(1.0, self.speed * dt / dist)
                        target[0] += dx * s
                        target[1] += dy * s
                elif a['action'] == 'press':
                    press_z = max(press_z - self.press_speed * dt, surface - 0.05)
                    target[2] = min(target[2], press_z)
            seq += 1
            t = target or [0.0, 0.0, 0.0]
            self.sock.sendto(struct.pack(COMMAND, MAGIC, VERSION, 1, 0, seq, time.time_ns(), 0, 0, 0, 1, 1,
                                         0 if target else 1, *t, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
                             (self.target_ip, 50001))
            tick += dt
            time.sleep(max(0.0, tick - time.monotonic()))
        self.done.set()


def main():
    rclpy.init()
    node = AutoOperator()
    try:
        while rclpy.ok() and not node.done.is_set():
            rclpy.spin_once(node, timeout_sec=0.05)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    rclpy.try_shutdown()
