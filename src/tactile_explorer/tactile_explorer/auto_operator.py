"""自动操作者节点：代替“人 + Falcon + Leader”，按 /explore/advice 的建议移动和按压。

直接用 UDP 协议给从端发命令包，用来在没有 Falcon 时自动跑完一局，验证整条链路。
只允许连模拟从端：收到的状态包没有 kStatusSimulated 标志时立即退出，不会驱动真机。
Gazebo 的状态包由桥接节点发出，启动文件在仿真里把桥接节点的 simulated 参数设为 true。
"""
import json
import socket
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import Float64MultiArray, String

from .autopilot import Autopilot
from .press import AssistState
from .protocol import PressTelemetry, pack_command, parse_state


class AutoOperator(Node):
    def __init__(self):
        super().__init__('auto_operator')
        self.target_ip = self.declare_parameter('follower_ip', '127.0.0.1').value
        self.pilot = Autopilot(speed=float(self.declare_parameter('speed', 0.08).value),
                               press_speed=float(self.declare_parameter('press_speed', 0.05).value),
                               hover=float(self.declare_parameter('hover', 0.02).value))
        self.probe_offset = float(self.declare_parameter('probe_offset', 0.0).value)   # 末端到探头尖端 (m)，探头竖直向下
        self.advice, self.state = None, AssistState.FREE
        self.simulated = self.pos = None
        latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/explore/advice', self.on_advice, latched)
        self.create_subscription(Float64MultiArray, '/teleop/press', self.on_press, qos_profile_sensor_data)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(('0.0.0.0', 50002))
        self.sock.settimeout(0.5)
        self.done = threading.Event()
        threading.Thread(target=self.receive, daemon=True).start()
        threading.Thread(target=self.run, daemon=True).start()

    def on_advice(self, msg):
        self.advice = json.loads(msg.data)

    def on_press(self, msg):
        self.state = PressTelemetry.from_values(msg.data).state

    def receive(self):
        while rclpy.ok():
            try:
                parsed = parse_state(self.sock.recvfrom(512)[0])
            except socket.timeout:
                continue
            if parsed:
                self.pos, self.simulated = parsed

    def run(self):
        seq, dt, tick = 0, 0.002, time.monotonic()
        while rclpy.ok() and not self.done.is_set():
            if self.simulated is False:
                self.get_logger().error('从端不是模拟器，自动操作者拒绝工作')
                break
            advice, target = self.advice, None
            if advice is not None and advice['action'] == 'finished':
                self.get_logger().info('探索结束')
                break
            if self.pos is not None:
                goal = advice['target'] if advice else None
                if goal:
                    goal = [goal[0], goal[1], goal[2] + self.probe_offset]
                target = self.pilot.step(dt, self.pos, goal, self.state)
            seq += 1
            self.sock.sendto(pack_command(seq, target), (self.target_ip, 50001))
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
