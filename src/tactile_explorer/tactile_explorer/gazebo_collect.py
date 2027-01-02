"""在 Gazebo 里批量采集（实验 A）：计划、记录、续采和核查与 mock_game collect 完全相同，只是数据来自 ROS 话题。

  ros2 launch tactile_explorer explore_gazebo.launch.py collect_reps:=5 headless:=true rviz:=false dashboard:=false
  ros2 launch tactile_explorer explore_gazebo.launch.py collect_reps:=5 collect_resume:=<上一批的目录> …

只连仿真：状态包没有“模拟从端”标志时拒绝发送命令。
"""
import socket
import sys
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float64MultiArray

from .autopilot import Autopilot
from .collect import collect, make_plan, part_of, resume_plan
from .geometry import BoardFrame
from .mock_game import report
from .press import DATA_GAP, AssistState, PressParams, assist_mismatch
from .protocol import PressTelemetry, pack_command, parse_state
from .recorder import Recorder
from .scene import Scene


class GazeboLink(Node):
    """与 mock_game.Link 相同的 frames() 接口。"""

    def __init__(self):
        super().__init__('explorer')        # 与探索节点同名，使用 explorer_gazebo.yaml 里同一组参数

        def p(name, default):
            return self.declare_parameter(name, default).value
        self.frame = BoardFrame.from_yaw([float(v) for v in p('board_origin', [0.5, 0.0, 0.30])], float(p('board_yaw_deg', -90.0)))
        self.cell, self.offset = float(p('cell_size', 0.04)), float(p('probe_offset', 0.08))
        self.params = PressParams.from_dict({k: type(v)(p(f'press.{k}', v)) for k, v in PressParams().to_dict().items()})
        self.scene, self.conf = Scene.load(p('scene_file', '')), p('assist_conf', '')
        self.reps, self.resume = int(p('reps', 5)), p('resume', '')
        self.log_dir, self.seed = p('log_dir', 'logs/collect'), int(p('map_seed', 0))
        self.backend, self.map = p('backend', 'gazebo'), str(p('truth_map', '2'))
        self.pilot, self.queue, self.press = Autopilot(), [], None
        self.create_subscription(Float64MultiArray, '/teleop/press', self._on_press, qos_profile_sensor_data)
        self.create_subscription(PoseStamped, '/teleop/ee_pose', self._on_pose, qos_profile_sensor_data)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(('0.0.0.0', 50002))
        self.sock.setblocking(False)
        self.last = self.heard = 0.0

    def _on_press(self, msg):
        self.press = PressTelemetry.from_values(msg.data)

    def _on_pose(self, msg):
        now = time.monotonic()
        if self.press is None or now - self.last < 0.004:
            return
        self.last = self.heard = now
        q, o = msg.pose.position, msg.pose.orientation
        tip = BoardFrame.from_pose((q.x, q.y, q.z), (o.x, o.y, o.z, o.w)).to_base((0, 0, self.offset))
        x, y, h = (float(v) * 1e3 for v in self.frame.to_board(tip))
        self.queue.append((now, x, y, h, self.press.force, self.press))

    def _robot(self):
        """最近一个状态包里的末端位置。"""
        found = None
        while True:
            try:
                found = parse_state(self.sock.recv(512)) or found
            except BlockingIOError:
                break
        if found and not found[1]:
            raise RuntimeError('从端不是模拟器，拒绝工作')
        return found and found[0]

    def frames(self, goal_of):
        dt, tick, seq, pos = 0.002, time.monotonic(), 0, None
        self.heard = tick + 60                # 等 Gazebo 和控制器启动
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0)
            while self.queue:
                yield self.queue.pop(0)
            now = time.monotonic()
            if now - self.heard > 30:
                raise RuntimeError('30 秒没有收到 Gazebo 的数据')
            if now - self.heard > DATA_GAP:
                yield None
            if now < tick:
                continue
            tick = max(tick + dt, now - 0.05)
            pos, cell, target = self._robot() or pos, goal_of(), None
            if pos is not None and self.press is not None:
                goal = None if cell is None else [float(v) for v in self.frame.to_base(
                    ((cell[1] - 2) * self.cell, (2 - cell[0]) * self.cell, self.offset))]
                target = self.pilot.step(dt, pos, goal, self.press.state)
            seq += 1
            self.sock.sendto(pack_command(seq, target), ('127.0.0.1', 50001))
        raise RuntimeError('ROS 已关闭')


def run(link):
    wrong = assist_mismatch(link.conf, link.params)
    if wrong:
        raise ValueError(f'从端配置与采集程序不一致：{"；".join(wrong)}')
    scene, resume = link.scene, link.resume
    config = {'backend': link.backend, 'command': 'collect', 'operator': 'auto', 'map': link.map, 'seed': link.seed,
              'physics_sha': scene.physics_sha(), 'realistic': bool(scene.noise), 'reps': link.reps,
              'follower_args': sorted(Path(link.conf).read_text(encoding='utf-8').splitlines()),
              'resumed_from': Path(resume).resolve().name if resume else None,
              'part': part_of(resume) + 1 if resume else 0, 'cell_size': link.cell * 1e3, 'max_attempts': 3}
    slots = resume_plan(resume, config, link.params.to_dict()) if resume else make_plan(link.reps, link.seed)
    recorder = Recorder(Path(link.log_dir) / link.backend, 'collect')
    recorder.begin(config, scene.board, link.params, scene=scene)

    def say(text):
        print(text, flush=True)
    try:
        records = collect(scene.board, link.params, link, recorder, slots, link.cell * 1e3, 3, config['resumed_from'], say)
        report(scene.board, records, slots, say)
    finally:
        say(f'记录目录：{recorder.dir}；没有完成的计划位 {sum(not s.done_in for s in slots)} 个')


def main():
    rclpy.init()
    link = GazeboLink()
    try:
        run(link)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except (RuntimeError, ValueError) as e:
        print(f'✗ {e}', file=sys.stderr, flush=True)
        return 1
    finally:
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
