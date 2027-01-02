"""标定节点：真机或仿真上由操作者逐格按压，按实际坐标登记样本。逻辑在 calib_session.py。

  ros2 launch tactile_explorer calibrate.launch.py board_id:=LMT-B01 map:=2
  ros2 service call /calibration/steel std_srvs/srv/SetBool "{data: true}"     # 开始按厚钢块；按完设回 false

订阅 /teleop/ee_pose、/teleop/press；发布 /calibration/state（标定页面用，含真值，不要在正式局打开）。
只接收监视数据，不控制机械臂。
"""
import json
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import Float64MultiArray, String
from std_srvs.srv import SetBool

from .calib_session import CalibrationSession
from .geometry import BoardFrame
from .maps import make_board
from .press import DATA_GAP, PressParams
from .protocol import PressTelemetry
from .recorder import Recorder
from .scene import Scene


class CalibrationNode(Node):
    def __init__(self):
        super().__init__('calibration')

        def p(name, default):
            return self.declare_parameter(name, default).value
        self.frame = BoardFrame.from_yaw([float(v) for v in p('board_origin', [0.5, 0.0, 0.40])],
                                         float(p('board_yaw_deg', -90.0)))
        self.probe_offset, cell = float(p('probe_offset', 0.0)), float(p('cell_size', 0.04))
        params = PressParams.from_dict({k: type(v)(p(f'press.{k}', v)) for k, v in PressParams().to_dict().items()})
        scene_file = p('scene_file', '')
        truth_map, turns = str(p('truth_map', '2')), int(p('quarter_turns', 0))
        board = Scene.load(scene_file).board if scene_file else make_board(truth_map, quarter_turns=turns)
        recorder = Recorder(p('log_dir', 'logs/calib'), p('board_id', ''))
        self.session = CalibrationSession(board, params, recorder, cell * 1e3, p('board_id', ''), p('purpose', 'fit'),
                                          p('backend', 'unknown'))
        self.press = self.press_time = None
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state = self.create_publisher(String, '/calibration/state', latched)
        self.create_subscription(Float64MultiArray, '/teleop/press', self.on_press, qos_profile_sensor_data)
        self.create_subscription(PoseStamped, '/teleop/ee_pose', self.on_pose, qos_profile_sensor_data)
        self.create_service(SetBool, '/calibration/steel', self.on_steel)
        self.get_logger().info(f'标定记录目录 {recorder.dir}')
        self.publish()

    def publish(self):
        self.state.publish(String(data=json.dumps(self.session.view(), ensure_ascii=False)))

    def on_press(self, msg):
        self.press, self.press_time = PressTelemetry.from_values(msg.data), time.monotonic()

    def on_steel(self, request, response):
        self.session.steel = bool(request.data)
        response.success, response.message = True, '现在按厚钢块' if request.data else '现在按实验板'
        self.publish()
        return response

    def on_pose(self, msg):
        now = time.monotonic()
        if self.press is None or now - self.press_time > DATA_GAP:
            self.session.gap()
            return
        q, o = msg.pose.position, msg.pose.orientation
        tip = (q.x, q.y, q.z)
        if self.probe_offset:
            tip = BoardFrame.from_pose(tip, (o.x, o.y, o.z, o.w)).to_base((0, 0, self.probe_offset))
        x, y, h = (float(v) * 1e3 for v in self.frame.to_board(tip))
        before = self.session.count
        for line in self.session.update(now, x, y, h, self.press.force, self.press):
            self.get_logger().info(line)
        if self.session.count != before:
            self.publish()


def main():
    rclpy.init()
    node = None
    try:
        node = CalibrationNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.session.recorder.close()
            print(f'[calibration] 已保存 {node.session.recorder.dir}', flush=True)
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
