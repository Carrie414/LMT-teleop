"""视觉定位节点：相机图像 -> /board/pose（基座系）和 /board/start_goal。

板静止时对多帧取平均后发布一次并保持；板移动后调用 /board/relocate 重新定位。
手眼标定：/board/add_point 服务记录“当前末端位置 ↔ 相机看到的角标记中心”，见 README。
"""
from pathlib import Path

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Int32MultiArray
from std_srvs.srv import Trigger

from .geometry import fit_rigid, matrix_to_quat
from .vision import BoardLocator, MarkerLayout

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
CHANNELS = {'mono8': 1, 'bgr8': 3, 'rgb8': 3, 'bgra8': 4, 'rgba8': 4}


def image_to_array(msg):
    """常见 8 位编码 -> numpy（不依赖 cv_bridge）。ArUco 只看灰度，通道顺序不影响检测。"""
    if msg.encoding not in CHANNELS:
        raise ValueError(f'不支持的图像编码 {msg.encoding}，请用 {sorted(CHANNELS)}')
    ch = CHANNELS[msg.encoding]
    data = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * ch]
    img = data.reshape(msg.height, msg.width, ch)
    return img[:, :, 0].copy() if ch == 1 else img[:, :, :3].mean(2).astype(np.uint8)


class VisionNode(Node):
    def __init__(self):
        super().__init__('board_vision')
        p = self.declare_parameter
        self.layout = MarkerLayout(
            corner_ids=tuple(p('corner_ids', [10, 11, 12, 13]).value), start_id=p('start_id', 0).value,
            goal_id=p('goal_id', 1).value, marker_size=float(p('marker_size', 0.03).value),
            marker_span=tuple(float(v) for v in p('marker_span', [0.26, 0.26]).value),
            cell_size=float(p('cell_size', 0.04).value))
        self.dictionary = p('dictionary', 'DICT_4X4_50').value
        self.frames_needed = int(p('frames', 20).value)
        self.max_rms = float(p('max_rms_px', 1.5).value)
        self.base_frame = p('base_frame', 'base').value
        self.extrinsics_file = Path(p('extrinsics_file', 'camera_to_base.yaml').value).expanduser()
        self.surface_offset = float(p('surface_offset', 0.0).value)  # 板面比标记平面高多少 (m)
        self.extrinsics = self.load_extrinsics()
        self.locator, self.samples, self.done = None, [], False
        self.latest, self.ee = None, None
        self.points = []
        self.pose_pub = self.create_publisher(PoseStamped, '/board/pose', LATCHED)
        self.cells_pub = self.create_publisher(Int32MultiArray, '/board/start_goal', LATCHED)
        self.create_subscription(CameraInfo, p('camera_info_topic', '/camera_info').value, self.on_info,
                                 qos_profile_sensor_data)
        self.create_subscription(Image, p('image_topic', '/image_raw').value, self.on_image,
                                 qos_profile_sensor_data)
        self.create_subscription(PoseStamped, '/teleop/ee_pose', self.on_ee, qos_profile_sensor_data)
        self.create_service(Trigger, '/board/relocate', self.on_relocate)
        self.create_service(Trigger, '/board/add_point', self.on_add_point)

    def load_extrinsics(self):
        if not self.extrinsics_file.exists():
            self.get_logger().warn(f'没有外参文件 {self.extrinsics_file}：先做手眼标定（/board/add_point）')
            return None
        d = yaml.safe_load(self.extrinsics_file.read_text(encoding='utf-8'))
        return np.array(d['rotation'], float).reshape(3, 3), np.array(d['translation'], float)

    def on_info(self, msg):
        if self.locator is None:
            try:
                self.locator = BoardLocator(self.layout, msg.k, msg.d, self.dictionary)
            except ValueError as e:
                self.get_logger().error(str(e), throttle_duration_sec=5.0)

    def on_ee(self, msg):
        self.ee = (msg.pose.position.x, msg.pose.position.y, msg.pose.position.z)

    def on_image(self, msg):
        if self.locator is None:
            return
        found = self.locator.locate(image_to_array(msg))
        if found is None or found['rms_px'] > self.max_rms:
            return
        self.latest = found
        if self.done or self.extrinsics is None or found['start'] is None or found['goal'] is None:
            return
        self.samples.append(found)
        if len(self.samples) >= self.frames_needed:
            self.publish_result()

    def publish_result(self):
        samples, self.samples = self.samples, []
        cells = {(s['start'], s['goal']) for s in samples}
        if len(cells) != 1 or samples[0]['start'] == samples[0]['goal']:
            self.get_logger().warn(f'起终点识别不一致：{cells}，继续识别')
            return
        trans = np.array([s['translation'] for s in samples])
        spread = float(np.max(np.std(trans, axis=0)))
        if spread > 0.003:
            self.get_logger().warn(f'位置抖动 {spread * 1e3:.1f} mm，板可能在动，继续识别')
            return
        u, _, vt = np.linalg.svd(np.mean([s['rotation'] for s in samples], axis=0))
        rot = u @ np.diag([1, 1, np.linalg.det(u @ vt)]) @ vt
        rb, tb = self.extrinsics
        r = rb @ rot
        t = rb @ np.mean(trans, axis=0) + tb + r[:, 2] * self.surface_offset
        q = matrix_to_quat(r)
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.base_frame
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = (float(v) for v in t)
        o = msg.pose.orientation
        o.x, o.y, o.z, o.w = (float(v) for v in q)
        (start, goal), = cells
        self.pose_pub.publish(msg)
        self.cells_pub.publish(Int32MultiArray(data=[*start, *goal]))
        self.done = True
        self.get_logger().info(f'板中心 ({t[0]:.3f}, {t[1]:.3f}, {t[2]:.3f}) m，起点 {start}，终点 {goal}')

    def on_relocate(self, _, res):
        self.samples, self.done = [], False
        res.success, res.message = True, '重新定位中'
        return res

    def on_add_point(self, _, res):
        """第 n 次调用时，探头尖端应对准第 n 个角标记的中心（顺序同 corner_ids）。"""
        if self.latest is None or self.ee is None:
            res.success, res.message = False, '没有看到板，或没有收到末端位姿'
            return res
        marker = self.layout.corner_ids[len(self.points)]
        center = self.layout.corner_centers()[marker]
        cam = self.latest['rotation'] @ center + self.latest['translation']
        self.points.append((cam, self.ee))
        if len(self.points) < 4:
            res.success = True
            res.message = f'已记录标记 {marker}，下一个：{self.layout.corner_ids[len(self.points)]}'
            return res
        r, t, rms = fit_rigid(*zip(*self.points))
        self.points = []
        limit = self.layout.cell_size / 4  # 方案：格心误差目标小于格宽的 1/4
        res.message = f'均方根误差 {rms * 1e3:.1f} mm（上限 {limit * 1e3:.1f} mm）'
        res.success = rms <= limit
        if res.success:
            self.extrinsics_file.write_text(yaml.safe_dump(
                {'rotation': r.flatten().tolist(), 'translation': t.tolist(), 'rms_m': rms}), encoding='utf-8')
            self.extrinsics, self.done, self.samples = (r, t), False, []
            res.message += f'，已写入 {self.extrinsics_file}'
        else:
            res.message += '，误差过大，没有保存，请重新标定'
        return res


def main():
    rclpy.init()
    try:
        rclpy.spin(VisionNode())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
