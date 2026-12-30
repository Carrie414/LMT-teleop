"""没有安装 ROS 时，用替身模块检查探索节点的流程和显示代码。装了 ROS 2 的机器上跳过，直接运行 launch 验证。"""
import importlib.util
import json
import sys
import types
from collections import defaultdict

import pytest
from helpers import FakePress

if importlib.util.find_spec('rclpy') is not None:
    pytest.skip('已安装 ROS 2', allow_module_level=True)


class Msg:
    """任意字段、可嵌套的消息替身。"""

    def __init__(self, **kw):
        self.__dict__.update(kw)

    def __getattr__(self, name):
        if name.startswith('__'):
            raise AttributeError(name)
        value = [] if name in ('markers', 'points', 'data') else Msg()
        self.__dict__[name] = value
        return value


class FakeNode:
    overrides = {}

    def __init__(self, name):
        self.published = defaultdict(list)
        self.context = types.SimpleNamespace(ok=lambda: True)
        self.lines = []

    def declare_parameter(self, name, default):
        return types.SimpleNamespace(value=self.overrides.get(name, default))

    def create_publisher(self, _type, topic, _qos):
        return types.SimpleNamespace(publish=self.published[topic].append)

    def create_subscription(self, *a):
        pass

    create_service = create_timer = create_subscription

    def get_logger(self):
        return types.SimpleNamespace(info=self.lines.append, warn=self.lines.append, error=self.lines.append)


@pytest.fixture
def node_module(monkeypatch):
    def module(name, **attrs):
        m = types.ModuleType(name)
        m.__dict__.update(attrs)
        monkeypatch.setitem(sys.modules, name, m)
        return m

    marker = type('Marker', (Msg,), dict(CUBE=1, CYLINDER=3, SPHERE=2, ARROW=0, LINE_STRIP=4, TEXT_VIEW_FACING=9,
                                         ADD=0, DELETE=2))
    module('rclpy')
    module('rclpy.node', Node=FakeNode)
    module('rclpy.qos', DurabilityPolicy=types.SimpleNamespace(TRANSIENT_LOCAL=1), QoSProfile=lambda **k: k,
           qos_profile_sensor_data=None)
    for package, names in (('geometry_msgs', 'Point PoseStamped WrenchStamped'),
                           ('std_msgs', 'ColorRGBA Float64MultiArray Int32MultiArray String')):
        module(package)
        module(package + '.msg', **{n: type(n, (Msg,), {}) for n in names.split()})
    module('std_srvs')
    module('std_srvs.srv', Trigger=Msg)
    module('visualization_msgs')
    module('visualization_msgs.msg', Marker=marker, MarkerArray=type('MarkerArray', (Msg,), {}))
    monkeypatch.delitem(sys.modules, 'tactile_explorer.explorer_node', raising=False)
    import tactile_explorer.explorer_node as m
    yield m
    sys.modules.pop('tactile_explorer.explorer_node', None)


def make_node(node_module, tmp_path, monkeypatch, **extra):
    monkeypatch.setattr(FakeNode, 'overrides', {
        'truth_map': 'random', 'map_seed': 3, 'n_soft': 8, 'simulated': True, 'log_dir': str(tmp_path),
        'max_rate_hz': 1e9, 'times.car': 0.1, **extra})
    node = node_module.ExplorerNode()
    fake, clock = FakePress(), [100.0]
    monkeypatch.setattr(node_module.time, 'monotonic', lambda: clock[0])

    def feed(frames):
        for t, x, y, h, f, p in frames:
            clock[0] = 100.0 + t
            n = list(p.levels) + [(0.0, 0.0)] * (5 - len(p.levels))
            node.on_wrench(Msg(wrench=Msg(force=Msg(x=0.0, y=0.0, z=f))))
            node.on_press(Msg(data=[p.press_id, p.done_id, p.state, p.stop, len(p.levels), p.bounces, p.target, p.force,
                                    p.depth, p.peak, p.end_force, p.end_depth, *(a for a, _ in n), *(b for _, b in n)]))
            px, py, pz = node.frame.to_base((x / 1e3, y / 1e3, h / 1e3))
            node.on_pose(Msg(pose=Msg(position=Msg(x=px, y=py, z=pz), orientation=Msg(x=0., y=0., z=0., w=1.)),
                             header=Msg(stamp=Msg(sec=int(clock[0]), nanosec=int(clock[0] % 1 * 1e9)))))
            node.draw()

    return node, fake, clock, feed


def test_full_game_through_node(node_module, tmp_path, monkeypatch):
    node, fake, _, feed = make_node(node_module, tmp_path, monkeypatch)
    s = node.session
    while s.target:
        advice = json.loads(node.published['/explore/advice'][-1].data)
        assert advice['action'] == 'press' and tuple(advice['cell']) == s.target and len(advice['options']) <= 3
        feed(fake.press(*s.cell_center(s.target), 0.4 if node.truth.is_soft(s.target) else 30.0))
    feed(fake.idle(3))
    assert s.outcome.value == 'done'
    assert json.loads(node.published['/explore/advice'][-1].data)['action'] == 'finished'
    assert any('总分' in line for line in node.lines)
    result = json.loads(next(tmp_path.glob('*/result.json')).read_text(encoding='utf-8'))
    assert result['correct'] and result['score']['total'] > 0
    texts = [m.text for m in node.published['/explore/markers'][-1].markers if m.ns == 'labels' and m.action == 0]
    assert any('>15' in t for t in texts)
    assert node.on_reset(None, Msg()).success and node.session is not s


@pytest.mark.parametrize('source', ['assist', 'stream'])
def test_robot_stop_and_lost_data(node_module, tmp_path, monkeypatch, source):
    node, fake, clock, feed = make_node(node_module, tmp_path, monkeypatch, press_source=source)
    feed(fake.idle(0.1))
    clock[0] += 2.0                       # 从端数据中断：暂停；恢复后同一局继续
    node.draw()
    assert '数据中断' in node.published['/explore/text'][-1].data and not node.session.finished
    fake.t += 2.0
    feed(fake.idle(0.1))
    assert '请按压' in node.published['/explore/text'][-1].data

    if source == 'assist':                # 位姿还在、按压状态断了：同样算数据中断
        stamp = clock[0]
        for i in range(30):
            clock[0] = stamp + i * 0.05
            node.on_pose(Msg(pose=Msg(position=Msg(x=.5, y=0., z=.45), orientation=Msg(x=0., y=0., z=0., w=1.)),
                             header=Msg(stamp=Msg(sec=1, nanosec=0))))
            node.draw()
        assert '数据中断' in node.published['/explore/text'][-1].data
        clock[0] = stamp

    s = node.session
    node.on_press(Msg(data=[0, 0, 0, 14] + [0] * 18))      # 急停通知，之后不再有位姿
    assert s.outcome.value == 'fault' and node.saved
    assert json.loads(node.published['/explore/advice'][-1].data)['action'] == 'finished'
    r = node.on_reset(None, Msg())
    assert not r.success and '重新启动从端' in r.message and node.session is s
    clock[0] += 5.0                       # 从端重启，位姿恢复
    node.on_pose(Msg(pose=Msg(position=Msg(x=.5, y=0., z=.45), orientation=Msg(x=0., y=0., z=0., w=1.)),
                     header=Msg(stamp=Msg(sec=1, nanosec=0))))
    assert node.on_reset(None, Msg()).success and node.session is not s


def test_time_limit_counts_while_data_is_lost(node_module, tmp_path, monkeypatch):
    node, fake, clock, feed = make_node(node_module, tmp_path, monkeypatch, time_limit=10.0)
    feed(fake.idle(0.1))
    clock[0] += 2.0
    node.draw()
    assert not node.session.finished
    clock[0] += 10.0
    node.draw()
    assert node.session.outcome.value == 'timeout' and node.saved
