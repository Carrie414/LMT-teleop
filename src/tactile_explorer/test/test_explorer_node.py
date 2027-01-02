"""用替身模块检查探索节点的流程和显示代码，不需要 ROS；装了 ROS 2 时同样运行（替身只在测试期间生效）。"""
import json
import sys
import types
from collections import defaultdict

import pytest
from helpers import FakePress, true_k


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
                                         ADD=0, DELETE=2, DELETEALL=3, LINE_LIST=5,
                                         CUBE_LIST=6, SPHERE_LIST=7, TRIANGLE_LIST=11))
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


def wait(node, clock, seconds):
    """时间过去，只有定时器在运行。"""
    for _ in range(round(seconds / 0.05)):
        clock[0] += 0.05
        node.watch()
    node.draw()


def pose(x=.5, y=0., z=.45):
    # 消息自带的时间戳故意乱写：节点不能用它计时
    return Msg(pose=Msg(position=Msg(x=x, y=y, z=z), orientation=Msg(x=0., y=0., z=0., w=1.)),
               header=Msg(stamp=Msg(sec=7, nanosec=0)))


def wrench(z):
    return Msg(wrench=Msg(force=Msg(x=0.0, y=0.0, z=z)))


def visible(node):
    """按 RViz 的规则累计全部标记消息，返回现在还看得到的 {(ns, id)}。"""
    shown = {}
    for msg in node.published['/explore/markers']:
        for m in msg.markers:
            if m.action == 3:
                shown.clear()
            elif m.action == 2:
                shown.pop((m.ns, m.id), None)
            else:
                shown[(m.ns, m.id)] = m
    return shown


def test_keyboard_clock_waits_for_engagement(node_module, tmp_path, monkeypatch):
    node, fake, clock, feed = make_node(node_module, tmp_path, monkeypatch, wait_for_engage=True)
    node.on_operator(Msg(data=[1, 0, 0]))
    feed(fake.idle(0.1))
    node.draw()
    assert node.session.t_start is None and node.published['/explore/state']
    node.on_operator(Msg(data=[2, 1, 0]))
    feed(fake.idle(0.1))
    start = node.session.t_start
    assert start is not None
    node.on_operator(Msg(data=[3, 0, 0]))
    feed(fake.idle(0.1))
    assert node.session.t_start == start


def test_reset_while_engaged_needs_a_new_engagement(node_module, tmp_path, monkeypatch):
    node, fake, clock, feed = make_node(node_module, tmp_path, monkeypatch, wait_for_engage=True)
    node.on_operator(Msg(data=[1, 0, 0]))
    node.on_operator(Msg(data=[2, 1, 0]))
    feed(fake.idle(0.1))
    assert node.session.t_start is not None
    assert node.on_reset(None, Msg()).success
    node.on_operator(Msg(data=[3, 1, 0]))         # 还是重开前的那次接合
    feed(fake.idle(0.1))
    assert node.session.t_start is None
    node.on_operator(Msg(data=[4, 0, 0]))
    node.on_operator(Msg(data=[5, 1, 0]))
    feed(fake.idle(0.1))
    assert node.session.t_start is not None


def test_full_game_through_node(node_module, tmp_path, monkeypatch):
    node, fake, _, feed = make_node(node_module, tmp_path, monkeypatch)
    s = node.session
    while s.target:
        advice = json.loads(node.published['/explore/advice'][-1].data)
        assert advice['action'] == 'press' and tuple(advice['cell']) == s.target and len(advice['options']) <= 3
        feed(fake.press(*s.cell_center(s.target), {'H': 30.0}.get(node.truth.material(s.target), true_k(node.truth, s.target))))
    feed(fake.idle(3))
    assert s.outcome.value == 'done'
    assert json.loads(node.published['/explore/advice'][-1].data)['action'] == 'finished'
    assert any('得分' in line for line in node.lines)
    result = json.loads(next(tmp_path.glob('*/result.json')).read_text(encoding='utf-8'))
    assert result['correct'] and 0 < result['score'] <= 100
    texts = [m.text for m in node.published['/explore/markers'][-1].markers if m.ns == 'labels' and m.action == 0]
    assert '>=15' in texts
    state = json.loads(node.published['/explore/state'][-1].data)
    assert state['final']['score'] == result['score'] and state['final']['truth'] == list(node.truth.materials)
    assert node.on_reset(None, Msg()).success and node.session is not s


@pytest.mark.parametrize('source', ['assist', 'stream'])
def test_robot_stop_and_lost_data(node_module, tmp_path, monkeypatch, source):
    node, fake, clock, feed = make_node(node_module, tmp_path, monkeypatch, press_source=source)
    feed(fake.idle(0.1))
    wait(node, clock, 2.0)                # 从端数据中断：暂停；恢复后同一局继续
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
            node.watch()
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
    wait(node, clock, 2.0)
    assert not node.session.finished
    wait(node, clock, 10.0)
    assert node.session.outcome.value == 'timeout' and node.saved


def test_force_topic_alone_goes_silent(node_module, tmp_path, monkeypatch):
    """清单里的例子：stream 模式，位姿一直有，力断了。5 s 上限到了就必须超时，期间小车不动。"""
    node, fake, clock, feed = make_node(node_module, tmp_path, monkeypatch, press_source='stream', time_limit=5.0,
                                         **{'times.car': 1.0})
    s = node.session
    s.planner.cells[(0, 1)] = node_module.RoutePlanner((0, 0), (4, 4)).cells[(0, 0)]     # B1 已确认，小车本来要走
    s._refresh()
    feed(list(fake.idle(0.02)))
    car, start = s.car, clock[0]
    while clock[0] - start < 7.59 and not s.finished:
        clock[0] += 0.02
        node.on_pose(pose())
        node.watch()
        if clock[0] - start > 2 and not s.finished:
            assert node.silent and '力' in node.published['/explore/text'][-1].data and s.car == car
    assert s.outcome.value == 'timeout' and s.seconds == pytest.approx(5.0, abs=0.05) and s.car == car and node.saved


def test_force_loss_during_a_stream_press_discards_it(node_module, tmp_path, monkeypatch):
    node, fake, clock, feed = make_node(node_module, tmp_path, monkeypatch, press_source='stream')
    top = node.frame.to_base((0, 0, 0))[2]

    def step(height, force):
        clock[0] += 0.01
        if force is not None:
            node.on_wrench(wrench(force))
        node.on_pose(pose(z=top + height / 1e3))
        node.watch()
    for i in range(10):
        step(-0.05 * i, 1 + 0.2 * i)
    assert node.session.detector.phase.value == 'loading'
    for i in range(30):
        step(-0.5, None)                             # 力断了，手还压着
    assert node.session.detector.phase.value == 'air' and any('作废' in v for v in node.lines)
    for i in range(20):
        step(-0.5 - 0.02 * i, 3 + 0.2 * i)           # 恢复时仍压着：不能从半途接着算
    step(5, 0.0)
    assert node.session.presses == []
    for i in range(25):
        step(-0.025 * i, 1 + 0.2 * i)                # 抬起后重新按，正常
    step(5, 0.0)
    assert len(node.session.presses) == 1 and node.session.presses[0].result.verdict.name == 'HARD'


def test_each_source_has_its_own_timestamp(node_module, tmp_path, monkeypatch):
    node, fake, clock, feed = make_node(node_module, tmp_path, monkeypatch)
    assert node.missing(clock[0]) == ['位姿', '按压状态']
    feed(fake.idle(0.05))
    assert node.missing(clock[0]) == []
    clock[0] += 1
    node.on_pose(pose())
    assert node.missing(clock[0]) == ['按压状态']      # 只有位姿恢复，不算恢复
    node.on_wrench(wrench(0.0))
    assert node.missing(clock[0]) == ['按压状态']


def test_node_records_every_lost_press(node_module, tmp_path, monkeypatch):
    node, fake, clock, feed = make_node(node_module, tmp_path, monkeypatch)
    feed(fake.idle(0.05))
    for _ in range(3):
        list(fake.press(0, 0, 8.0))                   # 显示端断线，整次按压都没收到
    feed(fake.idle(0.05))
    path = next(tmp_path.glob('*/presses.csv'))
    assert len(path.read_text(encoding='utf-8').splitlines()) == 1 + 3
    node.finish()
    result = json.loads(next(tmp_path.glob('*/result.json')).read_text(encoding='utf-8'))
    assert (result['lost_presses'], result['actual_presses'], result['invalid_presses']) == (3, 0, 0)


def test_markers_leave_nothing_behind(node_module, tmp_path, monkeypatch):
    node, fake, clock, feed = make_node(node_module, tmp_path, monkeypatch, truth_map='2')
    s = node.session
    feed(fake.idle(0.05))
    assert {('route', i) for i in range(2)} <= set(visible(node)) and ('route', 2) not in visible(node)
    assert not any(ns in ('truth', 'optimal', 'path') for ns, _ in visible(node))      # 结束前不公布真实布局
    assert json.loads(node.published['/explore/state'][-1].data)['final'] is None
    while s.target:
        feed(fake.press(*s.cell_center(s.target), true_k(node.truth, s.target)))
        shown = visible(node)
        assert sum(ns == 'route' for ns, _ in shown) == len(s.options if not s.route else [])
    feed(fake.idle(5))
    shown = visible(node)
    assert not any(ns in ('route', 'route_mark', 'next', 'pending') for ns, _ in shown)
    assert ('path', 0) in shown and ('optimal', 0) in shown and sum(ns == 'truth' for ns, _ in shown) == 25
    assert all(m.text and ' ' not in m.text for m in shown.values() if m.type == 9)     # RViz 文字的限制
    assert node.on_reset(None, Msg()).success
    node.draw()
    shown = visible(node)
    assert not any(ns in ('truth', 'optimal', 'path', 'car_trail') for ns, _ in shown)
    assert all(m.text == '--' for (ns, _), m in shown.items() if ns == 'labels')
