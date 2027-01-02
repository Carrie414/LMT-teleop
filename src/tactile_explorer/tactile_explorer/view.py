"""显示用的数据：颜色、文字、力–位移曲线和整局快照。不依赖 ROS 和绘图库。

explorer_node（RViz + /explore/state）和 mock_game 共用。真值地图只在本局结束之后才出现在快照里。
"""
import math

from .planner import Cell, N
from .press import AssistState, Phase, Quality
from .session import WORDS, Outcome, fmt

GREY = (0.93, 0.93, 0.94)
# 软红、中橙、硬绿：深红、红、橙、浅绿、深绿。位置由标定边界决定，中间按刚度的对数连续过渡
RAMP = ((0.55, 0.05, 0.08), (0.90, 0.30, 0.25), (0.97, 0.62, 0.13), (0.55, 0.82, 0.42), (0.03, 0.40, 0.18))
STATE_COLOR = {Cell.HARD: RAMP[3], Cell.MEDIUM: RAMP[2], Cell.SOFT: RAMP[1], Cell.PENDING: (0.98, 0.88, 0.45)}
# 推荐路线：颜色、标记形状。01 蓝色圆点，02 紫色方块，03 橙色三角
ROUTE_STYLE = ((0.05, 0.35, 0.90), (0.55, 0.25, 0.75), (0.85, 0.42, 0.05))
QUALITY_TEXT = {Quality.OK: 'OK 有效', Quality.UNCERTAIN: 'UNCERTAIN 不确定', Quality.INVALID: 'INVALID 无效',
                Quality.FAULT: 'FAULT 设备故障'}
FAILURE = {Outcome.NO_PATH: '没有可走的路线', Outcome.STUCK: '陷车：小车开上了误判的格子',
           Outcome.FALSE_PASS: '误通行：走过的格子复测后确认不能通行', Outcome.CUT_OFF: '退路断开：走过的格子不能确认',
           Outcome.TIMEOUT: '超过时间上限', Outcome.FAULT: '机械臂碰撞保护或急停'}


def heat_color(k, params):
    """刚度 (N/mm) -> 颜色。软上限为红色，中等范围的几何中点为橙色，硬下限为浅绿。"""
    lo, hi = (params.k_soft_max, params.k_hard_min) if params.two_class else (params.k_medium_min, params.k_medium_max)
    stops = params.k_soft_max / 5, params.k_soft_max, math.sqrt(lo * hi), params.k_hard_min, params.k_max
    if k <= stops[0]:
        return RAMP[0]
    for lo, hi, a, b in zip(stops, stops[1:], RAMP, RAMP[1:]):
        if k <= hi:
            f = math.log(k / lo) / math.log(hi / lo)
            return tuple(u + (v - u) * f for u, v in zip(a, b))
    return RAMP[-1]


def cell_view(session, cell, readings):
    """一个格子怎么显示。readings = session.stiffness()。"""
    state, reading = session.planner.cells[cell], readings.get(cell)
    if reading is not None:
        # 待确认格不按读数上色：读数可能落在硬的一侧，看起来会像可以通行
        color = STATE_COLOR[state] if state is Cell.PENDING else heat_color(reading.stiffness, session.detector.params)
        text = f'>={reading.stiffness:.0f}' if reading.capped else f'{reading.stiffness:.2f}'
    else:
        color = STATE_COLOR.get(state, GREY)
        text = '--'
    return dict(cell=cell, name=fmt(cell), state=state.name, word=WORDS.get(state, ''), color=color, text=text,
                count=session.attempts(cell), history=session.history(cell),
                pending=state is Cell.PENDING, recommended=cell == session.target)


class CurveBuffer:
    """最近一次按压的力–位移曲线。开始新的按压时清空，结束后保留。"""

    def __init__(self, limit=1500):
        self.limit = limit
        self.clear()

    def clear(self):
        self.key, self.loading, self.unloading, self.levels, self.name = None, [], [], [], ''
        self._zero = None

    def start(self, key, name):
        self.clear()
        self.key, self.name = key, name

    def _add(self, line, depth, force):
        if not (math.isfinite(depth) and math.isfinite(force)) or len(line) >= self.limit:
            return
        if not line or abs(line[-1][0] - depth) > 0.01 or abs(line[-1][1] - force) > 0.02:
            line.append((round(depth, 4), round(force, 3)))

    def feed_assist(self, press, height, name=''):
        """从端逐级加力的状态。height：探头高于板面的距离 (mm)。

        从端只在加载时更新深度，卸载段用同一零点从位姿换算。
        """
        if press.press_id <= 0:
            return
        if press.press_id != self.key:
            if press.state not in (AssistState.SETTLE, AssistState.LOAD):
                return                      # 没看到加载过程，保留上一条
            self.start(press.press_id, name)
        if press.levels:
            self.levels = [tuple(v) for v in press.levels]
        if press.state is AssistState.LOAD and press.levels:
            self._zero = height + press.depth
            self._add(self.loading, press.depth, press.force)
        elif press.state is AssistState.UNLOAD and self._zero is not None and height <= self._zero + 1.0:
            self._add(self.unloading, self._zero - height, press.force)

    def feed_stream(self, detector, press_index, force, name=''):
        """旧方法：没有分级数据。"""
        if detector.phase is Phase.AIR:
            return
        if press_index != self.key:
            self.start(press_index, name)
        self._add(self.loading if detector.phase is Phase.LOADING else self.unloading, detector.depth, force)

    def to_dict(self):
        return dict(name=self.name, loading=self.loading, unloading=self.unloading,
                    levels=[(d, f) for f, d in self.levels])


# 数据从哪里来，直接写在界面上
SOURCES = {'mock_follower': '模拟板（仿真假设，不代表实物）', 'gazebo': 'Gazebo 仿真（仿真假设，不代表实物）',
           'panda': 'Panda 实测按压；小车是电脑里的虚拟小车，它的时间是软件模型时间'}


def source_text(backend):
    return SOURCES.get(backend, f'来源未注明（{backend}）')


def link_text(session):
    """硬格连通和小车到达是两件事，分开显示。"""
    t = session.link_times()
    if t['first_linked'] is None:
        return '尚未连通'
    broken = sum(k == 'unlinked' for k, _ in t['changes'])
    text = f"首次 {t['first_linked']:.1f} s" + (f'，断开 {broken} 次' if broken else '')
    if t['final_linked'] is None:
        return text + '，现在断开'
    return text + (f"，最终 {t['final_linked']:.1f} s" if broken else '')


def option_views(session):
    return [dict(rank=i + 1, name=fmt(o.cell), cell=o.cell, route=o.route, unknown=o.unknown, steps=o.steps,
                 seconds=round(o.seconds, 1)) for i, o in enumerate(session.options)]


def snapshot(session, now, press=None, force=None, depth=None, curve=None, silent=False, result=None, backend=None):
    """整局快照，可以直接转成 JSON。press：PressTelemetry；result：Recorder.finish() 的返回值，结束后才有。"""
    s, readings = session, session.stiffness()
    states = list(s.planner.cells.values())
    last = s.presses[-1].result if s.presses else None
    loading = press is not None and press.state is AssistState.LOAD
    info = {
        **s.routes.to_dict(),
        'confirmed_hard': states.count(Cell.HARD), 'confirmed_medium': states.count(Cell.MEDIUM),
        'confirmed_soft': states.count(Cell.SOFT),
        'unknown': states.count(Cell.UNKNOWN), 'pending': states.count(Cell.PENDING),
        'contact_force': _round(force), 'indentation': _round(depth),
        'stiffness': last.stiffness_text() if last and last.stiffness is not None else '--',
        'press_count': s.press_count, 'invalid_presses': s.invalid, 'elapsed': round(s.elapsed(now), 1),
        'time_limit': round(s.time_limit, 1) if s.time_limit else None, **s.exploration_stats(),
        'loading_level': f'{len(press.levels) + 1}/5 -> {press.target:.0f} N' if loading else '--',
        'linked': link_text(s),
        'quality': QUALITY_TEXT[last.quality] if last else '--', 'reason': last.reason if last else '',
    }
    view = dict(cells=[cell_view(s, c, readings) for c in s.planner.cells], options=option_views(s),
                confirmed_route=s.route or [], start=s.planner.start, goal=s.planner.goal, car=s.car,
                car_trail=s.car_trail, info=info, curve=curve.to_dict() if curve else CurveBuffer().to_dict(),
                text=s.advice_text(), paused=bool(s.paused) or silent, finished=s.finished, outcome=s.outcome.value,
                n=N, final=None, source=source_text(backend), last=s.presses[-1].cell if s.presses else None,
                bounds={k: getattr(s.detector.params, k) for k in ('k_soft_max', 'k_medium_min', 'k_medium_max',
                                                                   'k_hard_min', 'c0')})
    if s.finished and result is not None:
        view['final'] = final_view(s, result)
    return view


def final_view(session, r):
    """结束画面。没有有效成绩时给出原因。"""
    done = session.outcome is Outcome.DONE
    if r['score'] is not None:
        reason = ''
    elif not done:
        reason = FAILURE[session.outcome]
    elif r.get('correct'):
        reason = '缺少计分探测记录，无法复算'
    elif 'correct' in r:
        reason = '核验未通过：小车走过实际不能通行的格子'
    else:
        reason = '没有对应的真值地图，只保存数据，不评分'
    keys = ('score', 'effective_probes', 'system_retests', 'probe_moves', 'legacy_time_score',
            'optimal_time', 'actual_time', 'extra_time', 'optimal_path_length', 'car_steps', 'optimal_presses',
            'actual_presses', 'invalid_presses', 'lost_presses', 'optimal_path', 'path')
    return dict({k: r[k] for k in keys}, linked=r['link_times']['final_linked'], truth=r.get('truth_materials') or r.get('truth'), reason=reason, reached=done)


def _round(v):
    return None if v is None or not math.isfinite(v) else round(v, 2)


