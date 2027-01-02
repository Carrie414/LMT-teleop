"""一局完整探索：按压结果 -> 地图 -> 推荐 -> 小车。不依赖 ROS，可直接单元测试。

输入：探头在板坐标系的位置、法向力，以及从端逐级加力的实时状态（逐帧）。
输出：提示文字，以及 options（建议按的格子）、car（小车位置）、outcome（结局）。
"""
import statistics
from dataclasses import dataclass, field
from enum import Enum

from .planner import BLOCKED, Cell, N, shortest_path
from .press import DATA_GAP, HOLD_REASONS, PAUSE_STOPS, AssistState, AssistTracker, Phase, Quality, Stop, lost_press
from .route_planner import Option, RoutePlanner

LIFT_MESSAGE = '测量完成，请抬起'
ABORT_MESSAGE = '本次按压已中止，请抬起'
CHECK_LIMIT = 3   # 连续这么多次异常（超力、测量异常、设备故障），就提示停下来检查


class Outcome(Enum):
    RUNNING = 'running'
    DONE = 'done'          # 小车到达终点
    NO_PATH = 'no_path'    # 没有可走的路线
    STUCK = 'stuck'        # 小车开上误判的格子，实际不能通行（只有仿真能当场知道）
    FALSE_PASS = 'false_pass'  # 小车走过的格子经复测确认不能通行
    CUT_OFF = 'cut_off'    # 小车走过的格子始终不能确认，退路断开，也没有通往终点的路
    TIMEOUT = 'timeout'
    FAULT = 'fault'        # 机械臂碰撞保护或急停，人工检查后才能重新开局


@dataclass
class PressRecord:
    index: int
    t: float
    cell: tuple
    recommended: tuple
    followed: bool      # 是否按了首选格
    attempt: int        # 这个格子的第几次按压
    result: object      # PressResult
    decision: Cell      # 记录后该格的状态
    counted: bool = True  # 是否计入按压次数；显示端断线造成的作废按压不计
    routes: object = None  # 这次按压之后的 RouteStats
    t_start: float = None  # 开始接触的时刻；显示端断线、没看到接触时为 None


@dataclass
class Session:
    planner: RoutePlanner
    detector: object            # PressDetector；从端有逐级加力时只用它的参数
    cell_size: float            # mm
    time_limit: float = None    # s；None = 不限时，正数为显式实验限时
    hazard: object = None       # 函数 cell -> 是否真的不能通行。只有仿真评估端提供，推荐不使用
    presses: list = field(default_factory=list)
    invalid: int = 0            # 无效按压
    mistakes: int = 0           # 其中由操作造成的，只作统计
    faults: int = 0             # 设备或控制故障，恢复后继续
    paused: str = None          # 暂停原因；从端恢复正常后清空。期间小车不动，计时不停，地图和路线都保留
    car: tuple = None
    car_trail: list = None
    passed_blocked: list = field(default_factory=list)   # 走过之后才确认不能通行的格子
    t_start: float = None
    t_end: float = None
    outcome: Outcome = Outcome.RUNNING
    events: list = field(default_factory=list)   # (时刻, 名称, 说明)：开局、小车每一步、停车与恢复、结局。只供记录和核验

    def __post_init__(self):
        if self.time_limit is not None and not 0 < self.time_limit < float('inf'):
            raise ValueError('实验限时必须是有限正数，或使用 None 不限时')
        self.car = self.planner.start
        self.car_trail = [self.car]
        self.probe = self.planner.start  # 推荐以上一次按压的格子为探头位置，移动过程中建议不会来回变
        self._attempts, self._readings, self._unsure = {}, {}, {}
        self._conflicts = set()
        self._streak = 0
        self._retest = None
        self._press_cell = self._press_start = None
        self._held = self._linked = False
        self._tracker = AssistTracker(self.detector.params)
        self.routes = self.planner.stats()
        self._car_time = self._last_frame = None
        self._refresh()

    # ---------------- 查询 ----------------
    @property
    def press_count(self):
        return sum(p.counted for p in self.presses)

    def exploration_stats(self):
        """按格合并系统复测。只计算计分探测间的移动，忽略手抖、无效尝试及复测绕行。"""
        pending = set()
        previous = self.planner.start
        probes = retests = moves = 0
        for p in self.presses:
            if not p.counted or p.cell is None or p.result.quality not in (Quality.OK, Quality.UNCERTAIN):
                continue
            if p.cell in pending:
                retests += 1
            else:
                probes += 1
                moves += abs(previous[0] - p.cell[0]) + abs(previous[1] - p.cell[1])
                previous = p.cell
            if p.decision in (Cell.UNKNOWN, Cell.PENDING):
                pending.add(p.cell)
            else:
                pending.discard(p.cell)
        return dict(effective_probes=probes, system_retests=retests, probe_moves=moves)

    @property
    def finished(self):
        return self.outcome is not Outcome.RUNNING

    @property
    def target(self):
        """首选格；路线已打通时为 None。"""
        return self.options[0].cell if self.options else None

    @property
    def seconds(self):
        """总用时；没有结束，或还没开局就被终止时为 None。"""
        return None if self.t_end is None or self.t_start is None else self.t_end - self.t_start

    def cell_at(self, x, y):
        """板坐标 (mm，原点在板中心，x 向右，y 向上) -> 格子；板外返回 None。"""
        return cell_at(x, y, self.cell_size)

    def cell_center(self, cell):
        return ((cell[1] - (N - 1) / 2) * self.cell_size, ((N - 1) / 2 - cell[0]) * self.cell_size)

    def stiffness(self):
        """{格子: 最近一次有刚度数值的 PressResult}，显示用。已判软硬的格子取与结论一致的读数。"""
        found = {}
        for p in self.presses:
            if p.cell and _reliable(p.result):      # 无效的读数不覆盖上一次可靠的数值
                state, old = self.planner.cells[p.cell], found.get(p.cell)
                if old is None or p.result.verdict is state or old.verdict is not state:
                    found[p.cell] = p.result
        return found

    def history(self, cell):
        """这个格子全部有效读数的统计。超过可测上限的只知道下限，不进入中位数和范围，单独计数。"""
        mine = [p.result for p in self.presses if p.cell == cell and _reliable(p.result)]
        exact = [r.stiffness for r in mine if not r.capped]
        return dict(valid=len(mine), capped=len(mine) - len(exact), median=statistics.median(exact) if exact else None,
                    low=min(exact, default=None), high=max(exact, default=None))

    def attempts(self, cell):
        """这个格子按过几次（含无效的）。"""
        return self._attempts.get(cell, 0)

    def elapsed(self, t):
        """已用时间；还没开始为 0，结束后不再变。"""
        return 0.0 if self.t_start is None else (t if self.t_end is None else self.t_end) - self.t_start

    # ---------------- 逐帧更新 ----------------
    def update(self, t, x, y, height, force, press=None):
        """height：探头高于板面的距离 (mm)。press：PressTelemetry；None = 从端没有逐级加力，用旧方法。

        返回本帧产生的提示文字列表。
        """
        if self.finished:
            return []
        # 优先级：机械臂保护停止 > 超时 > 其他结局。超时后这一帧的按压结果和小车移动都不再处理
        if press is not None and press.stop is Stop.ROBOT_STOP:   # 第一帧就是停止：这一局没有开始过
            self.robot_stop(t)
            return []
        if self.t_start is None:
            self.t_start = self._car_time = t
            self.events.append((t, 'start', fmt(self.car)))
        if self._last_frame is not None and t - self._last_frame > DATA_GAP:
            # 主循环自己卡住，interrupt() 没有机会运行：从最后一帧起算停车。已经记过停车时不重复记
            self._hold_car(self._last_frame, '数据中断')
            if self.detector.phase is not Phase.AIR:
                self.detector.reset()
        self._last_frame = t
        self.tick(t)
        if self.finished:
            return []
        messages = self._stream(t, x, y, height, force) if press is None else self._assisted(t, x, y, press)
        # 从中止的那一刻就停车，不等卸载完成、结果送到
        aborting = press is not None and press.stop in PAUSE_STOPS and press.state in (
            AssistState.UNLOAD, AssistState.WAIT_HAND)
        was_held = self._held
        self._hold_car(t, (self.paused or press.stop.name) if self.paused or aborting else None)
        if self._held or was_held:
            self._car_time = t      # 暂停：小车不动，计时不停；从恢复这一帧起重新等满一步
        else:
            self._drive(t)
        return messages

    def _stream(self, t, x, y, height, force):
        before = self.detector.phase
        result = self.detector.update(t, x, y, height, force)
        if before is Phase.AIR and self.detector.phase is not Phase.AIR:
            self._press_cell, self._press_start = self.cell_at(x, y), t
        messages = [LIFT_MESSAGE] if before is Phase.LOADING and self.detector.phase is Phase.LIFT else []
        return messages + (self._on_press(t, result) if result is not None else [])

    def _assisted(self, t, x, y, press):
        resumed = self._resume(press) + self._hold(press)
        lift, result = self._tracker.update(t, x, y, press)
        for _ in range(self._tracker.lost):
            self._press_cell = self._press_start = None
            resumed += self._on_press(t, lost_press(), counted=False)
        messages = resumed + ([LIFT_MESSAGE if press.stop in (Stop.HARD, Stop.DEPTH, Stop.MAX_FORCE) else ABORT_MESSAGE]
                              if lift else [])
        if result is not None:
            self._press_cell = self.cell_at(*self._tracker.origin) if self._tracker.origin else None
            self._press_start = self._tracker.began if self._tracker.origin else None
            messages += self._on_press(t, result, counted=self._tracker.origin is not None)
        return messages

    def _resume(self, press):
        """从端回到自由移动，说明已确认恢复正常而且手已抬起。"""
        if self.paused is None or press.state not in (AssistState.FREE, AssistState.APPROACH):
            return []
        self.paused = None
        return ['已恢复正常，可以重新按压']

    def _hold(self, press):
        """不在按压时断流或数据失效：从端已暂停，这里只提示。"""
        if press.state not in HOLD_REASONS or self.paused is not None:
            return []
        self.paused = f'设备故障：{HOLD_REASONS[press.state]}'
        self.faults += 1
        return [f'{self.paused}；已暂停，请检查设备']

    def tick(self, t):
        """只检查时间限制。没有从端数据时由定时器调用，t 必须与 update() 同一个时钟。"""
        if (self.time_limit is not None and not self.finished and self.t_start is not None
                and t - self.t_start >= self.time_limit - 1e-6):
            self._finish(t, Outcome.TIMEOUT)

    def interrupt(self, t):
        """数据中断期间定期调用：计时继续，小车不动，恢复后重新等满一步；放弃进行中的旧方法按压。

        返回是否有按压被放弃。
        """
        self.tick(t)
        self._hold_car(t, '数据中断')
        self._tracker.gap()
        self._car_time = t
        if self.detector.phase is Phase.AIR:
            return False
        self.detector.reset()
        return True

    def _hold_car(self, t, why):
        """记录停车和恢复的时刻。why = None 表示可以走。"""
        if self.finished or self.t_start is None or self._held == (why is not None):
            return
        self._held = why is not None
        self.events.append((t, 'hold', why) if why else (t, 'release', ''))

    def robot_stop(self, t):
        """机械臂碰撞保护或急停：终止本局，不允许直接重按。

        还没有收到第一帧就停止时：只记停止时刻，t_start 保持 None，用时和分数留空，不虚构起点时间。
        """
        if not self.finished:
            self._finish(t, Outcome.FAULT)

    # ---------------- 按压结果 ----------------
    def _on_press(self, t, result, counted=True):
        cell, advised = self._press_cell, self.target
        index = len(self.presses) + 1
        self.invalid += counted and result.quality is Quality.INVALID
        self.mistakes += result.mistake
        self.faults += result.quality is Quality.FAULT
        bad = result.quality in (Quality.INVALID, Quality.FAULT) and not result.mistake
        self._streak = self._streak + 1 if bad else 0
        if result.stop in PAUSE_STOPS:
            self.paused = result.reason
        if cell is None:
            self.presses.append(PressRecord(index, t, None, advised, False, 0, result, Cell.UNKNOWN, counted,
                                            self.planner.stats(), self._press_start))
            return ['按在板外，已计入总次数' if counted else f'{result.reason}。不计次数，请重新按压']
        attempt = self._attempts[cell] = self._attempts.get(cell, 0) + 1
        message = self._learn(cell, result)
        self.routes = self.planner.stats()
        self.probe = cell
        self.presses.append(PressRecord(index, t, cell, advised, cell == advised, attempt, result,
                                        self.planner.cells[cell], routes=self.routes, t_start=self._press_start))
        self._note_link(t)
        if self.planner.cells[cell] in BLOCKED and cell in self.car_trail:
            self.passed_blocked.append(cell)
            self._finish(t, Outcome.FALSE_PASS)
            return [message]
        self._refresh()
        if self._cut_off:
            self._finish(t, Outcome.CUT_OFF)
        return [message]

    def _note_link(self, t):
        """记录起点到终点由已确认硬格连通、断开、再连通的时刻。与小车到达分开；不影响计分。"""
        linked = self.planner.hard_path() is not None
        if linked != self._linked:
            self._linked = linked
            self.events.append((t, 'linked' if linked else 'unlinked', ''))

    def link_times(self):
        """相对开局的时刻 (s)：首次连通、各次断开和再连通、最终稳定连通、小车到达。没有发生的为 None。"""
        zero = self.t_start
        log = [(name, t - zero) for t, name, _ in self.events if name in ('linked', 'unlinked')]
        on = [t for name, t in log if name == 'linked']
        return dict(first_linked=on[0] if on else None, changes=log[1:], final_linked=on[-1] if self._linked else None,
                    car_arrived=self.seconds if self.outcome is Outcome.DONE else None)

    def _learn(self, cell, result):
        """按读数更新地图，返回提示文字。"""
        cells, name = self.planner.cells, fmt(cell)
        if result.mistake:
            return f'{name} {result.reason}，请重按'
        if result.quality in (Quality.INVALID, Quality.FAULT):   # 不改变格子状态：未知格仍不能通行
            if cells[cell] in (Cell.UNKNOWN, Cell.PENDING) and cell != self.planner.start:
                self._retest = cell
            again = '请抬起后重新按压'
            if self.paused:
                again = '已暂停，请抬起手柄' + ('并检查设备' if result.quality is Quality.FAULT else '')
            if self._streak >= CHECK_LIMIT:
                again = f'已连续 {self._streak} 次，请先停下检查设备和标定，再重新按压'
            return f'{name} {result.reason}；{again}'
        if cell == self.planner.start:
            return f'{name} 是起点，只计数'
        state, value = cells[cell], f'（{result.stiffness_text()} N/mm）' if result.stiffness is not None else ''
        if self._retest == cell:
            self._retest = None

        if result.verdict is Cell.UNKNOWN:
            if state in KNOWN:
                return f'{name} 这次没测准，保持原判断'
            if state is Cell.PENDING:  # 补测后仍不行
                self._conflicts.discard(cell)
                self.planner.exhausted.add(cell)
                return f'{name} 补测后仍不能确认，不再经过'
            self._unsure[cell] = self._unsure.get(cell, 0) + 1
            if self._unsure[cell] < 2:
                self._retest = cell
                return f'{name} {result.reason}{value}，请原地复测一次'
            cells[cell] = Cell.PENDING
            return f'{name} 仍不能确认，标为待确认'

        readings = self._readings.setdefault(cell, [])
        readings.append(result.verdict)
        if cell in self._conflicts:
            self._conflicts.discard(cell)
            last = readings[-3:]
            cells[cell] = Cell.HARD if last.count(Cell.HARD) > len(last) / 2 else _common(last)
            return f'{name} 三次多数为{WORDS[cells[cell]]}{value}'
        if state in BLOCKED and result.verdict in BLOCKED:
            # 都不能通行：只按多数修正材料名称，格子始终是阻断的，路线不会临时开放
            cells[cell] = _common(readings)
            return f'{name} 判定为{WORDS[cells[cell]]}{value}' + ('' if state is cells[cell] is result.verdict else
                                                               f'（这次读为{WORDS[result.verdict]}，仍不能通行）')
        if state in KNOWN and state is not result.verdict:
            cells[cell] = Cell.PENDING
            self._conflicts.add(cell)
            self._retest = cell
            return f'{name} 与上次读数相反{value}，请再测一次'
        cells[cell] = result.verdict
        self.planner.exhausted.discard(cell)
        return f'{name} 判定为{WORDS[result.verdict]}{value}'

    @property
    def _doubt(self):
        """小车走过、读数前后矛盾、还在等复测的格子。有这样的格子时小车不再前进。"""
        return next((c for c in self.car_trail if c in self._conflicts), None)

    def _refresh(self):
        doubt = self._doubt
        self.route = self.planner.hard_path()
        self._cut_off = False
        if doubt is None and shortest_path(self.car, self.planner.start, self.planner.is_hard) is None:
            # 小车回不到起点：只能用从小车位置出发的路线，从起点出发的路线对它没有意义
            self.route = self.planner.hard_path(self.car) if self.planner.is_hard(self.car) else None
            self._cut_off = self.route is None
        if self.route and doubt is None:
            self.options = []
            return
        if self.route:   # 路线虽已打通，也要先弄清走过的格子
            self.options, self.route = [Option(doubt, tuple(self.route), 0.0, 1)], None
            return
        self.options = self.planner.options(self.probe, self.car)
        cell = doubt or self._retest
        if cell is not None and (not self.options or self.options[0].cell != cell):
            # 需要复测的格子排在最前。借用经过它的备选路线；没有则沿用首选路线
            same = [o for o in self.options if o.cell == cell]
            head = same or [type(o)(cell, o.route, o.seconds, o.unknown) for o in self.options[:1]]
            self.options = (head + [o for o in self.options if o.cell != cell])[:3]

    # ---------------- 小车 ----------------
    def _car_goal(self):
        if self._doubt:
            # 正好停在有疑问的格子上：退回上一个硬格；否则原地等复测
            back = self.car_trail[-2] if self._doubt == self.car else self.car
            return back if self.planner.is_hard(back) else self.car
        if self.route:
            return self.planner.goal
        if not self.options:
            return self.car
        last = self.planner.start
        for cell in self.options[0].route:  # 首选路线上连续已确认的一段
            if not self.planner.is_hard(cell):
                break
            last = cell
        return last

    def _drive(self, t):
        if self.finished:   # 本帧刚被急停、误通行等终止：小车不能再动
            return
        if not self.route and not self.options:
            self._finish(t, Outcome.NO_PATH)
            return
        if t - self._car_time < self.planner.times.car:
            return
        self._car_time = t
        goal = self._car_goal()
        if goal == self.car:
            return
        path = shortest_path(self.car, goal, lambda c: self.planner.is_hard(c) or c == self.car)
        if path is None:
            return
        self.car = path[1]
        self.car_trail.append(self.car)
        self.events.append((t, 'car', fmt(self.car)))
        if self.hazard and self.hazard(self.car):
            self._finish(t, Outcome.STUCK)
        elif self.car == self.planner.goal and self.route:
            self._finish(t, Outcome.DONE)

    def _finish(self, t, outcome):
        """唯一设置结局的地方。结局一旦确定就不再改变。"""
        if self.finished:
            return
        self.outcome, self.t_end = outcome, t
        self.events.append((t, 'finish', outcome.value))

    @property
    def car_steps(self):
        return len(self.car_trail) - 1

    def advice_text(self):
        texts = {Outcome.DONE: f'到达终点：按压 {self.press_count} 次，小车走了 {self.car_steps} 步',
                 Outcome.NO_PATH: '结束：没有找到可走的路线',
                 Outcome.STUCK: f'陷车：{fmt(self.car)} 其实不能通行，本轮失败',
                 Outcome.FALSE_PASS: f'本轮失败：小车走过的 {"、".join(map(fmt, self.passed_blocked))} '
                                     '经复测确认不能通行（误通行）',
                 Outcome.CUT_OFF: '本轮失败：小车走过的格子不能确认，退路断开，也没有通往终点的路',
                 Outcome.TIMEOUT: '结束：超过时间限制',
                 Outcome.FAULT: '本轮终止：机械臂触发碰撞保护或急停。请人工检查并解除后，再重新开局'}
        if self.finished:
            return texts[self.outcome]
        if self.paused:
            return f'已暂停（{self.paused}）：抬起手柄，离合松开了就重新按住 B0；恢复正常后可以继续，计时不停'
        if self.route:
            return '路线已打通，小车正在前往终点'
        again = '（复测）' if self.target in (self._retest, self._doubt) else ''
        others = '、'.join(fmt(o.cell) for o in self.options[1:])
        return f'请按压 {fmt(self.target)}{again}' + (f'，也可以选 {others}' if others else '')


KNOWN = (Cell.HARD, *BLOCKED)      # 已有结论的状态
WORDS = {Cell.HARD: '硬', Cell.MEDIUM: '中', Cell.SOFT: '软', Cell.PENDING: '待确认'}


def _common(readings):
    """不能通行的读数里最多的一类；并列取最近一次。"""
    blocked = [v for v in readings if v in BLOCKED]
    return max(reversed(blocked), key=blocked.count)


def _reliable(result):
    return result.stiffness is not None and result.quality in (Quality.OK, Quality.UNCERTAIN)


def cell_at(x, y, size):
    half = N * size / 2
    if not (-half <= x < half and -half < y <= half):
        return None
    return int((half - y) // size), int((x + half) // size)


def fmt(cell):
    """界面用的格子编号：列是字母，行是数字。(0, 1) -> B1，(1, 0) -> A2。"""
    return f'{"ABCDE"[cell[1]]}{cell[0] + 1}'
