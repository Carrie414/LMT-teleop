"""一局完整探索：按压结果 -> 地图 -> 推荐 -> 小车。不依赖 ROS，可直接单元测试。

输入：探头在板坐标系的位置、法向力，以及从端逐级加力的实时状态（逐帧）。
输出：提示文字，以及 options（建议按的格子）、car（小车位置）、outcome（结局）。
"""
from dataclasses import dataclass, field
from enum import Enum

from .planner import Cell, N, shortest_path
from .press import AssistTracker, Phase, Quality
from .route_planner import RoutePlanner

LIFT_MESSAGE = '测量完成，请抬起'


class Outcome(Enum):
    RUNNING = 'running'
    DONE = 'done'          # 小车到达终点
    NO_PATH = 'no_path'    # 没有可走的路线
    STUCK = 'stuck'        # 小车开上误判的软格（只有仿真能当场知道）
    TIMEOUT = 'timeout'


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


@dataclass
class Session:
    planner: RoutePlanner
    detector: object            # PressDetector；从端有逐级加力时只用它的参数
    cell_size: float            # mm
    time_limit: float = 300.0   # s
    hazard: object = None       # 函数 cell -> 是否真的是软格。只有仿真评估端提供，推荐不使用
    presses: list = field(default_factory=list)
    invalid: int = 0            # 操作造成的无效或滑动
    fault: bool = False         # 出现过保护中止
    car: tuple = None
    car_trail: list = None
    t_start: float = None
    t_end: float = None
    outcome: Outcome = Outcome.RUNNING

    def __post_init__(self):
        self.car = self.planner.start
        self.car_trail = [self.car]
        self.probe = self.planner.start  # 推荐以上一次按压的格子为探头位置，移动过程中建议不会来回变
        self._attempts, self._readings, self._unsure = {}, {}, {}
        self._conflicts = set()
        self._retest = None
        self._press_cell = None
        self._tracker = AssistTracker(self.detector.params)
        self._car_time = None
        self._refresh()

    # ---------------- 查询 ----------------
    @property
    def finished(self):
        return self.outcome is not Outcome.RUNNING

    @property
    def target(self):
        """首选格；路线已打通时为 None。"""
        return self.options[0].cell if self.options else None

    @property
    def seconds(self):
        return self.t_end - self.t_start if self.t_end is not None else None

    def cell_at(self, x, y):
        """板坐标 (mm，原点在板中心，x 向右，y 向上) -> 格子；板外返回 None。"""
        half = N * self.cell_size / 2
        if not (-half <= x < half and -half < y <= half):
            return None
        return int((half - y) // self.cell_size), int((x + half) // self.cell_size)

    def cell_center(self, cell):
        return ((cell[1] - (N - 1) / 2) * self.cell_size, ((N - 1) / 2 - cell[0]) * self.cell_size)

    def stiffness(self):
        """{格子: 最近一次有刚度数值的 PressResult}，显示用。"""
        return {p.cell: p.result for p in self.presses if p.cell and p.result.stiffness is not None}

    # ---------------- 逐帧更新 ----------------
    def update(self, t, x, y, height, force, press=None):
        """height：探头高于板面的距离 (mm)。press：PressTelemetry；None = 从端没有逐级加力，用旧方法。

        返回本帧产生的提示文字列表。
        """
        if self.finished:
            return []
        if self.t_start is None:
            self.t_start = self._car_time = t
        messages = self._stream(t, x, y, height, force) if press is None else self._assisted(t, x, y, press)
        messages += self._drive(t)
        if not self.finished and t - self.t_start >= self.time_limit:
            self._finish(t, Outcome.TIMEOUT)
        return messages

    def _stream(self, t, x, y, height, force):
        before = self.detector.phase
        result = self.detector.update(t, x, y, height, force)
        if before is Phase.AIR and self.detector.phase is not Phase.AIR:
            self._press_cell = self.cell_at(x, y)
        messages = [LIFT_MESSAGE] if before is Phase.LOADING and self.detector.phase is Phase.LIFT else []
        return messages + (self._on_press(t, result) if result is not None else [])

    def _assisted(self, t, x, y, press):
        lift, result = self._tracker.update(t, x, y, press)
        messages = [LIFT_MESSAGE] if lift else []
        if result is not None:
            self._press_cell = self.cell_at(*self._tracker.origin)
            messages += self._on_press(t, result)
        return messages

    # ---------------- 按压结果 ----------------
    def _on_press(self, t, result):
        cell, advised = self._press_cell, self.target
        index = len(self.presses) + 1
        self.invalid += result.quality is Quality.INVALID
        self.fault |= result.quality is Quality.FAULT
        if cell is None:
            self.presses.append(PressRecord(index, t, None, advised, False, 0, result, Cell.UNKNOWN))
            return ['按在板外，已计入总次数']
        attempt = self._attempts[cell] = self._attempts.get(cell, 0) + 1
        message = self._learn(cell, result)
        self.probe = cell
        self.presses.append(PressRecord(index, t, cell, advised, cell == advised, attempt, result,
                                        self.planner.cells[cell]))
        self._refresh()
        return [message]

    def _learn(self, cell, result):
        """按读数更新地图，返回提示文字。"""
        cells, name = self.planner.cells, fmt(cell)
        if result.quality in (Quality.INVALID, Quality.FAULT):
            return f'{name} {result.reason}，请重按'
        if cell == self.planner.start:
            return f'{name} 是起点，只计数'
        state, value = cells[cell], f'（{result.stiffness_text()} N/mm）' if result.stiffness is not None else ''
        if self._retest == cell:
            self._retest = None

        if result.verdict is Cell.UNKNOWN:
            if state in (Cell.HARD, Cell.SOFT):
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
            cells[cell] = Cell.HARD if last.count(Cell.HARD) > last.count(Cell.SOFT) else Cell.SOFT
            return f'{name} 三次多数为{WORDS[cells[cell]]}{value}'
        if state in (Cell.HARD, Cell.SOFT) and state is not result.verdict:
            cells[cell] = Cell.PENDING
            self._conflicts.add(cell)
            self._retest = cell
            return f'{name} 与上次读数相反{value}，请再测一次'
        cells[cell] = result.verdict
        self.planner.exhausted.discard(cell)
        return f'{name} 判定为{WORDS[result.verdict]}{value}'

    def _refresh(self):
        self.route = self.planner.hard_path()
        if self.route:
            self.options = []
            return
        self.options = self.planner.options(self.probe)
        cell = self._retest
        if cell is not None and (not self.options or self.options[0].cell != cell):
            # 需要复测的格子排在最前。借用经过它的备选路线；没有则沿用首选路线
            same = [o for o in self.options if o.cell == cell]
            head = same or [type(o)(cell, o.route, o.seconds, o.unknown) for o in self.options[:1]]
            self.options = (head + [o for o in self.options if o.cell != cell])[:3]

    # ---------------- 小车 ----------------
    def _car_goal(self):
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
        if not self.route and not self.options:
            self._finish(t, Outcome.NO_PATH)
            return []
        if t - self._car_time < self.planner.times.car:
            return []
        self._car_time = t
        goal = self._car_goal()
        if goal == self.car:
            return []
        path = shortest_path(self.car, goal, lambda c: self.planner.is_hard(c) or c == self.car)
        if path is None:
            return []
        self.car = path[1]
        self.car_trail.append(self.car)
        if self.hazard and self.hazard(self.car):
            self._finish(t, Outcome.STUCK)
        elif self.car == self.planner.goal and self.route:
            self._finish(t, Outcome.DONE)
        return []

    def _finish(self, t, outcome):
        self.outcome, self.t_end = outcome, t

    @property
    def car_steps(self):
        return len(self.car_trail) - 1

    def advice_text(self):
        texts = {Outcome.DONE: f'到达终点：按压 {len(self.presses)} 次，小车走了 {self.car_steps} 步',
                 Outcome.NO_PATH: '结束：没有找到可走的路线',
                 Outcome.STUCK: f'陷车：{fmt(self.car)} 其实是软格，本轮失败',
                 Outcome.TIMEOUT: '结束：超过时间限制'}
        if self.finished:
            return texts[self.outcome]
        if self.route:
            return '路线已打通，小车正在前往终点'
        again = '（复测）' if self._retest == self.target else ''
        others = '、'.join(fmt(o.cell) for o in self.options[1:])
        return f'请按压 {fmt(self.target)}{again}' + (f'，也可以选 {others}' if others else '')


WORDS = {Cell.HARD: '硬', Cell.SOFT: '软', Cell.PENDING: '待确认'}


def fmt(cell):
    """界面用的格子编号：列是字母，行是数字。(0, 1) -> B1，(1, 0) -> A2。"""
    return f'{"ABCDE"[cell[1]]}{cell[0] + 1}'
