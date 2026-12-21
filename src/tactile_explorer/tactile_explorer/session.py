"""一次完整探索：把“规划器 + 按压判断 + 移动检测 + 记录”连起来。不依赖 ROS，可直接单元测试。

输入：探头在板坐标系的位置和法向力（逐帧）。
输出：事件列表（给界面和日志），以及当前建议 self.advice。
"""
from dataclasses import dataclass, field

from .planner import Action, Cell, FINISHED, N, Planner
from .press import Phase, PressDetector


@dataclass
class PressRecord:
    index: int
    t: float
    cell: tuple
    recommended: tuple
    followed: bool      # 是否按了建议的格子
    attempt: int        # 这个格子的第几次按压
    result: object      # PressResult
    decision: Cell      # 记录后该格的状态


@dataclass
class Session:
    planner: Planner
    detector: PressDetector
    cell_size: float            # mm
    hover_height: float = 5.0   # 移动检测：高于板面多少才算悬空移动 (mm)
    hover_time: float = 0.3     # 在目标格上方停留多久算到达 (s)
    presses: list = field(default_factory=list)
    moves: int = 0              # 移动格数（按压成功后的前进也算一格）
    backtracks: int = 0         # 折返次数（连续的折返移动算一次）
    t_start: float = None
    t_end: float = None

    def __post_init__(self):
        self._attempts = {}
        self._hover_since = None
        self._press_cell = None
        self._backtracking = False
        self.advice = self.planner.advise()

    @property
    def finished(self):
        return self.advice.action in FINISHED

    def cell_at(self, x, y):
        """板坐标 (mm，原点在板中心，x 向右，y 向上) -> 格子；板外返回 None。"""
        half = N * self.cell_size / 2
        if not (-half <= x < half and -half < y <= half):
            return None
        return int((half - y) // self.cell_size), int((x + half) // self.cell_size)

    def cell_center(self, cell):
        return ((cell[1] - (N - 1) / 2) * self.cell_size, ((N - 1) / 2 - cell[0]) * self.cell_size)

    def update(self, t, x, y, height, force):
        """height：探头高于板面的距离 (mm)。返回本帧产生的提示文字列表。"""
        if self.finished:
            return []
        if self.t_start is None:
            self.t_start = t
        messages = []
        before = self.detector.phase
        result = self.detector.update(t, x, y, height, force)
        if before is Phase.AIR and self.detector.phase is not Phase.AIR:
            self._press_cell = self.cell_at(x, y)
        if before is Phase.LOADING and self.detector.phase is Phase.LIFT:
            messages.append('测量完成，请抬起')
        if result is not None:
            messages += self._on_press(t, result)
        elif self.detector.phase is Phase.AIR:
            messages += self._check_move(t, x, y, height)
        if self.finished and self.t_end is None:
            self.t_end = t
        return messages

    def _on_press(self, t, result):
        cell = self._press_cell
        advised = self.advice.cell if self.advice.action is Action.PRESS else None
        if cell is None:
            self.presses.append(PressRecord(len(self.presses) + 1, t, None, advised, False, 0, result,
                                            Cell.UNKNOWN))
            return ['按在板外，已计入总次数']
        attempt = self._attempts[cell] = self._attempts.get(cell, 0) + 1
        state = self.planner.cells[cell]
        old_position = self.planner.position
        if state in (Cell.HARD, Cell.SOFT):
            decision = state  # 已确认的格子不因重复按压而改变
            message = f'{fmt(cell)} 已确认过，本次只计数'
        elif result.verdict is Cell.UNKNOWN and attempt < 2:
            decision = Cell.UNKNOWN
            message = f'{fmt(cell)} {result.reason}，请原地复按一次'
        else:
            decision = Cell.PENDING if result.verdict is Cell.UNKNOWN else result.verdict
            self.planner.record(cell, decision)
            message = f'{fmt(cell)} 判定为{ {Cell.HARD: "硬", Cell.SOFT: "软", Cell.PENDING: "待确认"}[decision] }'
        if self.planner.position != old_position:
            self.moves += 1
            self._backtracking = False
        self.presses.append(PressRecord(len(self.presses) + 1, t, cell, advised, cell == advised, attempt,
                                        result, decision))
        self._refresh()
        return [message]

    def _check_move(self, t, x, y, height):
        if self.advice.action is not Action.MOVE:
            self._hover_since = None
            return []
        if self.cell_at(x, y) != self.advice.cell or height < self.hover_height:
            self._hover_since = None
            return []
        if self._hover_since is None:
            self._hover_since = t
        if t - self._hover_since < self.hover_time:
            return []
        self._hover_since = None
        self.planner.moved_to(self.advice.cell)
        self.moves += 1
        if not self._backtracking:
            self.backtracks += 1
            self._backtracking = True
        message = f'已到达 {fmt(self.planner.position)}'
        self._refresh()
        return [message]

    def _refresh(self):
        self.advice = self.planner.advise()
        if self.advice.action is Action.PRESS:
            self._backtracking = False

    def advice_text(self):
        a = self.advice
        if a.action is Action.PRESS:
            retry = '（复按）' if self._attempts.get(a.cell) else ''
            return f'请按压 {fmt(a.cell)}{retry}'
        if a.action is Action.MOVE:
            return f'请抬高并移动到 {fmt(a.cell)}（不按压）'
        if a.action is Action.DONE:
            return f'完成：已验证最短路，长度 {len(a.path) - 1} 步'
        if a.action is Action.NO_PATH:
            return '结束：起终点之间没有可通行路径'
        return '结束：待确认格挡住了全部最短候选，最短性未验证'


def fmt(cell):
    """界面用的格子编号：从 1 开始的行、列。"""
    return f'第{cell[0] + 1}行第{cell[1] + 1}列'
