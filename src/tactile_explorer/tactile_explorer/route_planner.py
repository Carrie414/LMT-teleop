"""最快路线推荐（方案 v6 第 5 页）。

  1. 开局列出起点到终点所有不重复经过格子的路线；测到软格、中等格或待确认格，移除经过它的路线
  2. 每条路线按时间推演一遍，估算剩余用时（假设路线上的未知格都是硬格）：
     探头每次去按离它最近的未知格；小车同时从当前位置沿已确认的硬格前进，换路线时只退回到岔路口
  3. 首选用时最短的路线；并列时选所含格子在其他快路线中出现最多的一条，遇到软格更容易改道
  4. 推荐首选路线上离探头最近的未知格，另给最多两条“下一格不同”的备选

目标是尽快到达，不要求路线最短。本文件不依赖 ROS，也不读取真值地图。
"""
from dataclasses import dataclass, replace
from functools import lru_cache

import numpy as np

from .planner import BLOCKED, Cell, DIRECTIONS, N, bfs, shortest_path

NEAR_FASTEST = 2.0  # 秒；与最快路线相差不到这么多的路线都算“快路线”
_ROWS, _COLS = np.divmod(np.arange(N * N), N)
_BLOCKED = [c.value for c in BLOCKED]
DISTANCE = np.hypot(_ROWS[:, None] - _ROWS, _COLS[:, None] - _COLS)   # 格心距离，单位：格


def _blocked(state):
    return np.isin(state, _BLOCKED)


@dataclass(frozen=True)
class Times:
    """估算用时的初值 (s)，预演后换成实测值。"""
    press: float = 4.0   # 每次按压，从到位到抬起
    car: float = 0.5     # 小车每步
    travel: float = 0.8  # 探头每移动一格

    def __post_init__(self):
        if min(self.press, self.car, self.travel) <= 0:
            raise ValueError('用时参数必须 > 0')


@dataclass(frozen=True)
class Option:
    cell: tuple      # 建议按的格子
    route: tuple     # 对应的路线
    seconds: float   # 若不再遇到软格，小车到达终点还要多久
    unknown: int     # 路线上还有几格没测


    @property
    def steps(self):
        return len(self.route) - 1


@dataclass(frozen=True)
class RouteStats:
    """候选路线数量，只显示和记录，不影响推荐。"""
    total: int                   # 起点到终点的全部路线
    remaining: int               # 不经过软格和中等格的路线；未知格和待确认格仍算可能
    active: int                  # 实际参与推荐的路线（按待确认格的规则再筛一遍）
    verified: int                # 全部格子都已确认为硬的路线
    newly_eliminated: int = 0    # 最近一次按压新排除的
    restored: int = 0            # 最近一次按压因纠错而恢复的

    @property
    def eliminated(self):
        return self.total - self.remaining

    def to_dict(self):
        return dict(total_routes=self.total, remaining_routes=self.remaining, eliminated_routes=self.eliminated,
                    active_routes=self.active, verified_routes=self.verified,
                    newly_eliminated_routes=self.newly_eliminated, restored_routes=self.restored)


@lru_cache(maxsize=16)
def all_routes(start, goal):
    """返回 (路线列表, 路线×格子 的布尔矩阵, 每条路线依次经过的格子编号，用 -1 补齐)。"""
    routes, path, seen = [], [start], {start}

    def walk(cell):
        if cell == goal:
            routes.append(tuple(path))
            return
        for dr, dc in DIRECTIONS:
            nxt = (cell[0] + dr, cell[1] + dc)
            if 0 <= nxt[0] < N and 0 <= nxt[1] < N and nxt not in seen:
                seen.add(nxt)
                path.append(nxt)
                walk(nxt)
                path.pop()
                seen.discard(nxt)

    walk(start)
    member = np.zeros((len(routes), N * N), bool)
    for i, route in enumerate(routes):
        member[i, [r * N + c for r, c in route]] = True
    member.setflags(write=False)
    sequence = np.full((len(routes), member.sum(1).max()), -1)
    for i, route in enumerate(routes):
        sequence[i, :len(route)] = [r * N + c for r, c in route]
    sequence.setflags(write=False)
    return routes, member, sequence


class RoutePlanner:
    def __init__(self, start, goal, times=Times()):
        start, goal = tuple(start), tuple(goal)
        for name, cell in (('起点', start), ('终点', goal)):
            if not (0 <= cell[0] < N and 0 <= cell[1] < N):
                raise ValueError(f'{name} {cell} 不在 {N}×{N} 网格内')
        if start == goal:
            raise ValueError('起点和终点不能相同')
        self.start, self.goal, self.times = start, goal, times
        self.cells = {(r, c): Cell.UNKNOWN for r in range(N) for c in range(N)}
        self.cells[start] = Cell.HARD
        self.exhausted = set()  # 额外补测后仍不能确认的格子，不再推荐
        self._routes, self._member, self._sequence = all_routes(start, goal)
        self._stats_key, self._stats, self._possible = None, None, None

    def is_hard(self, cell):
        return self.cells[cell] is Cell.HARD

    def hard_path(self, source=None):
        """沿已确认硬格从 source（默认起点）到终点的最短路；没有则返回 None。"""
        source = source or self.start
        return shortest_path(source, self.goal, lambda c: self.is_hard(c) or c == source)

    def _estimate(self, state, index, probe, car):
        """推演 index 里的每条路线。返回 (剩余用时, 第一个要按的格子编号, 未知格数)。"""
        t, n, rows_ = self.times, len(index), np.arange(len(index))
        todo = self._member[index] & (state != Cell.HARD.value)
        count = todo.sum(1)
        at = np.full(n, probe[0] * N + probe[1])      # 探头位置
        clock = np.zeros(n)
        ready = np.zeros((n, N * N))                  # 每个格子何时确认为硬；已确认的为 0
        first = np.full(n, -1)
        while todo.any():
            distance = np.where(todo, DISTANCE[at], np.inf)
            cell, busy = distance.argmin(1), todo.any(1)
            clock[busy] += distance[rows_, cell][busy] * t.travel + t.press
            ready[rows_[busy], cell[busy]] = clock[busy]
            todo[rows_[busy], cell[busy]] = False
            first = np.where((first < 0) & busy, cell, first)
            at = np.where(busy, cell, at)
        # 小车从当前位置沿已确认硬格直接开过去所需的时间（包括折返）
        direct = np.full(N * N + 1, np.inf)
        for (r, c), steps in bfs(car, self.is_hard).items():
            direct[r * N + c] = steps * t.car
        arrive = np.full(n, np.inf)                   # 小车到达路线上当前这一格的最早时刻
        joined = np.ones(n, bool)                     # 路线从起点到这一格是否全部已确认
        for cells in self._sequence[index].T:
            on = cells >= 0
            joined &= ~on | (ready[rows_, cells] == 0)
            step = np.maximum(arrive, ready[rows_, cells]) + t.car   # 确认之后才能开进去
            # 小车只能在“从起点起连续确认”的一段上接入新路线，也就是退回到岔路口，不必回起点
            arrive = np.where(on, np.where(joined, np.minimum(step, direct[cells]), step), arrive)
        return arrive, first, count

    def _state(self):
        return np.array([self.cells[(r, c)].value for r in range(N) for c in range(N)])

    def _without(self, blocked):
        return ~self._member[:, blocked].any(1)

    def _active(self, state):
        """参与推荐的路线：避开软格、中等格和待确认格；没有这样的路线时，还能补测的待确认格当作未知格。"""
        alive = self._without(_blocked(state) | (state == Cell.PENDING.value))
        if not alive.any():
            blocked = _blocked(state)
            blocked[[r * N + c for r, c in self.exhausted]] = True
            alive = self._without(blocked)
        return alive

    def stats(self):
        """更新并返回 RouteStats。每次按压后调用一次；地图没有变化时不重算，也不重复报告新排除的数量。"""
        state = self._state()
        key = (state.tobytes(), frozenset(self.exhausted))
        if key == self._stats_key:
            self._stats = replace(self._stats, newly_eliminated=0, restored=0)
            return self._stats
        before, possible = self._possible, self._without(_blocked(state))
        if before is None:
            before = np.ones(len(possible), bool)
        self._stats_key, self._possible = key, possible
        self._stats = RouteStats(len(possible), int(possible.sum()), int(self._active(state).sum()),
                                 int(self._without(state != Cell.HARD.value).sum()),
                                 int((before & ~possible).sum()), int((~before & possible).sum()))
        return self._stats

    def slowest(self):
        """整块板上最慢的一条路线从头走完要多久（逐格按压，全是硬格）。与真实布局无关。"""
        state = np.zeros(N * N, int)
        state[self.start[0] * N + self.start[1]] = Cell.HARD.value
        return float(self._estimate(state, np.arange(len(self._routes)), self.start, self.start)[0].max())

    def options(self, probe, car=None, limit=3):
        """按预计剩余用时排序的建议。probe、car：探头和小车现在的格子（car 默认在起点）。

        没有可走的路线时返回空列表。只剩经过待确认格的路线时，把还能补测的待确认格当作未知格。
        """
        state = self._state()
        alive = self._active(state)
        if not alive.any():
            return []
        index = np.flatnonzero(alive)
        seconds, first, count = self._estimate(state, index, probe, car or self.start)
        member = self._member[index]
        near = seconds <= seconds.min() + NEAR_FASTEST
        flexible = (member * member[near].mean(0)).sum(1)
        order = np.lexsort((index, -flexible.round(9), seconds.round(9)))
        found, used = [], set()
        for i in order:
            if count[i] == 0 or first[i] in used:
                continue
            used.add(first[i])
            found.append(Option(tuple(int(v) for v in divmod(first[i], N)), self._routes[index[i]],
                                float(seconds[i]), int(count[i])))
            if len(found) == limit:
                break
        return found


class CarSim:
    """离线推演小车：在给定的时间里沿首选路线上已确认的一段前进，需要时折返。规则与 session.py 相同。"""

    def __init__(self, planner):
        self.planner, self.cell, self._budget = planner, planner.start, 0.0

    def advance(self, route, seconds):
        p, goal = self.planner, self.planner.start
        for cell in route:
            if not p.is_hard(cell):
                break
            goal = cell
        path = shortest_path(self.cell, goal, p.is_hard)
        self._budget += seconds
        steps = min(int(self._budget / p.times.car + 1e-9), len(path) - 1)
        self.cell = path[steps]
        self._budget = self._budget - steps * p.times.car if steps < len(path) - 1 else 0.0

    def finish(self):
        """路线打通后开到终点还要多久。"""
        return (len(self.planner.hard_path(self.cell)) - 1) * self.planner.times.car
