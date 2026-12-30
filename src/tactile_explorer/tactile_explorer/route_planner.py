"""最快路线推荐（方案 v4 第 5 页）。

  1. 开局列出起点到终点所有不重复经过格子的路线；测到软格或待确认格，移除经过它的路线
  2. 每条路线估算剩余用时 = 未知格 × 每次按压 + 步数 × 小车每步 + 探头移动
  3. 首选用时最短的路线；并列时选所含格子在其他快路线中出现最多的一条，遇到软格更容易改道
  4. 推荐首选路线上离探头最近的未知格，另给最多两条“下一格不同”的备选

目标是尽快到达，不要求路线最短。本文件不依赖 ROS，也不读取真值地图。
"""
from dataclasses import dataclass
from functools import lru_cache

import numpy as np

from .planner import Cell, DIRECTIONS, N, shortest_path

NEAR_FASTEST = 2.0  # 秒；与最快路线相差不到这么多的路线都算“快路线”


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
    seconds: float   # 估算的剩余用时
    unknown: int     # 路线上还有几格没测


@lru_cache(maxsize=16)
def all_routes(start, goal):
    """返回 (路线列表, 路线×格子 的布尔矩阵, 每条路线的步数)。"""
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
    return routes, member, member.sum(1) - 1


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
        self._routes, self._member, self._steps = all_routes(start, goal)

    def is_hard(self, cell):
        return self.cells[cell] is Cell.HARD

    def hard_path(self, source=None):
        """沿已确认硬格从 source（默认起点）到终点的最短路；没有则返回 None。"""
        source = source or self.start
        return shortest_path(source, self.goal, lambda c: self.is_hard(c) or c == source)

    def options(self, probe, limit=3):
        """按预计用时排序的建议。没有可走的路线时返回空列表。

        只剩经过待确认格的路线时，把还能补测的待确认格当作未知格。
        """
        state = np.array([self.cells[(r, c)].value for r in range(N) for c in range(N)])
        blocked = (state == Cell.SOFT.value) | (state == Cell.PENDING.value)
        alive = ~self._member[:, blocked].any(1)
        if not alive.any():
            dead = [r * N + c for r, c in self.exhausted]
            blocked = state == Cell.SOFT.value
            blocked[dead] = True
            alive = ~self._member[:, blocked].any(1)
            if not alive.any():
                return []
        index = np.flatnonzero(alive)
        member = self._member[index]
        todo = member & (state != Cell.HARD.value)
        count = todo.sum(1)
        rows, cols = np.divmod(np.arange(N * N), N)
        distance = np.hypot(rows - probe[0], cols - probe[1])
        reach = np.where(todo, distance, np.inf)
        nearest = reach.argmin(1)
        first = np.where(count > 0, reach.min(1), 0.0)
        t = self.times
        # 探头用时按“先到最近的未知格，再逐格相邻移动”估算
        seconds = count * t.press + self._steps[index] * t.car + (first + np.maximum(count - 1, 0)) * t.travel
        near = seconds <= seconds.min() + NEAR_FASTEST
        shared = member[near].mean(0)
        flexible = (member * shared).sum(1)
        order = np.lexsort((index, -flexible.round(9), seconds.round(9)))
        found, used = [], set()
        for i in order:
            if count[i] == 0 or nearest[i] in used:
                continue
            used.add(nearest[i])
            found.append(Option(tuple(int(v) for v in divmod(nearest[i], N)), self._routes[index[i]],
                                float(seconds[i]), int(count[i])))
            if len(found) == limit:
                break
        return found


def reference_run(board, times=Times()):
    """判断全对、每次都按首选时的（按压次数, 预计总用时, 小车步数）。评分的参考值，只在评估端使用。"""
    planner, probe, presses, travel = RoutePlanner(board.start, board.goal, times), board.start, 0, 0.0
    while True:
        path = planner.hard_path()
        if path:
            steps = len(path) - 1
            return presses, presses * times.press + travel * times.travel + steps * times.car, steps
        options = planner.options(probe, limit=1)
        if not options:
            raise ValueError(f'{board.name} 没有可走的路线')
        cell = options[0].cell
        travel += float(np.hypot(cell[0] - probe[0], cell[1] - probe[1]))
        presses, probe = presses + 1, cell
        planner.cells[cell] = Cell.SOFT if board.is_soft(cell) else Cell.HARD
