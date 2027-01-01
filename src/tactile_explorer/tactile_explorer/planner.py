"""路径推荐：根据已确认的软硬信息，给出下一步“移动一格”或“按压一格”的建议。

规则（方案第 2 节）：
  * 起点已知可通行，终点需要按压；只允许上下左右移动
  * 未知格暂视为可通、确认的软格和中等格排除，用 BFS 求“乐观最短长度”，收集每条最短路上的首个未知格
  * 先选“走到按压位置所需硬格步数”最少的候选，再按策略 A0 / A1 / A2 排序
  * 已确认硬格组成的最短路长度 == 乐观最短长度时，最短路得到验证

待确认格（复按后仍无法判定）：计算乐观长度时按“可能可通”处理，但不推荐按压、也不能当硬格走。
如果它挡住了全部最短候选，结论是“最短性未验证”，不会误报成功。

本文件不依赖 ROS，也不读取真值地图。
"""
from collections import deque
from dataclasses import dataclass
from enum import Enum

N = 5
RIGHT, DOWN, LEFT, UP = (0, 1), (1, 0), (0, -1), (-1, 0)
DIRECTIONS = (RIGHT, DOWN, LEFT, UP)  # A0 的固定顺序，也是其他策略的最终平局规则
DIRECTION_NAMES = {RIGHT: '右', DOWN: '下', LEFT: '左', UP: '上'}
POLICIES = ('A0', 'A1', 'A2')


class Cell(Enum):
    UNKNOWN = 0
    HARD = 1
    SOFT = 2
    PENDING = 3  # 待确认
    MEDIUM = 4   # 中等：有效的材料类别，和软一样不能通行；不是“不确定”


BLOCKED = (Cell.SOFT, Cell.MEDIUM)     # 已确认不能通行


class Action(Enum):
    PRESS = 'press'            # 按压相邻格
    MOVE = 'move'              # 沿已知硬格移动一格（不按压）
    DONE = 'done'              # 最短路已验证
    NO_PATH = 'no_path'        # 乐观图也不连通：无路
    UNVERIFIED = 'unverified'  # 待确认格挡住全部最短候选：最短性未验证


FINISHED = (Action.DONE, Action.NO_PATH, Action.UNVERIFIED)


@dataclass(frozen=True)
class Advice:
    action: Action
    cell: tuple = None        # PRESS / MOVE 的目标格
    path: tuple = ()          # DONE 时为已验证的最短路
    optimistic_length: int = -1


def bfs(source, passable):
    """返回 {格: 步数}。source 本身总是可通行。"""
    dist = {source: 0}
    queue = deque([source])
    while queue:
        r, c = queue.popleft()
        for dr, dc in DIRECTIONS:
            nxt = (r + dr, c + dc)
            if 0 <= nxt[0] < N and 0 <= nxt[1] < N and nxt not in dist and passable(nxt):
                dist[nxt] = dist[(r, c)] + 1
                queue.append(nxt)
    return dist


def shortest_path(source, target, passable):
    """返回从 source 到 target 的一条最短路（含两端）；不可达返回 None。"""
    if not passable(target):  # bfs 默认起点可通行，这里的起点是 target，要单独检查
        return None
    dist = bfs(target, passable)
    if source not in dist:
        return None
    path = [source]
    while path[-1] != target:
        r, c = path[-1]
        for dr, dc in DIRECTIONS:
            nxt = (r + dr, c + dc)
            if dist.get(nxt, -1) == dist[(r, c)] - 1:
                path.append(nxt)
                break
    return path


class Planner:
    def __init__(self, start, goal, policy='A0'):
        if policy not in POLICIES:
            raise ValueError(f'未知策略 {policy}，可选 {POLICIES}')
        for name, cell in (('起点', start), ('终点', goal)):
            if not (0 <= cell[0] < N and 0 <= cell[1] < N):
                raise ValueError(f'{name} {cell} 不在 {N}×{N} 网格内')
        if tuple(start) == tuple(goal):
            raise ValueError('起点和终点不能相同')
        self.start, self.goal, self.policy = tuple(start), tuple(goal), policy
        self.cells = {(r, c): Cell.UNKNOWN for r in range(N) for c in range(N)}
        self.cells[self.start] = Cell.HARD
        self.position = self.start
        self.last_direction = None  # 上一次成功探测的前进方向（A1 用）

    # ---- 地图更新 ----
    def moved_to(self, cell):
        """操作者已移动到相邻的已知硬格。"""
        cell = tuple(cell)
        if self.cells[cell] is not Cell.HARD:
            raise ValueError(f'{cell} 不是已确认硬格，不能移动过去')
        if abs(cell[0] - self.position[0]) + abs(cell[1] - self.position[1]) != 1:
            raise ValueError(f'{cell} 与当前位置 {self.position} 不相邻')
        self.position = cell

    def record(self, cell, result):
        """记录一次按压的最终判定。相邻格判为硬时，当前位置前进到该格。

        操作者没有按建议、按了不相邻的格子时，只更新地图，不改变当前位置。
        """
        cell = tuple(cell)
        self.cells[cell] = result
        direction = (cell[0] - self.position[0], cell[1] - self.position[1])
        if result is Cell.HARD and direction in DIRECTIONS:
            self.position = cell
            self.last_direction = direction

    # ---- 推荐 ----
    def _optimistic(self, cell):
        return self.cells[cell] not in BLOCKED

    def _hard(self, cell):
        return self.cells[cell] is Cell.HARD

    def candidates(self):
        """乐观最短路上的首个非硬格。返回 (乐观长度, [(按压位置, 目标格, 方向)], 是否遇到待确认格)。"""
        from_start = bfs(self.start, self._optimistic)
        if self.goal not in from_start:
            return -1, [], False
        to_goal = bfs(self.goal, self._optimistic)
        length = from_start[self.goal]
        found, pending = [], False
        seen, queue = {self.start}, deque([self.start])
        while queue:
            cell = queue.popleft()
            for d in DIRECTIONS:
                nxt = (cell[0] + d[0], cell[1] + d[1])
                on_shortest = (nxt in from_start and nxt in to_goal
                               and from_start[nxt] == from_start[cell] + 1
                               and from_start[nxt] + to_goal[nxt] == length)
                if not on_shortest:
                    continue
                state = self.cells[nxt]
                if state is Cell.UNKNOWN:
                    found.append((cell, nxt, d))
                elif state is Cell.PENDING:
                    pending = True
                elif nxt not in seen:
                    seen.add(nxt)
                    queue.append(nxt)
        return length, found, pending

    def _policy_key(self, candidate):
        stand, cell, direction = candidate
        fixed = (DIRECTIONS.index(direction), stand)
        if self.policy == 'A1':
            return (direction != self.last_direction,) + fixed
        if self.policy == 'A2':
            return ((cell[0] - self.goal[0]) ** 2 + (cell[1] - self.goal[1]) ** 2,) + fixed
        return fixed

    def advise(self):
        """给出下一步建议。不改变内部状态，可以反复调用。"""
        length, found, _ = self.candidates()
        if length < 0:
            return Advice(Action.NO_PATH)
        path = shortest_path(self.start, self.goal, self._hard)
        if path is not None and len(path) - 1 == length:
            return Advice(Action.DONE, path=tuple(path), optimistic_length=length)
        if not found:
            return Advice(Action.UNVERIFIED, optimistic_length=length)
        reach = bfs(self.position, self._hard)
        found = [c for c in found if c[0] in reach]
        nearest = min(reach[c[0]] for c in found)
        stand, cell, _ = min((c for c in found if reach[c[0]] == nearest), key=self._policy_key)
        if stand == self.position:
            return Advice(Action.PRESS, cell, optimistic_length=length)
        step = shortest_path(self.position, stand, self._hard)[1]
        return Advice(Action.MOVE, step, optimistic_length=length)
