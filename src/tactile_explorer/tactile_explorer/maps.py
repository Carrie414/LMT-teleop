"""实验板真值地图。只用于搭板、离线实验、仿真从端和实验后核验，不输入规划器。"""
import random

from .planner import Cell, N, bfs

# 0 = 硬，1 = 软；第 0 行在上，第 0 列在左
MAPS = {
    1: ('01000', '00010', '01010', '01110', '00000'),
    2: ('00011', '01000', '00110', '01000', '00010'),
}


class Board:
    """一种布局：地图 + 起点 + 终点。"""

    def __init__(self, rows, start=(0, 0), goal=(N - 1, N - 1), name=''):
        rows = [str(r) for r in rows]
        if len(rows) != N or any(len(r) != N or set(r) - {'0', '1'} for r in rows):
            raise ValueError(f'地图必须是 {N} 行、每行 {N} 个 0/1')
        self.rows, self.start, self.goal, self.name = tuple(rows), tuple(start), tuple(goal), name
        if self.is_soft(self.start) or self.is_soft(self.goal):
            raise ValueError('起点和终点必须是硬格')

    def is_soft(self, cell):
        return self.rows[cell[0]][cell[1]] == '1'

    def near_hard(self, cell):
        """软格四周是否紧邻硬格。"""
        return self.is_soft(cell) and any(
            0 <= cell[0] + r < N and 0 <= cell[1] + c < N and not self.is_soft((cell[0] + r, cell[1] + c))
            for r, c in ((0, 1), (1, 0), (0, -1), (-1, 0)))

    def rotated(self, quarter_turns=1, swap=False):
        """整块板顺时针旋转 quarter_turns × 90°，swap = 交换起终点。"""
        rows, start, goal = self.rows, self.start, self.goal
        for _ in range(quarter_turns % 4):
            rows = tuple(''.join(col) for col in zip(*rows[::-1]))
            start, goal = (start[1], N - 1 - start[0]), (goal[1], N - 1 - goal[0])
        if swap:
            start, goal = goal, start
        return Board(rows, start, goal,
                     f'{self.name}_r{quarter_turns % 4 * 90}{"_swap" if swap else ""}')

    def shortest_length(self):
        """真实最短路长度；无路返回 -1。"""
        return bfs(self.start, lambda c: not self.is_soft(c)).get(self.goal, -1)

    def as_text(self):
        """mock_follower 的 --board_map 格式。"""
        return '/'.join(self.rows)


def load_board(map_id, quarter_turns=0, swap=False):
    return Board(MAPS[int(map_id)], name=f'map{map_id}').rotated(quarter_turns, swap)


def random_board(seed, n_soft=8):
    """随机可解地图，起终点在对角。"""
    rng = random.Random(seed)
    cells = [(r, c) for r in range(N) for c in range(N) if (r, c) not in ((0, 0), (N - 1, N - 1))]
    while True:
        soft = set(rng.sample(cells, n_soft))
        board = Board([''.join('1' if (r, c) in soft else '0' for c in range(N)) for r in range(N)],
                      name=f'random{seed}')
        if board.shortest_length() >= 0:
            return board


def make_board(name, seed=0, n_soft=8, quarter_turns=0, swap=False):
    """name：固定地图编号，或 'random'（由 seed 和软格数决定，相同参数得到同一张）。"""
    if str(name) == 'random':
        if not 1 <= int(n_soft) <= 15:
            raise ValueError('随机地图的软格数应在 1–15 之间')
        board = random_board(int(seed), int(n_soft))
        return Board(board.rows, name=f'random{seed}_soft{n_soft}').rotated(quarter_turns, swap)
    if int(name) not in MAPS:
        raise ValueError(f'没有地图 {name}，可选 {sorted(MAPS)} 或 random')
    return load_board(name, quarter_turns, swap)


def verify_run(board, planner_cells, car_trail, reached):
    """新规则的核验：返回 (是否安全到达, 误通行格列表, 误封锁格列表)。不要求最短。"""
    _, false_pass, false_block = verify(board, planner_cells, ())
    # 走过之后才改判为软的格子也算误通行
    false_pass = sorted({*false_pass, *(tuple(c) for c in car_trail if board.is_soft(c))})
    ok = reached and tuple(car_trail[-1]) == board.goal and not any(board.is_soft(c) for c in car_trail)
    return ok, false_pass, false_block


def verify(board, planner_cells, path):
    """实验后核验：返回 (最短路是否正确, 误通行格列表, 误封锁格列表)。"""
    false_pass = [c for c, s in planner_cells.items() if s is Cell.HARD and board.is_soft(c)]
    false_block = [c for c, s in planner_cells.items() if s is Cell.SOFT and not board.is_soft(c)]
    ok = bool(path) and not any(board.is_soft(c) for c in path) and len(path) - 1 == board.shortest_length()
    return ok, sorted(false_pass), sorted(false_block)
