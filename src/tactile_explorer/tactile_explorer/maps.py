"""实验板布局：每格是哪种材料。只用于搭板、仿真从端和实验后核验，不输入规划器。

三样东西分开：
  材料布置  Board.materials，H 硬 / M 中 / S 软
  通行掩码  Board.rows，0 可通行、1 阻断。只有硬格可通行
  路线角色  起点、终点，以及由掩码算出的最短路线；不写进材料里

旧记录只有 0/1：读入时 1 当作软格。
"""
import random

from .planner import BLOCKED, Cell, N, bfs

HARD, MEDIUM, SOFT = 'H', 'M', 'S'
MATERIAL_CELL = {HARD: Cell.HARD, MEDIUM: Cell.MEDIUM, SOFT: Cell.SOFT}
MATERIAL_LABEL = {HARD: 'hard', MEDIUM: 'medium', SOFT: 'soft'}   # 标定表、采集记录里的写法
MATERIAL_WORD = {HARD: '硬', MEDIUM: '中', SOFT: '软'}
OLD_CODES = {'0': HARD, '1': SOFT}
MEDIUM_SHARE = 0.4      # 随机图里中等格占阻断格的比例：6/8/10 格中分别有 2/3/4 格

# 第 0 行在上，第 0 列在左
MAPS = {
    1: ('HSHHH', 'HHHSH', 'HSHSH', 'HSSSH', 'HHHHH'),     # 旧的软硬二分类地图，只作历史对照
    2: ('HHHMS', 'HMHHH', 'HHSMH', 'HSHHH', 'HHHSH'),     # 首选搭板和复现布局：18 硬、3 中、4 软
}


class Board:
    """一种布局：材料 + 起点 + 终点。rows 用 H/M/S，也接受旧的 0/1。"""

    def __init__(self, rows, start=(0, 0), goal=(N - 1, N - 1), name=''):
        rows = [''.join(OLD_CODES.get(v, v) for v in str(r)) for r in rows]
        if len(rows) != N or any(len(r) != N or set(r) - set(MATERIAL_CELL) for r in rows):
            raise ValueError(f'地图必须是 {N} 行、每行 {N} 个 H/M/S（旧格式为 0/1）')
        self.materials, self.start, self.goal, self.name = tuple(rows), tuple(start), tuple(goal), name
        self.rows = tuple(''.join('0' if v == HARD else '1' for v in r) for r in rows)
        if self.is_blocked(self.start) or self.is_blocked(self.goal):
            raise ValueError('起点和终点必须是硬格')

    def material(self, cell):
        return self.materials[cell[0]][cell[1]]

    def is_blocked(self, cell):
        """不能通行：软或中。"""
        return self.material(cell) != HARD

    def count(self, material):
        return sum(r.count(material) for r in self.materials)

    def near_hard(self, cell):
        """阻断格四周是否紧邻硬格。"""
        return self.is_blocked(cell) and any(
            0 <= cell[0] + r < N and 0 <= cell[1] + c < N and not self.is_blocked((cell[0] + r, cell[1] + c))
            for r, c in ((0, 1), (1, 0), (0, -1), (-1, 0)))

    def rotated(self, quarter_turns=1, swap=False):
        """整块板顺时针旋转 quarter_turns × 90°，swap = 交换起终点。"""
        rows, start, goal = self.materials, self.start, self.goal
        for _ in range(quarter_turns % 4):
            rows = tuple(''.join(col) for col in zip(*rows[::-1]))
            start, goal = (start[1], N - 1 - start[0]), (goal[1], N - 1 - goal[0])
        if swap:
            start, goal = goal, start
        return Board(rows, start, goal,
                     f'{self.name}_r{quarter_turns % 4 * 90}{"_swap" if swap else ""}')

    def shortest_length(self):
        """真实最短路长度；无路返回 -1。"""
        return bfs(self.start, lambda c: not self.is_blocked(c)).get(self.goal, -1)

    def as_text(self):
        """mock_follower 的 --board_map 格式。"""
        return '/'.join(self.materials)


def load_board(map_id, quarter_turns=0, swap=False):
    return Board(MAPS[int(map_id)], name=f'map{map_id}').rotated(quarter_turns, swap)


def medium_count(n_blocked, share=MEDIUM_SHARE):
    if not 0 <= share <= 1:
        raise ValueError('中等格比例应在 0–1 之间')
    return int(n_blocked * share + 0.5)


def random_board(seed, n_blocked=8, n_medium=0):
    """随机可解地图，起终点在对角。同一个 seed 和 n_blocked 的通行掩码不受 n_medium 影响。"""
    rng = random.Random(seed)
    cells = [(r, c) for r in range(N) for c in range(N) if (r, c) not in ((0, 0), (N - 1, N - 1))]
    while True:
        blocked = rng.sample(cells, n_blocked)
        medium = set(blocked[:n_medium])       # sample 的顺序本身是随机的
        board = Board([''.join(MEDIUM if (r, c) in medium else SOFT if (r, c) in blocked else HARD for c in range(N))
                       for r in range(N)], name=f'random{seed}')
        if board.shortest_length() >= 0:
            return board


def make_board(name, seed=0, n_blocked=None, quarter_turns=0, swap=False, medium_share=MEDIUM_SHARE, n_soft=None):
    """name：固定地图编号，或 'random'（由 seed 和格数决定，相同参数得到同一张）。

    n_blocked：不可通行的格数，其中 medium_share 是中等，其余是软；默认 8。
    n_soft：旧参数，含义不变：全部阻断格都是软格，没有中等格。不能与 n_blocked 同时给出。
    """
    if str(name) == 'random':
        if n_soft is not None and n_blocked is not None:
            raise ValueError('n_soft 是旧参数（全部为软格），不能与 n_blocked 同时使用')
        n = int(next((v for v in (n_soft, n_blocked) if v is not None), 8))
        if not 1 <= n <= 15:
            raise ValueError('随机地图的不可通行格数应在 1–15 之间')
        medium = 0 if n_soft is not None else medium_count(n, medium_share)
        board = random_board(int(seed), n, medium)
        label = f'random{seed}_soft{n}' if n_soft is not None else f'random{seed}_b{n}m{medium}'
        return Board(board.materials, name=label).rotated(quarter_turns, swap)
    if int(name) not in MAPS:
        raise ValueError(f'没有地图 {name}，可选 {sorted(MAPS)} 或 random')
    return load_board(name, quarter_turns, swap)


def verify_run(board, planner_cells, car_trail, reached):
    """新规则的核验：返回 (是否安全到达, 误通行格列表, 误封锁格列表)。不要求最短。"""
    _, false_pass, false_block = verify(board, planner_cells, ())
    # 走过之后才改判为不可通行的格子也算误通行
    false_pass = sorted({*false_pass, *(tuple(c) for c in car_trail if board.is_blocked(c))})
    ok = reached and tuple(car_trail[-1]) == board.goal and not any(board.is_blocked(c) for c in car_trail)
    return ok, false_pass, false_block


def verify(board, planner_cells, path):
    """实验后核验：返回 (最短路是否正确, 误通行格列表, 误封锁格列表)。"""
    false_pass = [c for c, s in planner_cells.items() if s is Cell.HARD and board.is_blocked(c)]
    false_block = [c for c, s in planner_cells.items() if s in BLOCKED and not board.is_blocked(c)]
    ok = bool(path) and not any(board.is_blocked(c) for c in path) and len(path) - 1 == board.shortest_length()
    return ok, sorted(false_pass), sorted(false_block)


def wrong_material(board, planner_cells):
    """中和软认错的格子。都不能通行，不影响核验结论，单独列出。"""
    return sorted(c for c, s in planner_cells.items() if s in BLOCKED and board.is_blocked(c)
                  and s is not MATERIAL_CELL[board.material(c)])
