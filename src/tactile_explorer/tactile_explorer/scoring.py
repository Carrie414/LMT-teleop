"""时间效率评分：得分 = 100 × min(1, 理想用时 / 实际用时)。

理想用时：事先知道真实布局，沿最短可通行路线逐格按过去，小车同时跟进，不按错也不重复。每张地图单独计算。
按压次数、无效次数和路线长度只作统计，代价已经包含在实际用时里。

本模块读取真值地图，只能由记录和核验端调用，不能传给在线推荐（route_planner、session）。
"""
from dataclasses import dataclass

from .planner import N
from .route_planner import Times, all_routes

SCORING_VERSION = 'time_efficiency_v1'


@dataclass(frozen=True)
class Reference:
    path: tuple      # 最短可通行路线，含起点和终点
    length: int      # 步数
    presses: int     # 理想按压次数：除起点外每格一次
    seconds: float   # 理想完成时间


def simulate_route(route, times):
    """沿一条全是硬格的路线逐格按过去要多久。小车与探头同时动：一格确认之后、前一格已到达，才开进去。"""
    confirmed = arrived = 0.0
    for a, b in zip(route, route[1:]):
        confirmed += abs(a[0] - b[0]) * times.travel + abs(a[1] - b[1]) * times.travel + times.press
        arrived = max(arrived, confirmed) + times.car
    return arrived


def optimal_reference(board, times=Times()):
    """真实地图上的最短路线基准。等长的最短路线有多条时，取模拟用时最短的一条。"""
    length = board.shortest_length()
    if length < 0:
        raise ValueError(f'{board.name} 没有可走的路线')
    routes, member, _ = all_routes(board.start, board.goal)
    blocked = [r * N + c for r in range(N) for c in range(N) if board.is_blocked((r, c))]
    fits = (member.sum(1) == length + 1) & ~member[:, blocked].any(1)
    seconds, path = min((simulate_route(routes[i], times), routes[i]) for i in fits.nonzero()[0])
    return Reference(path, length, length, seconds)


def time_score(actual, optimal):
    """百分制，1 位小数。只对安全到达终点的一局计分，由调用者判断。"""
    if not (actual > 0 and optimal > 0):
        raise ValueError('用时必须 > 0')
    return round(100 * min(1.0, optimal / actual), 1)
