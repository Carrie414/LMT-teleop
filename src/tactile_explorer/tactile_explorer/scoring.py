"""百分制总分：速度 75，按压次数 25。

满分标准是这张地图的最快走法：事先知道布局，直接沿最快的可走路线逐格按过去。玩家不知道布局，按到软格就会超出标准，
所以一直照推荐走一般拿不到满分。
  速度：超过标准用时 10% 以内不扣分，之后均匀减分，到时间上限为 0 分
  按压：每超出标准次数一次，均匀减分，按满全部 24 格为 0 分
路线长短和无效按压不单独扣分，代价已体现在用时和次数里。
"""
from dataclasses import asdict, dataclass

from .planner import N
from .route_planner import Times, best_run

SPEED, PRESSES = 75, 25
GRACE = 0.10              # 用时超过标准多少以内不扣分
FULL_SCAN = N * N - 1     # 除起点外全部按一遍


@dataclass(frozen=True)
class Reference:
    presses: int      # 标准按压次数
    seconds: float    # 标准用时

    @classmethod
    def of(cls, board, times=Times()):
        return cls(*best_run(board, times))


@dataclass(frozen=True)
class Score:
    speed: float
    presses: float

    @property
    def total(self):
        return round(self.speed + self.presses)

    def to_dict(self):
        return {**{k: round(v, 1) for k, v in asdict(self).items()}, 'total': self.total}


def _fade(value, full, zero):
    """value <= full 得 1，之后均匀下降，到 zero 为 0。"""
    if value <= full:
        return 1.0
    return max(0.0, (zero - value) / (zero - full)) if zero > full else 0.0


def score(seconds, presses, reference, limit):
    """只对成功到达的一局计分，由调用者判断。limit：本局的时间上限。"""
    if seconds <= 0 or presses <= 0:
        raise ValueError('用时和按压次数必须 > 0')
    return Score(SPEED * _fade(seconds, reference.seconds * (1 + GRACE), limit),
                 PRESSES * _fade(presses, reference.presses, FULL_SCAN))
