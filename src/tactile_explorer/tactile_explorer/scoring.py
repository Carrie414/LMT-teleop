"""百分制总分：速度 75，按压次数 25。路线长短不单独计分。

无效按压不另外扣分，代价已体现在用时和次数里。去掉早期方案的“操作质量 20 分”后，其余两项按原来的 3:1 放大到 100 分。
"""
from dataclasses import asdict, dataclass

from .route_planner import Times, reference_run

SPEED, PRESSES = 75, 25
TIME_ALLOWANCE = 1.2      # T0 = 推荐规则的预计总用时 × 1.2


@dataclass(frozen=True)
class Reference:
    presses: int      # N0
    seconds: float    # T0

    @classmethod
    def of(cls, board, times=Times()):
        n, t, _ = reference_run(board, times)
        return cls(n, t * TIME_ALLOWANCE)


@dataclass(frozen=True)
class Score:
    speed: float
    presses: float

    @property
    def total(self):
        return round(self.speed + self.presses)

    def to_dict(self):
        return {**{k: round(v, 1) for k, v in asdict(self).items()}, 'total': self.total}


def score(seconds, presses, reference):
    """只对成功到达的一局计分，由调用者判断。"""
    if seconds <= 0 or presses <= 0:
        raise ValueError('用时和按压次数必须 > 0')
    return Score(SPEED * min(1.0, reference.seconds / seconds),
                 PRESSES * min(1.0, reference.presses / presses))
