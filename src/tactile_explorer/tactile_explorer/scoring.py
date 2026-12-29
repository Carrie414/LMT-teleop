"""百分制总分（方案 v3 第 4 页）：速度 60，按压次数 20，操作质量 20。路线长短不单独计分。"""
from dataclasses import asdict, dataclass

from .route_planner import Times, reference_run

SPEED, PRESSES, QUALITY = 60, 20, 20
TIME_ALLOWANCE = 1.2      # T0 = 推荐规则的预计总用时 × 1.2
INVALID_PENALTY = 2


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
    quality: float

    @property
    def total(self):
        return round(self.speed + self.presses + self.quality)

    def to_dict(self):
        return {**{k: round(v, 1) for k, v in asdict(self).items()}, 'total': self.total}


def score(seconds, presses, invalid, reference):
    """只对成功到达且没有保护中止的一局计分，由调用者判断。"""
    if seconds <= 0 or presses <= 0:
        raise ValueError('用时和按压次数必须 > 0')
    return Score(SPEED * min(1.0, reference.seconds / seconds),
                 PRESSES * min(1.0, reference.presses / presses),
                 max(0.0, QUALITY - INVALID_PENALTY * invalid))
