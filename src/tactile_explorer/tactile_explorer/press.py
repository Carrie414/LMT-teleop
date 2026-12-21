"""单次按压：从（深度，法向力）数据流里切出一次按压，拟合表观刚度并判断软硬。

一次按压的过程：
  悬空 -> 法向力超过 contact_force：接触，此刻高度作为深度零点
       -> 达到 target_force 或 max_depth：加载结束，提示抬起
       -> 法向力低于 release_force：按压结束，给出结果
还没加载到位就抬起，算无效按压（计入总数，按低质量读数处理）。

单位：长度 mm，力 N，刚度 N/mm，速度 mm/s，时间 s。
"""
from dataclasses import asdict, dataclass, field
from enum import Enum

from .planner import Cell


@dataclass
class PressParams:
    contact_force: float = 0.5   # 判定接触的法向力
    release_force: float = 0.25  # 判定离开的法向力（小于 contact_force，避免在阈值附近反复切换）
    target_force: float = 5.0    # 目标力
    max_depth: float = 8.0       # 最大测量深度
    k_soft_max: float = 1.0      # 刚度 <= 它：软
    k_hard_min: float = 3.0      # 刚度 >= 它：硬；两者之间不确定
    min_depth_for_fit: float = 0.5   # 加载段深度变化小于它时不拟合（极硬，分辨率不够）
    min_samples: int = 10
    min_r2: float = 0.90
    max_speed: float = 60.0      # 加载平均速度上限，超过按低质量处理
    max_slip: float = 8.0        # 接触后允许的横向滑动

    def validate(self):
        if not 0 < self.release_force < self.contact_force < self.target_force:
            raise ValueError('需要 0 < release_force < contact_force < target_force')
        if not 0 < self.k_soft_max < self.k_hard_min:
            raise ValueError('需要 0 < k_soft_max < k_hard_min')
        if self.max_depth <= 0 or self.min_samples < 3:
            raise ValueError('max_depth 必须 > 0，min_samples 必须 >= 3')
        return self

    @classmethod
    def from_dict(cls, values):
        unknown = set(values) - set(cls.__dataclass_fields__)
        if unknown:
            raise ValueError(f'未知的按压参数：{sorted(unknown)}')
        return cls(**values).validate()

    def to_dict(self):
        return asdict(self)


@dataclass
class PressResult:
    verdict: Cell                 # HARD / SOFT / UNKNOWN（低质量或临界，需要复按）
    reason: str
    stiffness: float = None       # 拟合刚度；不能可靠拟合时为 None，不填虚假数值
    effective_stiffness: float = None  # 加载终点的 力 / 深度，只用于分类
    r2: float = None
    end_force: float = 0.0        # 加载终点的力
    end_depth: float = 0.0        # 加载终点的深度
    peak_force: float = 0.0
    speed: float = 0.0
    duration: float = 0.0
    slip: float = 0.0


def fit_line(xs, ys):
    """最小二乘直线，返回 (斜率, R²)。"""
    n = len(xs)
    mx, my = sum(xs) / n, sum(ys) / n
    sxx = sum((x - mx) ** 2 for x in xs)
    syy = sum((y - my) ** 2 for y in ys)
    if sxx <= 0 or syy <= 0:
        return 0.0, 0.0
    sxy = sum((x - mx) * (y - my) for x, y in zip(xs, ys))
    return sxy / sxx, sxy * sxy / (sxx * syy)


def classify(k, params):
    if k >= params.k_hard_min:
        return Cell.HARD
    if k <= params.k_soft_max:
        return Cell.SOFT
    return Cell.UNKNOWN


class Phase(Enum):
    AIR = 'air'
    LOADING = 'loading'
    LIFT = 'lift'  # 加载已完成，等待抬起


@dataclass
class PressDetector:
    """逐帧调用 update()；一次按压结束时返回 PressResult，其余时候返回 None。"""
    params: PressParams
    phase: Phase = Phase.AIR
    depth: float = 0.0
    _samples: list = field(default_factory=list)  # (t, 深度, 力)
    _origin: tuple = None                          # 接触瞬间的 (x, y, 高度, t)
    _peak: float = 0.0
    _slip: float = 0.0
    _complete: bool = False

    def update(self, t, x, y, height, force):
        """x / y / height：探头在板坐标系的位置 (mm)，height 沿板面法向向上；force：法向力 (N)。"""
        p = self.params
        if self.phase is Phase.AIR:
            if force >= p.contact_force:
                self._origin = (x, y, height, t)
                self._samples = [(t, 0.0, force)]
                self._peak, self._slip, self._complete = force, 0.0, False
                self.depth = 0.0
                self.phase = Phase.LOADING
            return None

        x0, y0, h0, _ = self._origin
        self.depth = h0 - height
        self._peak = max(self._peak, force)
        self._slip = max(self._slip, ((x - x0) ** 2 + (y - y0) ** 2) ** 0.5)
        if self.phase is Phase.LOADING:
            if force > p.release_force:
                self._samples.append((t, self.depth, force))
            if force >= p.target_force or self.depth >= p.max_depth:
                self._complete = True
                self.phase = Phase.LIFT
        if force <= p.release_force:
            result = self._finish()
            self.phase = Phase.AIR
            self.depth = 0.0
            return result
        return None

    def reset(self):
        self.phase, self.depth, self._samples = Phase.AIR, 0.0, []

    def _finish(self):
        p, s = self.params, self._samples
        t_end, depth, force = s[-1]
        duration = t_end - s[0][0]
        speed = depth / duration if duration > 0 else 0.0
        base = dict(end_force=force, end_depth=depth, peak_force=self._peak, speed=speed,
                    duration=duration, slip=self._slip)
        if not self._complete:
            return PressResult(Cell.UNKNOWN, '无效：没有按到目标力或目标深度就抬起', **base)

        # 参考点从接触点开始算，所以力也要减去接触瞬间的力
        k_eff = (force - s[0][2]) / depth if depth > 1e-6 else float('inf')
        k_fit = r2 = None
        if len(s) >= p.min_samples and depth >= p.min_depth_for_fit:
            slope, r2 = fit_line([a[1] for a in s], [a[2] for a in s])
            if r2 >= p.min_r2 and slope > 0:
                k_fit = slope
        base.update(stiffness=k_fit, effective_stiffness=k_eff, r2=r2)

        if self._slip > p.max_slip:
            return PressResult(Cell.UNKNOWN, '低质量：按压时横向滑动过大', **base)
        # 速度只在深度足够时才有意义；极硬时一两帧就到目标力
        if depth >= p.min_depth_for_fit and speed > p.max_speed:
            return PressResult(Cell.UNKNOWN, '低质量：按压过快', **base)
        verdict = classify(k_fit if k_fit is not None else k_eff, p)
        reason = {Cell.HARD: '硬', Cell.SOFT: '软', Cell.UNKNOWN: '临界：刚度在软硬之间'}[verdict]
        if k_fit is None:
            reason += '（未拟合刚度，按终点力和深度分类）'
        return PressResult(verdict, reason, **base)
