"""单次按压的材料判断：硬、中、软。

两种数据来源：
  * 逐级加力（推荐）：从端 press_assist.hpp 自动加力，每级给出平均力和深度，judge_levels() 算刚度并分类
  * PressDetector：旧方法，从连续的（深度，力）数据流里切出一次按压。只在从端还没有接入逐级加力时使用
    （press_source: stream，目前是 Gazebo 和真机配置），接入后删除

逐级加力的刚度：相邻两级 k = ΔF / (Δx − c0·ΔF)，c0 是机械臂、探头和底座自身的柔度 (mm/N)，用厚钢块标定。
  * 硬：连续两级都不低于硬下限，提前停止
  * 中、软：必须正常压到最后（最大深度或最大力），而且每一段都不像别的类别，避免把盖在硬块上的海绵误判。
    超时、失效、抬手都不能得出中或软；不为区分材料增加力或深度
  * 三类之间有两个标定边界，各留一段复测区：软 ≤ k_soft_max < 复测 < k_medium_min ≤ 中 ≤ k_medium_max < 复测 < k_hard_min ≤ 硬
  * 深度几乎不变（误差在 depth_tol 以内）时不再相除，记为 k_max（界面显示“≥ 15”），仍判硬
  * 深度明显反向、扣除 c0 后明显为负、数据不是有效数字：测量无效，不判软硬，提示重按

从端（C++，1 kHz）用同样的规则决定何时停止加力，这里用来给结论。两边共用 press_cases.csv 做测试。

单位：长度 mm，力 N，刚度 N/mm，速度 mm/s，时间 s。
"""
import hashlib
import json
import math
from dataclasses import asdict, dataclass, field
from enum import Enum, IntEnum
from pathlib import Path

from .planner import Cell

MATERIAL_MODEL, OLD_MODEL = 'three_class_v1', 'two_class_v1'


BOUNDS = ('k_soft_max', 'k_medium_min', 'k_medium_max', 'k_hard_min')


@dataclass
class PressParams:
    contact_force: float = 0.5   # 判定接触的法向力
    release_force: float = 0.25  # 判定离开的法向力（小于 contact_force，避免在阈值附近反复切换）
    target_force: float = 5.0    # 目标力
    max_depth: float = 8.0       # 最大测量深度
    k_soft_max: float = 1.0      # 刚度 <= 它：软
    k_medium_min: float = 1.2    # 中等的范围；两个都为 0 表示旧的软硬二分类，只用于重放旧记录
    k_medium_max: float = 2.5
    k_hard_min: float = 3.0      # 刚度 >= 它：硬；落在各类之间的空隙里：不确定
    min_depth_for_fit: float = 0.5   # 加载段深度变化小于它时不拟合（极硬，分辨率不够）
    min_samples: int = 10
    min_r2: float = 0.90
    max_speed: float = 60.0      # 加载平均速度上限，超过按低质量处理
    max_slip: float = 8.0        # 接触后允许的横向滑动
    c0: float = 0.0              # 系统自身柔度 (mm/N)，与从端的 assist_c0 保持一致
    k_max: float = 15.0          # 可测上限，更硬的显示“≥ k_max”
    depth_tol: float = 0.1       # 位移测量误差 (mm)，与从端的 assist_depth_tol 保持一致

    def validate(self):
        if not 0 < self.release_force < self.contact_force < self.target_force:
            raise ValueError('需要 0 < release_force < contact_force < target_force')
        if not 0 < self.k_soft_max < self.k_hard_min:
            raise ValueError('需要 0 < k_soft_max < k_hard_min')
        if not self.two_class and not self.k_soft_max < self.k_medium_min <= self.k_medium_max < self.k_hard_min:
            raise ValueError('需要 k_soft_max < k_medium_min <= k_medium_max < k_hard_min')
        if self.c0 < 0 or self.k_max < self.k_hard_min:
            raise ValueError('需要 c0 >= 0，k_max >= k_hard_min')
        if self.depth_tol <= 0:
            raise ValueError('depth_tol 必须 > 0')
        if self.max_depth <= 0 or self.min_samples < 3:
            raise ValueError('max_depth 必须 > 0，min_samples 必须 >= 3')
        return self

    @property
    def two_class(self):
        return self.k_medium_min == self.k_medium_max == 0

    @property
    def material_model(self):
        return OLD_MODEL if self.two_class else MATERIAL_MODEL

    @classmethod
    def from_dict(cls, values):
        unknown = set(values) - set(cls.__dataclass_fields__)
        if unknown:
            raise ValueError(f'未知的按压参数：{sorted(unknown)}')
        lost = [k for k in BOUNDS if k not in values]
        if 0 < len(lost) < len(BOUNDS):     # 只写一部分会和另一部分默认值混用
            raise ValueError(f'类别边界要四个一起写，缺少 {"、".join(lost)}（旧的二分类配置请重新标定）')
        return cls(**values).validate()

    def to_dict(self):
        return asdict(self)

    def version(self):
        """同一组生效参数总是得到同一个版本号。从端配置里的 assist_param_version 必须与它相同。"""
        return hashlib.sha256(json.dumps(self.to_dict(), sort_keys=True).encode()).hexdigest()[:12]

    def assist_values(self):
        """从端必须与这里一致的参数（名称和单位与 press_assist.hpp 相同：N/mm、mm/N、mm）。"""
        return {'assist_k_hard': self.k_hard_min, 'assist_c0': self.c0, 'assist_depth_tol': self.depth_tol,
                'assist_max_depth': self.max_depth, 'assist_param_version': self.version()}


def read_assist_conf(path):
    """从端的 key = value 配置文件。"""
    out = {}
    for line in Path(path).read_text(encoding='utf-8').splitlines():
        key, eq, value = line.split('#')[0].partition('=')
        if eq:
            out[key.strip()] = value.strip()
    return out


def assist_mismatch(path, params):
    """从端配置与探索程序的参数哪里不同；空列表 = 一致。两边不一致时，从端停止加力的依据和这里下结论的依据就不是同一套。"""
    conf, out = read_assist_conf(path), []
    for k, want in params.assist_values().items():
        have = conf.get(k, '')
        try:
            same = have == want if isinstance(want, str) else abs(float(have) - want) < 1e-9
        except ValueError:
            same = False
        if not same:
            out.append(f'{k}：从端是 {have or "没有写"}，探索程序是 {want}')
    return out


class AssistState(IntEnum):
    """与 press_assist.hpp 的 PressState 一致。"""
    FREE = 0
    APPROACH = 1
    SETTLE = 2
    LOAD = 3
    UNLOAD = 4
    WAIT_HAND = 5
    HOLD_COMM = 6    # 不在按压时主端断流，暂停
    HOLD_SENSOR = 7  # 不在按压时力或位置数据失效，暂停


class Stop(IntEnum):
    """停止原因，与 press_assist.hpp 的 PressStop 一致。"""
    NONE = 0
    HARD = 1
    DEPTH = 2
    MAX_FORCE = 3
    TIMEOUT = 4
    UNSETTLED = 5
    OPERATOR_LIFT = 6
    LOST_CONTACT = 7
    FORCE_ABORT = 8
    FORCE_INVALID = 9
    COMM_LOST = 10
    DEPTH_REVERSED = 11
    OVER_CORRECTED = 12
    BAD_DATA = 13
    ROBOT_STOP = 14      # 碰撞保护或急停，整局终止
    UNLOAD_FAILED = 15


INVALID_STOPS = {Stop.OPERATOR_LIFT: '提前抬手或松开离合', Stop.LOST_CONTACT: '加载中离开了板面'}
ABORT_STOPS = {Stop.FORCE_ABORT: '力超过保护值，已停止加力并卸载'}
FAULT_STOPS = {Stop.FORCE_INVALID: '力信号失效', Stop.COMM_LOST: '主端通信中断',
               Stop.UNLOAD_FAILED: '卸载没有完成，力没有归零或探头没有抬起'}
MEASURE_STOPS = {Stop.DEPTH_REVERSED: '力增加但探头反向移动，请检查位移测量和坐标方向',
                 Stop.OVER_CORRECTED: '扣除系统柔度后位移为负，请检查 c0 标定',
                 Stop.BAD_DATA: '力或位移数据异常'}
PAUSE_STOPS = {*ABORT_STOPS, *FAULT_STOPS, Stop.BAD_DATA}   # 从端确认恢复正常后才允许再按
HOLD_REASONS = {AssistState.HOLD_COMM: '主端通信中断', AssistState.HOLD_SENSOR: '力或位置数据失效'}
MIN_STREAM_SAMPLES = 5   # 旧方法：少于这么多个采样点不给结论
DATA_GAP = 0.3   # 显示端超过这么久没有收到从端数据就算中断 (s)
MIN_LEVEL_FORCE = 0.3   # 相邻两级力差小于它，刚度没有意义 (N)；与 press_assist.hpp 的 kMinLevelForce 一致


class Quality(Enum):
    OK = 'ok'                # 有效测量（包括“临界”）
    UNCERTAIN = 'uncertain'  # 刚度无法确定，需要复测
    INVALID = 'invalid'      # 可恢复的无效按压，重按即可
    FAULT = 'fault'          # 设备或控制故障：暂停，恢复后可以重按


@dataclass
class PressResult:
    verdict: Cell                 # HARD / MEDIUM / SOFT / UNKNOWN（低质量或临界，需要复按）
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
    quality: Quality = Quality.OK
    capped: bool = False          # 刚度超过可测上限，stiffness 记为 k_max
    compliance: float = None      # 末段总柔度 (mm/N)，未扣除 c0；标定 c0 和阈值时用
    bounces: int = 0
    levels: tuple = ()            # ((力, 深度), ...)
    stop: Stop = Stop.NONE
    mistake: bool = False         # 操作造成的无效（提前抬手、滑动等），只作统计

    def stiffness_text(self):
        if self.stiffness is None:
            return '—'
        return f'≥{self.stiffness:.0f}' if self.capped else f'{self.stiffness:.2g}'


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
    if not params.two_class and params.k_medium_min <= k <= params.k_medium_max:
        return Cell.MEDIUM
    return Cell.UNKNOWN


REASONS = {Cell.HARD: '硬', Cell.MEDIUM: '中', Cell.SOFT: '软', Cell.UNKNOWN: '临界：刚度在两类之间，或各级不一致'}


def classify_steps(k, steps, params):
    """正常压到最后的按压属于哪一类。k：最后两个保持级的刚度；steps：每一段的刚度。

    每一段都要支持这个结论：后面变硬说明下面可能有硬块，前面变软说明表面盖着别的东西。
    """
    if max(steps) <= params.k_soft_max:
        return Cell.SOFT
    if len(steps) >= 2 and classify(k, params) is Cell.MEDIUM and all(
            params.k_soft_max < v < params.k_hard_min for v in steps):
        return Cell.MEDIUM
    return Cell.UNKNOWN


def check_levels(points, params):
    """与 press_assist.hpp 的 checkLevels 相同：NONE 正常但不够硬，HARD 可以判硬，其余为测量异常。"""
    if not all(math.isfinite(v) for p in points for v in p):
        return Stop.BAD_DATA
    steps = list(zip(points, points[1:]))
    if any(b[0] - a[0] < MIN_LEVEL_FORCE for a, b in steps):
        return Stop.BAD_DATA
    pairs = [(b[0] - a[0], b[1] - a[1]) for i, a in enumerate(points) for b in points[i + 1:]]
    if any(dx < -params.depth_tol for _, dx in pairs):
        return Stop.DEPTH_REVERSED
    if any(dx - params.c0 * df < -params.depth_tol for df, dx in pairs):
        return Stop.OVER_CORRECTED
    if len(points) >= 3 and all((b[1] - a[1] - params.c0 * (b[0] - a[0])) * params.k_hard_min <= b[0] - a[0]
                                for a, b in steps[-2:]):
        return Stop.HARD
    return Stop.NONE


def invalid_measure(why, **base):
    return PressResult(Cell.UNKNOWN, f'测量无效：{MEASURE_STOPS[why]}', quality=Quality.INVALID, **base)


def segment(a, b, params):
    """两级之间的刚度。返回 (刚度, 是否超过可测上限, 总柔度)。数据必须先通过 check_levels。"""
    df = b[0] - a[0]
    total = (b[1] - a[1]) / df
    own = total - params.c0
    capped = own * params.k_max < 1
    return (params.k_max if capped else 1 / own), capped, total


def judge_levels(levels, stop, params, end=(0.0, 0.0), peak=0.0, bounces=0, slip=0.0, duration=0.0):
    """由逐级加力的数据判断材料类别。levels：((力, 深度), ...)；end：停止时的 (力, 深度)。"""
    levels, stop = tuple(levels), Stop(stop)
    base = dict(end_force=end[0], end_depth=end[1], peak_force=peak, slip=slip, duration=duration,
                bounces=bounces, levels=levels, stop=stop)
    if stop in FAULT_STOPS:
        return PressResult(Cell.UNKNOWN, f'设备故障：{FAULT_STOPS[stop]}', quality=Quality.FAULT, **base)
    if stop in ABORT_STOPS:
        return PressResult(Cell.UNKNOWN, f'本次无效：{ABORT_STOPS[stop]}', quality=Quality.INVALID, **base)
    if stop in INVALID_STOPS:
        return PressResult(Cell.UNKNOWN, f'无效：{INVALID_STOPS[stop]}', quality=Quality.INVALID, mistake=True, **base)
    if stop in MEASURE_STOPS:
        return invalid_measure(stop, **base)
    points = list(levels)
    # 深度停止发生在两级之间：停止点也算一个数据点（力差太小时噪声占主导，不用）
    if stop is Stop.DEPTH and points and not end[0] - points[-1][0] < MIN_LEVEL_FORCE:
        points.append(tuple(end))
    check = check_levels(points, params)   # 不只相信从端的停止原因，这里再查一遍
    if check in MEASURE_STOPS:
        return invalid_measure(check, **base)
    if stop not in (Stop.HARD, Stop.DEPTH, Stop.MAX_FORCE):
        why = {Stop.UNSETTLED: '接触一直不稳定', Stop.TIMEOUT: '加载超时'}.get(stop, '没有停止原因')
        return PressResult(Cell.UNKNOWN, f'不确定：{why}', quality=Quality.UNCERTAIN, **base)

    segments = [segment(a, b, params) for a, b in zip(points, points[1:])]
    if not segments:
        return PressResult(Cell.UNKNOWN, '不确定：有效的加力级数不够', quality=Quality.UNCERTAIN, **base)

    if stop is Stop.HARD and len(segments) >= 2:
        k, capped, total = segment(points[-3], points[-1], params)  # 用最后两级合起来算，噪声更小
        verdict = Cell.HARD if check is Stop.HARD else Cell.UNKNOWN
    else:
        # 数值取最后两个保持级。深度停止点是运动中读到的，力里混有阻尼，只用来判断、不用来给数值
        k, capped, total = segments[-1] if len(levels) < 2 else segment(levels[-2], levels[-1], params)
        verdict = classify_steps(k, [s[0] for s in segments], params)
    base.update(stiffness=k, effective_stiffness=k, capped=capped, compliance=total)
    if slip > params.max_slip:
        return PressResult(Cell.UNKNOWN, '低质量：按压时横向滑动过大', quality=Quality.INVALID, mistake=True,
                               **base)
    return PressResult(verdict, REASONS[verdict], **base)


class AssistTracker:
    """从实时状态里取出每次按压的结果。逐帧调用 update()。

    显示端可能断线：按的是哪一格，只认亲眼看到的接触位置。断线期间开始的按压不知道位置，结果作废；
    断线期间整次错过的按压计入 lost，由调用者记为无效。

    调用者发现数据中断时调用 gap()；相邻两帧相隔超过 DATA_GAP（例如程序自己卡住）也按中断处理。
    中断后第一帧就出现的新编号，说明按压是在中断期间开始的：即使还在加力也没有亲眼看到接触，一律作废。
    局限：协议里没有从端的启动编号。中断期间从端重启、又恰好按到相同编号时，只能靠“级数变少”认出来。
    """

    def __init__(self, params):
        self.params = params
        self.origin = None           # 接触瞬间的 (x, y)；没有看到接触时为 None
        self.lost = 0                # 本帧发现的、没有收到结果的按压次数
        self._id = self._done = None
        self._lifted = True
        self._slip = self._t = 0.0
        self._gap, self._last, self._levels = False, None, 0

    def gap(self):
        """数据中断了：下一帧若是新编号的按压，不能采信。"""
        self._gap = True

    @property
    def began(self):
        """最近一次按压开始接触的时刻。"""
        return self._t

    def update(self, t, x, y, p):
        """返回 (是否刚测完、该抬手了, PressResult 或 None)。"""
        self.lost = 0
        gap = self._gap or (self._last is not None and t - self._last > DATA_GAP)
        self._gap, self._last = False, t
        if self._id is None:         # 第一帧：之前的按压不算
            self._id = self._done = p.press_id
        if p.press_id < self._id or p.done_id < self._done:   # 编号变小：从端重启过，重新从 0 计
            self.lost = int(self._done != self._id)
            self._id = self._done = 0
        elif gap and p.press_id == self._id != self._done and len(p.levels) < self._levels:
            self.lost = 1            # 编号相同但级数变少：从端重启后的另一次按压
            self._id = self._done = p.press_id - 1
        if p.press_id != self._id:
            self.lost += p.press_id - self._id - 1 + (self._done != self._id)
            self._id, self._done, self._lifted = p.press_id, p.press_id - 1, False
            seen = not gap and p.state in (AssistState.SETTLE, AssistState.LOAD)   # 这期间水平位置冻结
            self.origin, self._slip, self._t = (x, y) if seen else None, 0.0, t
        self._levels = len(p.levels)
        if self._done == self._id:
            return False, None
        lift = False
        if p.state in (AssistState.SETTLE, AssistState.LOAD):
            if self.origin is not None:
                self._slip = max(self._slip, ((x - self.origin[0]) ** 2 + (y - self.origin[1]) ** 2) ** 0.5)
        elif not self._lifted:
            lift = self._lifted = True
        if p.done_id != self._id:
            return lift, None
        self._done = p.done_id
        if self.origin is None:
            return lift, lost_press(p.stop)
        return lift, judge_levels(p.levels, p.stop, self.params, (p.end_force, p.end_depth), p.peak, p.bounces,
                                  self._slip, t - self._t)


def lost_press(stop=Stop.NONE):
    return PressResult(Cell.UNKNOWN, '测量无效：按压时显示端断线，不能确定按的是哪一格', quality=Quality.INVALID, stop=stop)


class Phase(Enum):
    AIR = 'air'
    LOADING = 'loading'
    LIFT = 'lift'  # 加载已完成，等待抬起


@dataclass
class PressDetector:
    """旧方法（见文件开头）。逐帧调用 update()；一次按压结束时返回 PressResult，其余时候返回 None。"""
    params: PressParams
    phase: Phase = Phase.AIR
    depth: float = 0.0
    _samples: list = field(default_factory=list)  # (t, 深度, 力)
    _origin: tuple = None                          # 接触瞬间的 (x, y, 高度, t)
    _peak: float = 0.0
    _slip: float = 0.0
    _complete: bool = False
    _bad: bool = False          # 这次按压里出现过无效数字
    _wait_release: bool = False  # 数据中断后，要先离开板面才能开始新的按压

    def update(self, t, x, y, height, force):
        """x / y / height：探头在板坐标系的位置 (mm)，height 沿板面法向向上；force：法向力 (N)。"""
        p = self.params
        finite = all(math.isfinite(v) for v in (x, y, height, force))
        if self.phase is Phase.AIR:
            if not finite:
                return None
            if self._wait_release:
                self._wait_release = force > p.release_force
                return None
            if force >= p.contact_force:
                self._origin = (x, y, height, t)
                self._samples = [(t, 0.0, force)]
                self._peak, self._slip, self._complete, self._bad = force, 0.0, False, False
                self.depth = 0.0
                self.phase = Phase.LOADING
            return None

        if not finite:      # 不参与计算，但这次按压不再可信
            self._bad = True
            return self._end() if force <= p.release_force else None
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
            return self._end()
        return None

    def _end(self):
        result = self._finish()
        self.phase, self.depth = Phase.AIR, 0.0
        return result

    def reset(self):
        """放弃当前按压。重新开始之前必须先离开板面，不会从半途的力和深度接着算。"""
        self.phase, self.depth, self._samples, self._wait_release = Phase.AIR, 0.0, [], True

    def _frozen(self):
        """读数卡死：力在变而深度一位都没变，或深度在变而力一位都没变。"""
        s = self._samples[1:]
        run = 0             # 深度连续不变的一段的起点
        for i in range(1, len(s)):
            if s[i][1] != s[i - 1][1]:
                run = i
            elif i - run >= 4 and abs(s[i][2] - s[run][2]) > 1.0:
                return True
        return len(s) >= 2 and (len({a[1] for a in s}) == 1 or len({a[2] for a in s}) == 1)

    def _finish(self):
        p, s = self.params, self._samples
        t_end, depth, force = s[-1]
        duration = t_end - s[0][0]
        speed = depth / duration if duration > 0 else 0.0
        base = dict(end_force=force, end_depth=depth, peak_force=self._peak, speed=speed,
                    duration=duration, slip=self._slip)
        if self._bad or not all(math.isfinite(v) for a in s for v in a):
            return invalid_measure(Stop.BAD_DATA, **base)
        if not self._complete:
            return PressResult(Cell.UNKNOWN, '无效：没有按到目标力或目标深度就抬起',
                               quality=Quality.INVALID, mistake=True, **base)

        if self._frozen():
            return invalid_measure(Stop.BAD_DATA, **base)
        if depth < -p.depth_tol or min(a[1] for a in s) < -5 * p.depth_tol:   # 途中的小回弹不算
            return invalid_measure(Stop.DEPTH_REVERSED, **base)
        # 参考点从接触点开始算，所以力也要减去接触瞬间的力
        df = force - s[0][2]
        k_eff = df / depth if depth > p.depth_tol else None   # 位移在测量误差以内：不相除
        k_fit = r2 = None
        if len(s) >= p.min_samples and depth >= p.min_depth_for_fit:
            slope, r2 = fit_line([a[1] for a in s], [a[2] for a in s])
            if r2 >= p.min_r2 and slope > 0:
                k_fit = slope
        base.update(stiffness=k_fit, effective_stiffness=k_eff, r2=r2)

        if self._slip > p.max_slip:
            return PressResult(Cell.UNKNOWN, '低质量：按压时横向滑动过大', quality=Quality.INVALID, mistake=True,
                               **base)
        # 速度只在深度足够时才有意义；极硬时一两帧就到目标力
        if depth >= p.min_depth_for_fit and speed > p.max_speed:
            return PressResult(Cell.UNKNOWN, '低质量：按压过快', quality=Quality.INVALID, mistake=True, **base)
        if len(s) < MIN_STREAM_SAMPLES or (k_fit is None and depth < p.min_depth_for_fit and len(s) < p.min_samples):
            return PressResult(Cell.UNKNOWN, f'测量无效：只有 {len(s)} 个采样点，请放慢再按', quality=Quality.INVALID, **base)
        if k_fit is None and depth < p.min_depth_for_fit:
            # 压入太浅，拟合不了。把测量误差全算作位移，刚度下限仍达到硬标准才判硬
            floor = df / (max(depth, 0.0) + p.depth_tol)
            if k_eff is None or k_eff > p.k_max:
                base.update(stiffness=p.k_max, effective_stiffness=p.k_max, capped=True)
            if floor < p.k_hard_min:
                return PressResult(Cell.UNKNOWN, '不确定：压入太浅，位移证据不足', quality=Quality.UNCERTAIN,
                                   **{**base, 'stiffness': None, 'capped': False})
            return PressResult(Cell.HARD, '硬（压入很浅，按刚度下限判断）', **base)
        verdict = classify(k_fit if k_fit is not None else k_eff, p)
        reason = REASONS[verdict]
        if k_fit is None:
            reason += '（未拟合刚度，按终点力和深度分类）'
        return PressResult(verdict, reason, **base)
