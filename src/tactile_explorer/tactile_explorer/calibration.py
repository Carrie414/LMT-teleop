"""标定与盲测。

两件事分开做，数据也必须分开：
  * 阈值拟合：厚钢块求系统柔度 c0，硬、软、邻硬软三类各至少 3 次，拟合 k_soft_max 和 k_hard_min
  * 实际系统盲测：配置冻结之后，用另外采的核对集（三类各至少 2 次），按在线判定的完整规则重放每一次按压
    （逐级数据、停止原因、滑动），不能只拿一个刚度数值去比阈值

CSV 直接用记录目录里的 presses.csv 的副本，填好 label 列：
  steel（厚钢块）/ hard / soft / soft_edge（紧邻硬块的软区，按软处理）
逐级数据取自同目录的 levels.csv，按 run_id + index 关联；合并多局时把两个表都合并。
"""
import csv
import hashlib
import json
import math
import statistics
from collections import Counter
from dataclasses import dataclass, replace
from pathlib import Path

from .planner import Cell
from .press import PressParams, Quality, Stop, judge_levels
from .provenance import code_sha256

LABELS = ('hard', 'soft', 'soft_edge')
STEEL = 'steel'
FIT_MIN = {'steel': 3, 'hard': 3, 'soft': 3, 'soft_edge': 3}
CHECK_MIN = {'hard': 2, 'soft': 2, 'soft_edge': 2}
MIN_COMPLIANCE = -PressParams.depth_tol / 2   # 末段力差约 2 N；比它更负就不是读数误差 (mm/N)
COMPLIANCE_TOL = 1e-3   # 日志小数位数造成的差异上限 (mm/N)
STEEL_LEVELS = 3         # 钢块至少要有这么多级，末段柔度才可信
VERDICTS = ('硬', '软', '不确定', '无效')
NAMES = {'steel': '钢块', 'hard': '硬', 'soft': '软', 'soft_edge': '邻硬软'}


@dataclass
class Press:
    key: tuple          # (run_id, index)
    line: int
    label: str
    row: dict
    levels: tuple       # ((力, 深度), ...)；旧方法（stream）没有

    @property
    def usable(self):
        """测量有效，可以用来拟合。"""
        return self.row['quality'] in ('ok', 'uncertain') and self.row.get('counted', '1') != '0'

    def compliance(self):
        """由逐级数据重新算出的末段总柔度 (mm/N)；算不出来时为 None，这样的记录不能用于拟合。"""
        if not self.usable or not self.staged or Stop[self.row['stop']] not in (Stop.HARD, Stop.DEPTH, Stop.MAX_FORCE):
            return None
        if self.label == STEEL and len(self.levels) < STEEL_LEVELS:
            return None
        again = self.replay(replace(PressParams(), max_slip=math.inf))   # c0 = 0：只看原始位移
        return again.compliance if again.quality is not Quality.INVALID else None

    @property
    def staged(self):
        """逐级加力的记录，可以重放；旧方法没有停止原因。"""
        return self.row['stop'] != 'NONE'

    def number(self, key):
        text = self.row.get(key)
        return float(text) if text else 0.0

    def check_numbers(self):
        """有效测量里不能有 nan / inf；记录的柔度要与逐级数据一致。作废的按压可以带无效数字。"""
        if self.row['stop'] not in Stop.__members__:
            raise ValueError(f'第 {self.line} 行：不认识的停止原因 {self.row["stop"]!r}')
        if not self.usable:
            return
        for k in ('compliance', 'stiffness', 'effective_stiffness', 'end_force', 'end_depth', 'peak_force', 'slip', 'duration'):
            if not math.isfinite(self.number(k)):
                raise ValueError(f'第 {self.line} 行：{k} 不是有效数字（{self.row[k]}）')
        if not all(math.isfinite(v) for point in self.levels for v in point):
            raise ValueError(f'第 {self.line} 行：逐级数据里有无效数字')
        if self.staged and self.row.get('compliance'):
            again = self.replay(PressParams()).compliance
            if again is not None and abs(again - self.number('compliance')) > COMPLIANCE_TOL:
                raise ValueError(f'第 {self.line} 行：柔度记为 {self.number("compliance")}，按逐级数据应为 {again:.5f}')

    def replay(self, params):
        """用给定配置按在线规则重新判定。"""
        return judge_levels(self.levels, Stop[self.row['stop']], params, (self.number('end_force'), self.number('end_depth')),
                            self.number('peak_force'), 0, self.number('slip'), self.number('duration'))


def verdict_of(quality, reason):
    """记录当时的在线判定，归为四类之一。"""
    if quality in ('invalid', 'fault'):
        return '无效'
    return next((w for w in ('硬', '软') if reason.startswith(w)), '不确定')


def category(result):
    return verdict_of(result.quality.value, result.reason)


def read_labeled(path, levels_path=None):
    """读取带标签的按压表。缺标签、编号重复、逐级数据对不上都报错，不跳过。"""
    path = Path(path)
    levels_path = Path(levels_path) if levels_path else path.with_name('levels.csv')
    levels = {}
    if levels_path.is_file():
        with open(levels_path, encoding='utf-8-sig', newline='') as f:
            for r in csv.DictReader(f):
                levels.setdefault((r['run_id'], r['press']), []).append((int(r['level']), float(r['force']), float(r['depth'])))
    out, keys = [], set()
    with open(path, encoding='utf-8-sig', newline='') as f:
        reader = csv.DictReader(f)
        lost = {'label', 'run_id', 'index', 'quality', 'reason', 'stop'} - set(reader.fieldnames or ())
        if lost:
            raise ValueError(f'{path} 缺少列：{"、".join(sorted(lost))}。请直接用记录目录里的 presses.csv 填 label')
        for line, row in enumerate(reader, start=2):
            row = {k: (v or '').strip() for k, v in row.items() if k}
            label, key = row['label'], (row['run_id'], row['index'])
            if label not in (*LABELS, STEEL):
                raise ValueError(f'{path} 第 {line} 行：label 必须是 {(*LABELS, STEEL)}，现在是 {label!r}')
            if key in keys:
                raise ValueError(f'{path} 第 {line} 行：{key[0]} 第 {key[1]} 次按压重复，每条记录只能用一次')
            keys.add(key)
            points = sorted(levels.get(key, ()))
            if [n for n, *_ in points] != list(range(len(points))):
                raise ValueError(f'{path} 第 {line} 行：levels.csv 里的级数不连续或重复')
            press = Press(key, line, label, row, tuple((a, b) for _, a, b in points))
            if press.staged and press.usable and not press.levels:
                raise ValueError(f'{path} 第 {line} 行：{levels_path} 里没有这次按压的逐级数据')
            press.check_numbers()
            out.append(press)
    return out


def _require(presses, minimum, what):
    have = Counter(p.label for p in presses if p.compliance() is not None)
    short = [f'{NAMES[k]} {have[k]}/{n}' for k, n in minimum.items() if have[k] < n]
    if short:
        raise ValueError(f'{what}有效次数不够：{"，".join(short)}')


def fit_c0(presses):
    """厚钢块上测得的总柔度中位数 (mm/N)。"""
    _require(presses, {STEEL: FIT_MIN[STEEL]}, '')
    c0 = statistics.median(p.compliance() for p in presses if p.label == STEEL and p.compliance() is not None)
    if not c0 >= MIN_COMPLIANCE:
        raise ValueError(f'厚钢块的柔度为 {c0:.3f} mm/N，明显为负：请检查位移测量和坐标方向')
    return max(0.0, c0)


def stiffness_rows(presses, c0, k_max=PressParams.k_max):
    """拟合用的 [(标签, 扣除 c0 后的刚度)]。"""
    out = []
    for p in presses:
        if p.label == STEEL or not p.usable:
            continue
        total = p.compliance()
        if total is None:       # 级数不够、超时或旧方法的记录：无法由原始数据复算，不用来拟合
            continue
        own = total - c0
        if not own >= MIN_COMPLIANCE:
            raise ValueError(f'第 {p.line} 行：扣除 c0 后柔度为 {own:.3f} mm/N，明显为负：请检查 c0 和坐标方向')
        out.append((p.label, k_max if own * k_max < 1 else 1 / own))
    return out


def compute_thresholds(rows, band=0.3):
    """软硬两类在对数刚度上分开时，把间隙中间的 band 比例留作“不确定”区。

    返回 (k_soft_max, k_hard_min)。两类重叠时抛出异常，不强行给阈值。三类各至少 3 次，普通软和邻硬软分开计数。
    """
    have = Counter(label for label, _ in rows)
    short = [f'{NAMES[k]} {have[k]}/{FIT_MIN[k]}' for k in LABELS if have[k] < FIT_MIN[k]]
    if short:
        raise ValueError(f'有效次数不够：{"，".join(short)}')
    hard = [k for label, k in rows if label == 'hard']
    soft = [k for label, k in rows if label != 'hard']
    if min(soft) <= 0:
        raise ValueError('刚度必须 > 0，请检查力的符号和单位')
    lo, hi = math.log(max(soft)), math.log(min(hard))
    if lo >= hi:
        raise ValueError(f'软硬两类重叠：软区最大 {max(soft):.3f} N/mm，硬块最小 {min(hard):.3f} N/mm。'
                         '请检查材料、探头大小，或增大目标力')
    mid, half = (lo + hi) / 2, (hi - lo) * band / 2
    return math.exp(mid - half), math.exp(mid + half)


@dataclass
class Report:
    """一组带标签数据按冻结配置重放的结果。钢块不参与。"""
    matrix: dict        # 标签 -> Counter(判定)，含无效；每行合计就是原始分母
    changed: list       # (Press, 原判定, 重放判定)
    unreplayable: int   # 旧方法的记录，只能用原判定
    false_pass: list    # 软或邻硬软判成硬
    false_block: list   # 硬判成软

    @property
    def total(self):
        return sum(sum(c.values()) for c in self.matrix.values())

    def correct(self, label):
        return self.matrix[label]['硬' if label == 'hard' else '软']


def evaluate(presses, params):
    """实际系统盲测：每次按压按在线规则重放。无效和不确定单列，都留在分母里。"""
    r = Report({k: Counter() for k in LABELS}, [], 0, [], [])
    for p in presses:
        if p.label == STEEL:
            continue
        old = new = verdict_of(p.row['quality'], p.row['reason'])
        if p.row.get('counted') == '0':
            old = new = '无效'                  # 断线：没看到按的是哪里
        elif p.staged:
            new = category(p.replay(params))
        else:
            r.unreplayable += p.usable
        if new != old:
            r.changed.append((p, old, new))
        r.matrix[p.label][new] += 1
        if p.label != 'hard' and new == '硬':
            r.false_pass.append(p)
        if p.label == 'hard' and new == '软':
            r.false_block.append(p)
    return r


REAL_BACKENDS = ('panda',)    # 只有这些来源的数据能支持真机放行


def read_sources(presses, csv_path):
    """每个 run_id 的采集来源和当时生效的按压参数。

    依次找 CSV 同目录的 <run_id>.run.json、run.json，以及上一级的 <run_id>/run.json。返回 {run_id: 内容或 None}。
    """
    folder, out = Path(csv_path).resolve().parent, {}
    for run_id in {p.key[0] for p in presses}:
        out[run_id] = None
        for f in (folder / f'{run_id}.run.json', folder / 'run.json', folder.parent / run_id / 'run.json'):
            try:
                info = json.loads(f.read_text(encoding='utf-8'))
            except (OSError, ValueError):
                continue
            if isinstance(info, dict) and info.get('run_id') == run_id:
                out[run_id] = {'backend': (info.get('config') or {}).get('backend'), 'press': info.get('press'),
                               'program': (info.get('program') or {}).get('code_sha256')}
                break
    return out


def source_problems(sources, params=None):
    """采集来源是否齐全、是否来自真机；给出 params 时还要求采集时生效的参数与它完全相同。"""
    out = [f'{r} 没有 run.json，不能证明数据从哪里来、用的什么参数' for r, s in sources.items() if s is None]
    for r, s in sources.items():
        if s is None:
            continue
        if s['backend'] not in REAL_BACKENDS:
            out.append(f'{r} 来自 {s["backend"]}，不是真机数据')
        if params is not None and s['press'] != params.to_dict():
            diff = [k for k, v in params.to_dict().items() if (s['press'] or {}).get(k) != v]
            out.append(f'{r} 采集时生效的参数与冻结配置不同：{"、".join(diff) or "字段不全"}')
    return out


def release_problems(report, presses, params, record, sources=None):
    """核对集能否支持真机放行：返回不满足的条件。record：标定时写的 *.calib.json，没有则为 None。"""
    out = []
    for k, n in CHECK_MIN.items():
        if report.correct(k) < n:
            out.append(f'{NAMES[k]}判断正确 {report.correct(k)} 次，至少要 {n} 次')
    if report.false_pass:
        out.append(f'软格误判为硬 {len(report.false_pass)} 次：停止整图，先查压点偏移、材料和单位')
    if report.false_block:
        out.append(f'硬格误判为软 {len(report.false_block)} 次')
    if report.changed:
        out.append(f'{len(report.changed)} 次在线判定与冻结配置的重放不同：采核对集时用的不是这份配置')
    if report.unreplayable:
        out.append(f'{report.unreplayable} 次是旧方法的记录，没有逐级数据，不能重放')
    if record is None:
        return [*out, '没有标定记录（*.calib.json），不能证明核对集与拟合数据相互独立']
    if not record['releasable']:
        out.append('这份配置只能用于仿真：' + '；'.join(record.get('limits') or ['标定时没有钢块数据']))
    if record.get('format') != RECORD_FORMAT:
        out.append('标定记录是旧格式，没有保存完整的生效参数，请重新标定')
    elif record['params'] != params.to_dict():
        diff = [k for k, v in params.to_dict().items() if record['params'].get(k) != v]
        out.append(f'配置在标定之后改过，与标定记录不符：{"、".join(diff)}')
    out += source_problems(sources or {}, params) if sources else ['没有采集来源，不能证明核对集的参数']
    used = {tuple(k) for k in record['presses']}
    again = [p for p in presses if p.key in used]
    if again:
        out.append(f'{len(again)} 次按压在标定时已经用过，核对集必须另采')
    return out


RECORD_FORMAT = 2


def calibration_record(presses, params, limits, source, sources):
    """随阈值一起保存：全部生效参数（含默认值）、用了哪些按压、来源、能否用于真机。盲测时用来核对独立性。"""
    return {'format': RECORD_FORMAT, 'params': params.to_dict(), 'releasable': not limits, 'limits': limits,
            'sources': sources, 'code_sha256': code_sha256(), 'presses': [list(p.key) for p in presses],
            'counts': dict(Counter(p.label for p in presses if p.usable)),
            'source': str(source), 'source_sha256': hashlib.sha256(Path(source).read_bytes()).hexdigest()}
