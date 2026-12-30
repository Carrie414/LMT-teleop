"""标定：由已知软硬的按压数据确定系统柔度 c0 和分类阈值，并统计盲测结果。

CSV 直接用记录目录里的 presses.csv，填好 label 列：
  steel（厚钢块，用来求 c0）/ hard / soft / soft_edge（紧邻硬块的软区，按软处理）
有 compliance 列（逐级加力）时，刚度用新的 c0 重新计算；否则用 stiffness 或 effective_stiffness 列。
"""
import csv
import math
import statistics

from .planner import Cell
from .press import PressParams, classify

LABELS = ('hard', 'soft', 'soft_edge')
STEEL = 'steel'
MIN_COMPLIANCE = -PressParams.depth_tol / 2   # 末段力差约 2 N；比它更负就不是读数误差 (mm/N)


def _rows(path):
    with open(path, encoding='utf-8-sig', newline='') as f:
        for line, row in enumerate(csv.DictReader(f), start=2):
            label = (row.get('label') or '').strip()
            if label not in LABELS + (STEEL,):
                raise ValueError(f'{path} 第 {line} 行：label 必须是 {LABELS + (STEEL,)}，现在是 {label!r}')
            if (row.get('quality') or '').strip() in ('invalid', 'fault'):
                continue  # 无效按压不参与标定
            yield line, label, {k: (v or '').strip() for k, v in row.items() if k}


def read_c0(path):
    """厚钢块上测得的总柔度中位数 (mm/N)；没有 steel 数据时返回 None。"""
    values = [float(row['compliance']) for _, label, row in _rows(path) if label == STEEL and row.get('compliance')]
    if not values:
        return None
    if len(values) < 3:
        raise ValueError('厚钢块至少需要 3 次有效按压')
    c0 = statistics.median(values)
    if not c0 >= MIN_COMPLIANCE:
        raise ValueError(f'厚钢块的柔度为 {c0:.3f} mm/N，明显为负：请检查位移测量和坐标方向')
    return max(0.0, c0)


def read_presses(path, c0=0.0, k_max=PressParams.k_max):
    rows = []
    for line, label, row in _rows(path):
        if label == STEEL:
            continue
        if row.get('compliance'):
            own = float(row['compliance']) - c0
            if not own >= MIN_COMPLIANCE:
                raise ValueError(f'{path} 第 {line} 行：扣除 c0 后柔度为 {own:.3f} mm/N，明显为负：'
                                 '请检查 c0 和坐标方向')
            rows.append((label, k_max if own * k_max < 1 else 1 / own))
            continue
        text = row.get('stiffness') or row.get('effective_stiffness')
        if not text:
            raise ValueError(f'{path} 第 {line} 行：没有刚度数据')
        rows.append((label, float(text)))
    return rows


def compute_thresholds(rows, band=0.3):
    """软硬两类在对数刚度上分开时，把间隙中间的 band 比例留作“不确定”区。

    返回 (k_soft_max, k_hard_min)。两类重叠时抛出异常，不强行给阈值。
    """
    hard = [k for label, k in rows if label == 'hard']
    soft = [k for label, k in rows if label != 'hard']
    if len(hard) < 3 or len(soft) < 3:
        raise ValueError('硬、软两类各至少需要 3 次有效按压')
    if min(soft) <= 0:
        raise ValueError('刚度必须 > 0，请检查力的符号和单位')
    lo, hi = math.log(max(soft)), math.log(min(hard))
    if lo >= hi:
        raise ValueError(f'软硬两类重叠：软区最大 {max(soft):.3f} N/mm，硬块最小 {min(hard):.3f} N/mm。'
                         '请检查材料、探头大小，或增大目标力')
    mid, half = (lo + hi) / 2, (hi - lo) * band / 2
    return math.exp(mid - half), math.exp(mid + half)


def evaluate(rows, params: PressParams):
    """盲测统计：正确 / 错误 / 不确定次数。"""
    counts = {'correct': 0, 'wrong': 0, 'uncertain': 0}
    for label, k in rows:
        verdict = classify(k, params)
        if verdict is Cell.UNKNOWN:
            counts['uncertain'] += 1
        else:
            counts['correct' if (verdict is Cell.HARD) == (label == 'hard') else 'wrong'] += 1
    return counts
