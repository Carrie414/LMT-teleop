"""标定：由已知软硬的按压数据确定分类阈值，并统计盲测结果。

CSV 需要的列：label（hard / soft / soft_edge）、effective_stiffness；可选 stiffness。
soft_edge = 紧邻硬块的软区，按软处理。
"""
import csv
import math

from .planner import Cell
from .press import PressParams, classify

LABELS = ('hard', 'soft', 'soft_edge')


def read_presses(path):
    rows = []
    with open(path, encoding='utf-8-sig', newline='') as f:
        for line, row in enumerate(csv.DictReader(f), start=2):
            label = (row.get('label') or '').strip()
            if label not in LABELS:
                raise ValueError(f'{path} 第 {line} 行：label 必须是 {LABELS}，现在是 {label!r}')
            text = (row.get('stiffness') or '').strip() or (row.get('effective_stiffness') or '').strip()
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
