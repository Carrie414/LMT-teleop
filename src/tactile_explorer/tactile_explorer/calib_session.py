"""标定模式：按实际坐标登记样本，不规划路线、没有小车、不计分。不依赖 ROS。

每次按压的标签由实际接触的格子决定（材料布置来自搭板登记表），厚钢块单独切换。数据写成与整局相同的
run.json + presses.csv（已填 label）+ levels.csv + trajectory.csv，直接交给 experiment calibrate / blind。

这里会显示材料真值，只能用于标定和授权复核，正式局不打开。
"""
import statistics
import time
from collections import Counter

from .calibration import LABELS, NAMES, SKIP, STEEL, compute_thresholds, fit_c0, read_labeled, stiffness_rows
from .maps import MATERIAL_LABEL
from .planner import N
from .press import AssistTracker, Quality, lost_press
from .route_planner import RouteStats
from .session import LIFT_MESSAGE, PressRecord, cell_at, fmt

NO_ROUTES = RouteStats(0, 0, 0, 0)
PURPOSES = {'fit': '标定拟合', 'check': '独立核对'}


class CalibrationSession:
    def __init__(self, board, params, recorder, cell_size, board_id, purpose='fit', backend='unknown'):
        if purpose not in PURPOSES:
            raise ValueError(f'purpose 只能是 {"、".join(PURPOSES)}')
        if not board_id:
            raise ValueError('标定必须写明板号 board_id')
        self.board, self.params, self.recorder, self.cell_size = board, params, recorder, cell_size
        self.board_id, self.purpose, self.backend = board_id, purpose, backend
        self.steel, self.count, self.last, self.last_ok = False, 0, None, False
        self.tracker = AssistTracker(params)
        recorder.begin({'command': 'calibrate', 'backend': backend, 'board_id': board_id, 'purpose': purpose,
                        'cell_size': cell_size}, board, params)

    def reconnect(self):
        """从端重新启动过：按压编号从头计。"""
        self.tracker = AssistTracker(self.params)

    def update(self, t, x, y, height, force, press):
        """逐帧更新，返回提示文字列表。"""
        self.recorder.track(t, x, y, height, force)
        lift, result = self.tracker.update(t, x, y, press)
        said = [LIFT_MESSAGE] if lift else []
        for _ in range(self.tracker.lost):
            said.append(self._add(t, lost_press(), False))
        if result is not None:
            said.append(self._add(t, result, self.tracker.origin is not None))
        return said

    def gap(self):
        self.tracker.gap()

    def _add(self, t, result, seen):
        cell = cell_at(*self.tracker.origin, self.cell_size) if seen else None
        label = SKIP if not seen else STEEL if self.steel else SKIP if cell is None else MATERIAL_LABEL[self.board.material(cell)]
        self.count += 1
        self.last, self.last_ok = self.count, seen and result.quality in (Quality.OK, Quality.UNCERTAIN)
        self.recorder.press(PressRecord(self.count, t, cell, None, False, 1, result, result.verdict, counted=seen,
                                        routes=NO_ROUTES, t_start=self.tracker.began if seen else None), label)
        where = '钢块' if self.steel else fmt(cell) if cell else '板外或断线'
        value = f'{result.stiffness_text()} N/mm' if result.stiffness is not None else result.reason
        return f'第 {self.count} 次：{where}，{"不用于标定" if label == SKIP else NAMES[label]}，{value}'

    def view(self):
        """页面内容。直接从已写下的文件读，页面上的数值就是会拿去拟合的数值。"""
        presses = read_labeled(self.recorder.dir / 'presses.csv') if self.count else []
        return page_view(presses, self.params, dict(board_id=self.board_id, purpose=PURPOSES[self.purpose],
                                                    backend=self.backend, source=self.recorder.run_id,
                                                    time=time.strftime('%Y-%m-%d %H:%M'), version='采集中，尚未冻结',
                                                    steel=self.steel), self.last)


def cell_rows(presses, c0):
    """{格子: 统计}。只有这一格自己的读数；没有采集的格子不出现，不用同类的平均值补。"""
    out = {}
    for p in presses:
        if p.label == STEEL or not p.row.get('row'):
            continue
        cell = int(p.row['row']), int(p.row['col'])
        d = out.setdefault(cell, dict(label=p.label, tries=0, values=[], capped=0))
        d['tries'] += 1
        for _, k in stiffness_rows([p], c0):
            if k >= p.k_max:
                d['capped'] += 1
            else:
                d['values'].append(round(k, 4))
    for d in out.values():
        v = d['values']
        d.update(n=len(v) + d['capped'], median=round(statistics.median(v), 4) if v else None,
                 low=min(v) if v else None, high=max(v) if v else None)
    return out


def page_view(presses, params, meta, selected=None):
    """标定页面和板记录共用的数据，可以转成 JSON。"""
    have = Counter(p.label for p in presses if p.compliance() is not None)
    tries = Counter(p.label for p in presses)
    try:
        c0, c0_text = fit_c0(presses), ''
    except ValueError as e:
        c0, c0_text = None, str(e)
    used = params.c0 if c0 is None else c0
    cells = cell_rows(presses, used)
    rows = []
    for label in reversed(LABELS):
        ks = [k for c in cells.values() if c['label'] == label for k in c['values']]
        rows.append(dict(label=label, name=NAMES[label], tries=tries[label], valid=have[label],
                         capped=sum(c['capped'] for c in cells.values() if c['label'] == label),
                         low=min(ks) if ks else None, high=max(ks) if ks else None,
                         median=round(statistics.median(ks), 4) if ks else None))
    try:
        bounds = {k: round(v, 4) for k, v in compute_thresholds(stiffness_rows(presses, used)).items()}
        bounds_text = ''
    except ValueError as e:
        bounds, bounds_text = None, str(e)
    curve = next((p for p in presses if p.key[1] == str(selected)), presses[-1] if presses else None)
    return dict(
        n=N, unit='N/mm', meta=meta, c0=None if c0 is None else round(c0, 5), c0_text=c0_text, c0_used=used,
        steel=dict(tries=tries[STEEL], valid=have[STEEL]), materials=rows, bounds=bounds, bounds_text=bounds_text,
        cells=[dict(cell=c, name=fmt(c), **d) for c, d in sorted(cells.items())],
        curve=None if curve is None else dict(
            title=f'{curve.key[0]} 第 {curve.key[1]} 次，{NAMES[curve.label]}', levels=[(d, f) for f, d in curve.levels],
            usable=curve.usable and curve.row['quality'] != Quality.INVALID.value))
