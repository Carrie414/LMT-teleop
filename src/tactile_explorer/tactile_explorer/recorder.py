"""实验记录：每次探索一个目录，写 presses.csv、trajectory.csv 和 result.json。"""
import csv
import json
import time
from pathlib import Path

from .maps import verify

PRESS_COLUMNS = ['index', 't', 'row', 'col', 'recommended_row', 'recommended_col', 'followed', 'attempt',
                 'decision', 'reason', 'stiffness', 'effective_stiffness', 'r2', 'end_force', 'end_depth',
                 'peak_force', 'speed', 'duration', 'slip', 'label']


class Recorder:
    def __init__(self, root, name=''):
        stamp = time.strftime('%Y%m%d_%H%M%S')
        base = Path(root).expanduser() / (f'{name}_{stamp}' if name else f'trial_{stamp}')
        self.dir, n = base, 1
        while self.dir.exists():  # 同一秒内重置多次也不覆盖
            n += 1
            self.dir = base.with_name(f'{base.name}_{n}')
        self.dir.mkdir(parents=True)
        self._press_file = open(self.dir / 'presses.csv', 'w', encoding='utf-8', newline='')
        self._press = csv.writer(self._press_file)
        self._press.writerow(PRESS_COLUMNS)
        self._track_file = open(self.dir / 'trajectory.csv', 'w', encoding='utf-8', newline='')
        self._track = csv.writer(self._track_file)
        self._track.writerow(['t', 'x_mm', 'y_mm', 'height_mm', 'normal_force'])

    def press(self, rec, label=''):
        r = rec.result
        cell, adv = rec.cell or ('', ''), rec.recommended or ('', '')
        self._press.writerow([rec.index, f'{rec.t:.4f}', *cell, *adv, int(rec.followed), rec.attempt,
                              rec.decision.name, r.reason, *(_num(v) for v in (
                                  r.stiffness, r.effective_stiffness, r.r2, r.end_force, r.end_depth,
                                  r.peak_force, r.speed, r.duration, r.slip)), label])
        self._press_file.flush()

    def track(self, t, x, y, h, f):
        self._track.writerow([f'{t:.4f}', f'{x:.3f}', f'{y:.3f}', f'{h:.3f}', f'{f:.4f}'])

    def finish(self, session, meta=None, truth=None):
        """写 result.json。truth（真值板）只在这里用于核验。"""
        path = session.advice.path
        result = {
            **(meta or {}),
            'policy': session.planner.policy,
            'start': session.planner.start, 'goal': session.planner.goal,
            'outcome': session.advice.action.value if session.finished else 'aborted',
            'total_presses': len(session.presses),
            'moves': session.moves, 'backtracks': session.backtracks,
            'duration_s': (session.t_end - session.t_start) if session.t_end is not None else None,
            'off_advice_presses': sum(not p.followed for p in session.presses),
            'path': path,
            'cells': {f'{r},{c}': s.name for (r, c), s in session.planner.cells.items()},
        }
        if truth is not None:
            ok, false_pass, false_block = verify(truth, session.planner.cells, path)
            result.update(correct=ok, false_pass=false_pass, false_block=false_block,
                          true_length=truth.shortest_length(), board=truth.name)
        (self.dir / 'result.json').write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding='utf-8')
        self.close()
        return result

    def close(self):
        self._press_file.close()
        self._track_file.close()


def _num(v):
    return '' if v is None else ('inf' if v == float('inf') else f'{v:.5g}')
