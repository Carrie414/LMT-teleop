"""实验记录：每次探索一个目录，写 presses.csv、levels.csv、trajectory.csv 和 result.json。"""
import csv
import json
import time
from pathlib import Path

from .maps import verify_run
from .scoring import SCORING_VERSION, optimal_reference, time_score
from .session import Outcome

PRESS_COLUMNS = ['index', 't', 'row', 'col', 'recommended_row', 'recommended_col', 'followed', 'attempt',
                 'decision', 'reason', 'stiffness', 'effective_stiffness', 'r2', 'end_force', 'end_depth',
                 'peak_force', 'speed', 'duration', 'slip', 'quality', 'stop', 'capped', 'compliance',
                 'bounces', 'counted', 'remaining_routes', 'newly_eliminated_routes', 'restored_routes', 'label']
LEVEL_COLUMNS = ['press', 'row', 'col', 'level', 'force', 'depth']


class Recorder:
    def __init__(self, root, name=''):
        stamp = time.strftime('%Y%m%d_%H%M%S')
        base = Path(root).expanduser() / (f'{name}_{stamp}' if name else f'trial_{stamp}')
        self.dir, n = base, 1
        while self.dir.exists():  # 同一秒内重置多次也不覆盖
            n += 1
            self.dir = base.with_name(f'{base.name}_{n}')
        self.dir.mkdir(parents=True)
        self._written = 0
        self._press_file = open(self.dir / 'presses.csv', 'w', encoding='utf-8', newline='')
        self._press = csv.writer(self._press_file)
        self._press.writerow(PRESS_COLUMNS)
        self._level_file = open(self.dir / 'levels.csv', 'w', encoding='utf-8', newline='')
        self._level = csv.writer(self._level_file)
        self._level.writerow(LEVEL_COLUMNS)
        self._track_file = open(self.dir / 'trajectory.csv', 'w', encoding='utf-8', newline='')
        self._track = csv.writer(self._track_file)
        self._track.writerow(['t', 'x_mm', 'y_mm', 'height_mm', 'normal_force'])

    def sync(self, session):
        """写入 session 里还没有记录的全部按压。一帧可能产生多条（显示端断线期间错过的按压）。"""
        for rec in session.presses[self._written:]:
            self.press(rec)

    def press(self, rec, label=''):
        self._written += 1
        r = rec.result
        cell, adv = rec.cell or ('', ''), rec.recommended or ('', '')
        self._press.writerow([rec.index, f'{rec.t:.4f}', *cell, *adv, int(rec.followed), rec.attempt,
                              rec.decision.name, r.reason, *(_num(v) for v in (
                                  r.stiffness, r.effective_stiffness, r.r2, r.end_force, r.end_depth,
                                  r.peak_force, r.speed, r.duration, r.slip)),
                              r.quality.value, r.stop.name, int(r.capped), _num(r.compliance), r.bounces,
                              int(rec.counted), rec.routes.remaining, rec.routes.newly_eliminated,
                              rec.routes.restored, label])
        for i, (force, depth) in enumerate(r.levels):
            self._level.writerow([rec.index, *cell, i, f'{force:.4f}', f'{depth:.4f}'])
        self._press_file.flush()
        self._level_file.flush()

    def track(self, t, x, y, h, f):
        self._track.writerow([f'{t:.4f}', f'{x:.3f}', f'{y:.3f}', f'{h:.3f}', f'{f:.4f}'])

    def finish(self, session, meta=None, truth=None):
        """写 result.json。truth（真值板）只在这里用于核验和评分；没有或起终点对不上时不给参考值和分数。"""
        self.sync(session)
        reached = session.outcome is Outcome.DONE
        result = {
            **(meta or {}),
            'start': session.planner.start, 'goal': session.planner.goal,
            'outcome': session.outcome.value if session.finished else 'aborted',
            'scoring_version': SCORING_VERSION, 'score': None,
            'optimal_path': None, 'optimal_path_length': None, 'optimal_presses': None, 'optimal_time': None,
            'actual_time': session.seconds, 'extra_time': None, 'time_limit': round(session.time_limit, 2),
            'actual_presses': session.press_count, 'invalid_presses': session.invalid,
            'lost_presses': len(session.presses) - session.press_count,
            'operator_mistakes': session.mistakes, 'faults': session.faults,
            'bounces': sum(p.result.bounces for p in session.presses),
            'off_advice_presses': sum(p.counted and not p.followed for p in session.presses),
            'car_steps': session.car_steps, 'car_trail': session.car_trail, 'path': session.route or [],
            'passed_soft': session.passed_soft, 'routes': session.routes.to_dict(),
            'cells': {f'{r},{c}': s.name for (r, c), s in session.planner.cells.items()},
        }
        if truth is not None and (truth.start, truth.goal) != (session.planner.start, session.planner.goal):
            result['truth_mismatch'], truth = True, None
        if truth is not None:
            ok, false_pass, false_block = verify_run(truth, session.planner.cells, session.car_trail, reached)
            ref = optimal_reference(truth, session.planner.times)
            result.update(correct=ok, false_pass=false_pass, false_block=false_block, board=truth.name,
                          truth=truth.rows, optimal_path=ref.path, optimal_path_length=ref.length,
                          optimal_presses=ref.presses, optimal_time=round(ref.seconds, 2))
            if ok:   # 没有安全到达终点：没有成绩
                result.update(score=time_score(session.seconds, ref.seconds),
                              extra_time=round(max(0.0, session.seconds - ref.seconds), 2))
        (self.dir / 'result.json').write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding='utf-8')
        self.close()
        return result

    def close(self):
        self._press_file.close()
        self._level_file.close()
        self._track_file.close()


def _num(v):
    return '' if v is None else ('inf' if v == float('inf') else f'{v:.5g}')
