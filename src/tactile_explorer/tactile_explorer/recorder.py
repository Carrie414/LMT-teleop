"""实验记录：每次探索一个目录，目录名就是 run_id。

  run.json        开局时写：程序版本、启动命令、配置、地图编号。不含真实布局
  presses.csv     每次按压一行；levels.csv 每一级一行，用 run_id + press（= presses.csv 的 index）关联
  trajectory.csv  探头轨迹；一次按压对应 t_start 到 t 之间的行
  events.csv      开局、小车每一步、停车与恢复、结局
  result.json     结束时写：结局、核验和评分
  truth.json      结束时写：真实布局，只用于核验。materials 是 H/M/S，rows 是通行掩码（1 = 不能通行）
  scene.json      结束时写：仿真用的每格真实刚度和阻尼（见 scene.py）；真机没有

全部时刻 t 来自同一个单调时钟（秒），只能在同一局内比较；run.json 的 clock 给出它与日历时间的对应。
check_run.py 用这些文件独立复算一局。
"""
import csv
import json
import os
import time
from dataclasses import asdict
from pathlib import Path

from .maps import HARD, MEDIUM, SOFT, verify_run, wrong_material
from .provenance import program_info
from .scoring import SCORING_VERSION, exploration_score, optimal_reference, time_score
from .session import Outcome

PRESS_COLUMNS = ['index', 't', 'row', 'col', 'recommended_row', 'recommended_col', 'followed', 'attempt',
                 'decision', 'reason', 'stiffness', 'effective_stiffness', 'r2', 'end_force', 'end_depth',
                 'peak_force', 'speed', 'duration', 'slip', 'quality', 'stop', 'capped', 'compliance',
                 'bounces', 'counted', 'remaining_routes', 'newly_eliminated_routes', 'restored_routes', 'label', 't_start',
                 'run_id']
LEVEL_COLUMNS = ['press', 'row', 'col', 'level', 'force', 'depth', 'run_id']
EVENT_COLUMNS = ['t', 'event', 'detail']


class Recorder:
    def __init__(self, root, name=''):
        stamp = time.strftime('%Y%m%d_%H%M%S')
        base = Path(root).expanduser() / (f'{name}_{stamp}' if name else f'trial_{stamp}')
        self.dir, n = base, 1
        while self.dir.exists():  # 同一秒内重置多次也不覆盖
            n += 1
            self.dir = base.with_name(f'{base.name}_{n}')
        self.dir.mkdir(parents=True)
        self.run_id = self.dir.name
        self._written = self._events = 0
        self._begun = self._closed = self._track_lost = False
        self._result = self.scene = None
        self._open_tables()
        self._track_file = open(self.dir / 'trajectory.csv', 'w', encoding='utf-8', newline='')
        self._track = csv.writer(self._track_file)
        self._track.writerow(['t', 'x_mm', 'y_mm', 'height_mm', 'normal_force'])

    def _open_tables(self):
        self._press_file = open(self.dir / 'presses.csv', 'w', encoding='utf-8', newline='')
        self._press = csv.writer(self._press_file)
        self._press.writerow(PRESS_COLUMNS)
        self._level_file = open(self.dir / 'levels.csv', 'w', encoding='utf-8', newline='')
        self._level = csv.writer(self._level_file)
        self._level.writerow(LEVEL_COLUMNS)
        self._event_file = open(self.dir / 'events.csv', 'w', encoding='utf-8', newline='')
        self._event = csv.writer(self._event_file)
        self._event.writerow(EVENT_COLUMNS)

    def save(self, name, data):
        """先写临时文件再改名：文件要么完整，要么不存在，不会留下半个 JSON。"""
        path = self.dir / name
        part = path.with_name(name + '.part')
        part.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding='utf-8')
        os.replace(part, path)

    def begin(self, config, board=None, params=None, session=None, scene=None):
        """写 run.json。config：调用者的设置（地图编号、种子、从端参数……）；board 只取名称和各材料格数，不写布局。

        scene：仿真场景，只写版本、种子和指纹；各格数值留到结束时写进 scene.json。"""
        self.scene = scene
        info = {'run_id': self.run_id, 'scoring_version': SCORING_VERSION,
                'units': {'t': 's', 'length': 'mm', 'force': 'N', 'stiffness': 'N/mm'},
                'clock': {'monotonic': time.monotonic(), 'wall': time.strftime('%Y-%m-%dT%H:%M:%S%z')},
                'program': program_info(), 'config': config}
        if board is not None:
            info['map'] = {'name': board.name, 'n_hard': board.count(HARD), 'n_medium': board.count(MEDIUM),
                           'n_soft': board.count(SOFT), 'start': board.start, 'goal': board.goal}
        if scene is not None:
            info['scene'] = scene.summary()
        if session is not None:
            params = session.detector.params
            info.update(start=session.planner.start, goal=session.planner.goal, cell_size=session.cell_size,
                        time_limit=session.time_limit, times=asdict(session.planner.times))
        if params is not None:
            info['press'] = params.to_dict()
            info['material_model'] = params.material_model
        self.save('run.json', info)
        self._begun = True

    def sync(self, session):
        """写入 session 里还没有记录的全部按压和事件。一帧可能产生多条（显示端断线期间错过的按压）。"""
        if len(session.events) > self._events:
            for t, name, detail in session.events[self._events:]:
                self._event.writerow([f'{t:.4f}', name, detail])
            self._events = len(session.events)
            self._event_file.flush()
        for rec in session.presses[self._written:]:
            self.press(rec)

    def press(self, rec, label=''):
        if not self._track_file.closed:     # 每次按压后落盘，程序被强行终止也不丢；重试时轨迹文件已经关闭
            self._track_file.flush()
        r = rec.result
        cell, adv = rec.cell or ('', ''), rec.recommended or ('', '')
        self._press.writerow([rec.index, f'{rec.t:.4f}', *cell, *adv, int(rec.followed), rec.attempt,
                              rec.decision.name, r.reason, *(_num(v) for v in (
                                  r.stiffness, r.effective_stiffness, r.r2, r.end_force, r.end_depth,
                                  r.peak_force, r.speed, r.duration, r.slip)),
                              r.quality.value, r.stop.name, int(r.capped), _num(r.compliance), r.bounces,
                              int(rec.counted), rec.routes.remaining, rec.routes.newly_eliminated,
                              rec.routes.restored, label,
                              '' if rec.t_start is None else f'{rec.t_start:.4f}', self.run_id])
        for i, (force, depth) in enumerate(r.levels):
            self._level.writerow([rec.index, *cell, i, f'{force:.4f}', f'{depth:.4f}', self.run_id])
        self._press_file.flush()
        self._level_file.flush()
        self._written += 1

    def track(self, t, x, y, h, f):
        self._track.writerow([f'{t:.4f}', f'{x:.3f}', f'{y:.3f}', f'{h:.3f}', f'{f:.4f}'])

    def finish(self, session, meta=None, truth=None):
        """写 result.json。truth（真值板）只在这里用于核验和评分；没有或起终点对不上时不给参考值和分数。

        可以重复调用：成功之后直接返回第一次的结果；写入失败会关闭文件并抛出 OSError，再次调用时由 session
        重写按压和事件，不重复也不遗漏。result.json 最后写，它存在就表示这一局的记录已经写完。
        """
        if self._result is not None:
            return self._result
        try:
            result = self._finish(session, meta, truth)
        except BaseException:
            self._close_quietly()
            raise
        self._result = result
        return result

    def _finish(self, session, meta, truth):
        if not self._begun:
            self.begin({}, truth, session=session)
        if self._closed:       # 上次没有写完：表格从头重写
            self._open_tables()
            self._written = self._events = 0
        self.sync(session)
        self.close()
        reached = session.outcome is Outcome.DONE
        result = {
            **(meta or {}), 'run_id': self.run_id, 't_start': session.t_start, 't_end': session.t_end,
            'start': session.planner.start, 'goal': session.planner.goal,
            'outcome': session.outcome.value if session.finished else 'aborted',
            'scoring_version': SCORING_VERSION, 'score': None, 'legacy_time_score': None,
            **session.exploration_stats(),
            'optimal_path': None, 'optimal_path_length': None, 'optimal_presses': None, 'optimal_time': None,
            'actual_time': session.seconds, 'extra_time': None, 'time_limit': session.time_limit,
            'actual_presses': session.press_count, 'invalid_presses': session.invalid,
            'lost_presses': len(session.presses) - session.press_count,
            'operator_mistakes': session.mistakes, 'faults': session.faults,
            'bounces': sum(p.result.bounces for p in session.presses),
            'off_advice_presses': sum(p.counted and not p.followed for p in session.presses),
            'car_steps': session.car_steps, 'car_trail': session.car_trail, 'path': session.route or [],
            'passed_blocked': session.passed_blocked, 'link_times': session.link_times(),
            'material_model': session.detector.params.material_model, 'routes': session.routes.to_dict(),
            'cells': {f'{r},{c}': s.name for (r, c), s in session.planner.cells.items()},
        }
        if truth is not None and (truth.start, truth.goal) != (session.planner.start, session.planner.goal):
            result['truth_mismatch'], truth = True, None
        if truth is not None:
            ok, false_pass, false_block = verify_run(truth, session.planner.cells, session.car_trail, reached)
            ref = optimal_reference(truth, session.planner.times)
            result.update(correct=ok, false_pass=false_pass, false_block=false_block, board=truth.name,
                          truth=truth.rows, truth_materials=truth.materials,
                          wrong_material=wrong_material(truth, session.planner.cells), optimal_path=ref.path, optimal_path_length=ref.length,
                          optimal_presses=ref.presses, optimal_time=round(ref.seconds, 2))
            if ok:   # 没有安全到达终点：没有成绩
                probes = result['effective_probes']
                result.update(score=exploration_score(probes, ref.presses) if probes else None,
                              legacy_time_score=time_score(session.seconds, ref.seconds),
                              extra_time=round(max(0.0, session.seconds - ref.seconds), 2))
        if truth is not None:
            self.save_truth(truth)
        if self._track_lost:
            result['trajectory_incomplete'] = True
        self.save('result.json', result)
        return result

    def save_truth(self, truth):
        self.save('truth.json', {'run_id': self.run_id, 'board': truth.name, 'rows': truth.rows,
                                 'materials': truth.materials, 'start': truth.start, 'goal': truth.goal})
        if self.scene is not None:
            self.save('scene.json', {'run_id': self.run_id, **self.scene.to_dict()})

    def close(self):
        """关闭全部文件。有一个没写进磁盘就抛出 OSError，其余的照样关闭。"""
        self._closed, error = True, None
        for f in (self._press_file, self._level_file, self._event_file, self._track_file):
            try:
                f.close()
            except OSError as e:
                error = error or e
                self._track_lost = self._track_lost or f is self._track_file   # 轨迹不在内存里，补不回来
        if error:
            raise error

    def _close_quietly(self):
        try:
            self.close()
        except OSError:
            pass


def _num(v):
    return '' if v is None else ('inf' if v == float('inf') else f'{v:.5g}')
