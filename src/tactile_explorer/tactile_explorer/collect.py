"""批量采集：每格按 reps 次，每一次都有计划位编号。不依赖从端类型，只处理逐帧数据。

计划分 reps 轮，每轮 25 格各一次、顺序随机。每个计划位只留第一个有效测量（含“不确定”）；没按准、按到板外、
断线没看到接触、无效或故障的按压照样记录，但不占用计划位，同一位再按，最多 max_attempts 次。

  plan.csv      计划位编号、轮次和格子。续采时 done_in = 之前已完成它的 run_id，attempts_before = 之前按过几次
  collect.csv   每次按压一行，press = presses.csv 的 index：计划格、实测接触格和坐标、第几次尝试、状态
  collect.json  结束时写：是否完整、续采自哪一批

presses.csv 里的格子和标签都是实测接触的那一格；核对用 check_collect.py。
"""
import csv
import json
import random
from dataclasses import dataclass
from pathlib import Path

from .maps import MATERIAL_LABEL
from .planner import N
from .press import AssistTracker, Quality, lost_press
from .route_planner import RouteStats
from .session import PressRecord, cell_at, fmt

PLAN_COLUMNS = ['plan_id', 'round', 'row', 'col', 'attempts_before', 'done_in']
COLLECT_COLUMNS = ['press', 'plan_id', 'attempt', 'planned_row', 'planned_col', 'actual_row', 'actual_col', 'x_mm', 'y_mm',
                   'status', 'run_id']
NO_ROUTES = RouteStats(0, 0, 0, 0)   # 批量采集不规划路线
SAME = ('backend', 'map', 'seed', 'n_soft', 'n_blocked', 'medium_share', 'physics_sha', 'reps', 'realistic', 'follower_args',
        'follower_sha256')   # 续采时必须相同
STATUS = {'ok': '有效', 'invalid': '无效', 'off_target': '按偏到别的格', 'off_board': '按在板外', 'lost': '断线，没看到接触'}


@dataclass
class Slot:
    plan_id: int
    round: int
    cell: tuple
    attempts: int = 0
    done_in: str = ''


def make_plan(reps, seed):
    rng, slots = random.Random(seed), []
    for n in range(1, reps + 1):
        cells = [(r, c) for r in range(N) for c in range(N)]
        rng.shuffle(cells)
        slots += [Slot(len(slots) + i, n, cell) for i, cell in enumerate(cells, start=1)]
    return slots


def _read(path):
    with open(path, encoding='utf-8', newline='') as f:
        return list(csv.DictReader(f))


def part_of(folder):
    """这个目录是同一批里的第几段，从 0 开始。"""
    return json.loads((Path(folder) / 'run.json').read_text(encoding='utf-8'))['config']['part']


def resume_plan(folder, config, press):
    """读上一批的进度，返回接着做的计划。只读，不改旧目录。条件不同就不能续采，要另立批次。"""
    folder = Path(folder)
    old = json.loads((folder / 'run.json').read_text(encoding='utf-8'))
    changed = [k for k in SAME if old['config'].get(k) != config.get(k)] + (['press'] if old['press'] != press else [])
    if changed:
        raise ValueError(f'不能续采 {folder.name}：{"、".join(changed)} 与上一批不同，请另立批次')
    slots = [Slot(int(r['plan_id']), int(r['round']), (int(r['row']), int(r['col'])), int(r['attempts_before']),
                  r['done_in']) for r in _read(folder / 'plan.csv')]
    by_id = {s.plan_id: s for s in slots}
    for r in _read(folder / 'collect.csv'):
        slot = by_id[int(r['plan_id'])]
        slot.attempts = int(r['attempt'])
        if r['status'] == 'ok':
            slot.done_in = old['run_id']
    return slots


def collect(board, params, link, recorder, slots, cell_size, max_attempts=3, resumed_from=None, say=print):
    """按计划采集，返回 [(Slot, 状态, PressRecord)]。中途退出（含异常）也会写好 collect.json，可以续采。"""
    with open(recorder.dir / 'plan.csv', 'w', encoding='utf-8', newline='') as f:
        w = csv.writer(f)
        w.writerow(PLAN_COLUMNS)
        w.writerows([s.plan_id, s.round, *s.cell, s.attempts, s.done_in] for s in slots)
    before = {s.plan_id: s.attempts for s in slots}
    tracker, records = AssistTracker(params), []

    def current():
        return next((s for s in slots if not s.done_in and s.attempts - before[s.plan_id] < max_attempts), None)

    def add(t, slot, result, seen):
        cell = cell_at(*tracker.origin, cell_size) if seen else None
        status = ('lost' if not seen else 'off_board' if cell is None else 'off_target' if cell != slot.cell else
                  'invalid' if result.quality in (Quality.INVALID, Quality.FAULT) else 'ok')
        slot.attempts += 1
        if status == 'ok':
            slot.done_in = recorder.run_id
        rec = PressRecord(len(records) + 1, t, cell, slot.cell, cell == slot.cell, slot.attempts, result, result.verdict,
                          counted=seen, routes=NO_ROUTES, t_start=tracker.began if seen else None)
        records.append((slot, status, rec))
        recorder.press(rec, '' if cell is None else MATERIAL_LABEL[board.material(cell)])
        out.writerow([rec.index, slot.plan_id, slot.attempts, *slot.cell, *(cell or ('', '')),
                      *((f'{v:.3f}' for v in tracker.origin) if seen else ('', '')),
                      status, recorder.run_id])
        table.flush()
        if status != 'ok':
            say(f'计划位 {slot.plan_id}（{fmt(slot.cell)}）第 {slot.attempts} 次：{STATUS[status]}'
                + (f'（{fmt(cell)}）' if status == 'off_target' else f'（{result.reason}）' if status == 'invalid' else ''))
        elif sum(bool(s.done_in) for s in slots) % 25 == 0:
            say(f'已完成 {sum(bool(s.done_in) for s in slots)}/{len(slots)} 个计划位')

    table = open(recorder.dir / 'collect.csv', 'w', encoding='utf-8', newline='')
    out = csv.writer(table)
    out.writerow(COLLECT_COLUMNS)
    try:
        for frame in link.frames(lambda: current().cell if current() else None):
            if current() is None:
                break
            if frame is None:
                tracker.gap()
                continue
            t, x, y, h, f, press = frame
            recorder.track(t, x, y, h, f)
            _, result = tracker.update(t, x, y, press)
            for _ in range(tracker.lost):       # 断线期间整次错过：不知道按的是哪一格
                if current():
                    add(t, current(), lost_press(), seen=False)
            if result is not None and current():
                add(t, current(), result, seen=tracker.origin is not None)
            if current() is None:
                break
    finally:
        table.close()
        filled = sum(bool(s.done_in) for s in slots)
        recorder.close()
        recorder.save_truth(board)
        recorder.save('collect.json', {'run_id': recorder.run_id, 'complete': filled == len(slots), 'filled': filled,
                                       'planned': len(slots), 'presses': len(records), 'resumed_from': resumed_from})
    return records
