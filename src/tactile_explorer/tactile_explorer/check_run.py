"""从日志独立复算一局，检查四份日志能否互相关联、结论和分数是否站得住。

  python3 -m tactile_explorer.check_run logs/explore                 # 检查目录下的每一局
  python3 -m tactile_explorer.check_run logs/explore/<run_id> --trace   # 另外打印从按压到评分的追溯表

  python3 -m tactile_explorer.check_run logs/explore --roster 名单.csv   # 名单（格式见 roster.py）里缺的局也算不通过

一局损坏不影响其他局。批量采集（mock_game collect）的记录用 check_collect 检查。
只读文件，只用标准库；刚度、路线数、理想用时和分数都在这里另写一遍，不调用 press / route_planner / scoring，
否则同一个错误会在两边同时出现。发现问题时退出码为 1。
"""
import argparse
import csv
import io
import json
import math
import re
import sys
from pathlib import Path

from .roster import match, read_roster

N = 5
FILES = ('run.json', 'presses.csv', 'levels.csv', 'trajectory.csv', 'events.csv', 'result.json')
HEADERS = {
    'presses.csv': ('index t t_start row col attempt decision reason stiffness end_force end_depth quality stop capped '
                    'counted remaining_routes newly_eliminated_routes restored_routes run_id').split(),
    'levels.csv': 'press row col level force depth run_id'.split(),
    'trajectory.csv': 't x_mm y_mm height_mm normal_force'.split(),
    'events.csv': 't event detail'.split()}
SLACK = 2e-3        # 不同日志之间对时刻的余量 (s)
TICK = 1.1e-4       # CSV 里的时刻保留 4 位小数；只用来对账，不用来判断是否超时
FRAME = 0.02        # 只为兼容 2027-01-01 之前的日志：那时恢复后的一步从最后一个停车帧算起，比 release 早一帧 (s)
READINGS = {'硬': 'HARD', '中': 'MEDIUM', '软': 'SOFT'}
BLOCKED = ('MEDIUM', 'SOFT')     # 不能通行
MATERIALS = {'H': 'HARD', 'M': 'MEDIUM', 'S': 'SOFT'}
LEGACY = 'time_efficiency_v1'
SCORING = 'exploration_v2'
MIN_FORCE_STEP = 0.3   # 力差小于它时刚度没有意义 (N)
ROUND = 1e-4           # 日志里的力和深度保留 4 位小数


def name(cell):
    return f'{"ABCDE"[cell[1]]}{cell[0] + 1}'


def neighbours(cell):
    for dr, dc in ((0, 1), (1, 0), (0, -1), (-1, 0)):
        r, c = cell[0] + dr, cell[1] + dc
        if 0 <= r < N and 0 <= c < N:
            yield r, c


def simple_paths(start, goal, blocked=()):
    """起点到终点所有不重复经过格子的路线。"""
    out, path = [], [start]

    def walk(cell):
        if cell == goal:
            out.append(tuple(path))
            return
        for nxt in neighbours(cell):
            if nxt not in path and nxt not in blocked:
                path.append(nxt)
                walk(nxt)
                path.pop()
    walk(start)
    return out


def ideal_seconds(rows, start, goal, times):
    """知道真实布局时最快多久：最短可通行路线逐格按，小车同时跟进。返回 (秒, 步数)。"""
    blocked = {(r, c) for r in range(N) for c in range(N) if rows[r][c] == '1'}
    paths = simple_paths(start, goal, blocked)
    if not paths:
        return None
    # 相邻格距离都是 1，所以等长路线用时相同：第 i 格在 i × (移动 + 按压) 时确认，小车确认后才能开进去
    steps, car = min(map(len, paths)) - 1, 0.0
    for i in range(1, steps + 1):
        car = max(car, i * (times['travel'] + times['press'])) + times['car']
    return car, steps


def _num(text):
    return None if text in ('', None) else float(text)


def near(a, b, tol):
    """两个数相差不超过 tol。缺失或不是有效数字时一律不算相等。"""
    return all(isinstance(v, (int, float)) and math.isfinite(v) for v in (a, b)) and abs(a - b) <= tol


def finite(*values):
    return all(v is not None and math.isfinite(v) for v in values)


class Run:
    FILES, HEADERS = FILES, HEADERS
    CHECKS = ('_ids', '_presses', '_counts', '_levels', '_trajectory', '_map', '_car', '_ending', '_score')

    def __init__(self, folder):
        self.dir, self.errors, self.notes = Path(folder), [], []
        self.trail, self.hold_seconds, self.seconds, self.ideal, self.score = [], 0.0, None, None, None
        self.ok = self._guard('_load') is True
        if self.ok:
            for check in self.CHECKS:
                self._guard(check)

    def _guard(self, check):
        """一项检查自己出错时，记为这一局的问题，不影响其余检查和其他局。"""
        try:
            return getattr(self, check)()
        except Exception as e:    # 坏数据的样子没法穷举
            self.bad(f'数据损坏，检查 {check.strip("_")} 无法完成：{type(e).__name__}: {e}')
            return None

    def bad(self, text):
        self.errors.append(text)

    # ---------------- 读取 ----------------
    def _text(self, name):
        with open(self.dir / name, encoding='utf-8', newline='') as h:
            return h.read()

    def _load(self):
        missing = [f for f in dict.fromkeys(self.FILES) if not (self.dir / f).is_file()]
        if missing:
            self.bad(f'缺少文件：{"、".join(missing)}')
            return False
        try:
            self.run, self.result = (json.loads((self.dir / f).read_text(encoding='utf-8'))
                                     for f in ('run.json', self.FILES[-1]))
            tables = {}
            for f, need in self.HEADERS.items():
                with io.StringIO(self._text(f), newline='') as h:
                    reader = csv.DictReader(h)
                    lost = set(need) - set(reader.fieldnames or ())
                    if lost:
                        self.bad(f'{f} 缺少列：{"、".join(sorted(lost))}')
                        return False
                    tables[f] = list(reader)
                    if any(None in row or None in row.values() for row in tables[f]):
                        self.bad(f'{f} 有一行的列数不对，文件可能没有写完')
                        return False
            self.presses, self.levels = tables['presses.csv'], tables['levels.csv']
            for p in self.presses:
                p['cell'] = (int(p['row']), int(p['col'])) if p['row'] else None
                for k in ('index', 'remaining_routes', 'newly_eliminated_routes', 'restored_routes', 'attempt'):
                    p[k] = int(p[k])
                for k in ('t', 't_start', 'stiffness', 'end_force', 'end_depth'):
                    p[k] = _num(p[k])
            for v in self.levels:
                v.update(press=int(v['press']), level=int(v['level']), force=float(v['force']), depth=float(v['depth']))
            self.track = [tuple(float(row[k]) for k in HEADERS['trajectory.csv']) for row in tables['trajectory.csv']]
            self.tables = tables
            self.events = [(float(e['t']), e['event'], e['detail']) for e in tables.get('events.csv', ())]
            truth = self.dir / 'truth.json'
            self.truth = json.loads(truth.read_text(encoding='utf-8')) if truth.is_file() else None
        except (ValueError, KeyError) as e:
            self.bad(f'文件内容读不出来：{e!r}')
            return False
        return True

    # ---------------- 关联 ----------------
    def _ids(self):
        want = self.dir.name
        found = {self.FILES[-1]: {self.result.get('run_id')}} if self.result else {}
        found |= {'run.json': {self.run.get('run_id')},
                 'presses.csv': {p['run_id'] for p in self.presses}, 'levels.csv': {v['run_id'] for v in self.levels}}
        if self.truth:
            found['truth.json'] = {self.truth.get('run_id')}
        for f, ids in found.items():
            if ids - {want}:
                self.bad(f'{f} 的 run_id 是 {sorted(map(str, ids))}，与目录名 {want} 不一致')
        program = self.run.get('program', {})
        if program.get('git_sha') is None:
            self.notes.append('没有提交号（不在 Git 仓库里运行）')
        elif program.get('git_dirty'):
            self.notes.append('运行时有未提交的修改，提交号不能代表实际代码')

    def _presses(self):
        index = [p['index'] for p in self.presses]
        if index != list(range(1, len(index) + 1)):
            self.bad(f'presses.csv 的编号不是 1–{len(index)} 连续不重复：{index}')
        before = -math.inf
        for p in self.presses:
            i, valid = p['index'], p['quality'] in ('ok', 'uncertain')
            if not finite(p['t']) or p['t_start'] is not None and not finite(p['t_start']):
                self.bad(f'第 {i} 次按压的 t 或 t_start 不是有效数字')
                continue
            for k in ('stiffness', 'end_force', 'end_depth'):    # 数据异常而作废的按压，终点力和深度允许是 nan
                if p[k] is not None and not finite(p[k]) and (valid or k == 'stiffness'):
                    self.bad(f'第 {i} 次按压的 {k} 不是有效数字：{p[k]}')
            if p['t'] < before - SLACK:
                self.bad(f'第 {i} 次按压的时刻比上一次早')
            if p['t_start'] is not None and not before - SLACK <= p['t_start'] <= p['t'] + SLACK:
                self.bad(f'第 {i} 次按压的起止时刻不对：{p["t_start"]} – {p["t"]}，上一次结束于 {before}')
            if p['t_start'] is None and p['counted'] == '1':
                self.bad(f'第 {i} 次按压计入次数，却没有起始时刻')
            if p['quality'] != 'ok' and not p['reason']:
                self.bad(f'第 {i} 次按压无效，但没有写原因')
            before = max(before, p['t'])

    def _counts(self):
        for key, value in (('actual_presses', sum(p['counted'] == '1' for p in self.presses)),
                           ('lost_presses', sum(p['counted'] == '0' for p in self.presses)),
                           ('invalid_presses', sum(p['counted'] == '1' and p['quality'] == 'invalid'
                                                   for p in self.presses)),
                           ('off_advice_presses', sum(p['counted'] == '1' and p['followed'] == '0' for p in self.presses)),
                           ('operator_mistakes', sum(p['reason'].startswith(('无效：', '低质量')) for p in self.presses)),
                           ('bounces', sum(int(p['bounces']) for p in self.presses))):
            if self.result[key] != value:
                self.bad(f'result.json 的 {key} = {self.result[key]}，按 presses.csv 应为 {value}')
        faults = sum(p['quality'] == 'fault' for p in self.presses)
        if not self.result['faults'] >= faults:     # 悬空时的故障不在 presses.csv 里，所以只查下限
            self.bad(f"result.json 的 faults = {self.result['faults']}，presses.csv 里已有 {faults} 次")

    def _levels(self):
        known = {p['index']: p for p in self.presses}
        groups = {}
        for v in self.levels:
            groups.setdefault(v['press'], []).append(v)
        for i in groups.keys() - known.keys():
            self.bad(f'levels.csv 里的第 {i} 次按压在 presses.csv 里没有')
        params = self.run.get('press') or {}
        for i, p in known.items():
            rows = groups.get(i, [])
            if [v['level'] for v in rows] != list(range(len(rows))):
                self.bad(f'第 {i} 次按压的级数不连续：{[v["level"] for v in rows]}')
                continue
            if any((_num(v['row']), _num(v['col'])) != (p['cell'] or (None, None)) for v in rows):
                self.bad(f'第 {i} 次按压在 levels.csv 和 presses.csv 里不是同一格')
            if p['quality'] == 'ok' and p['stop'] != 'NONE':      # 旧方法（stream）没有分级数据
                self._recompute(p, [(v['force'], v['depth']) for v in rows], params)

    def _recompute(self, p, points, params):
        """由各级的力和深度重新算刚度和软硬。"""
        i, held = p['index'], len(points)
        if p['stop'] == 'DEPTH' and points and p['end_force'] - points[-1][0] >= MIN_FORCE_STEP:
            points = points + [(p['end_force'], p['end_depth'])]
        if not finite(*(v for point in points for v in point)):
            self.bad(f'第 {i} 次按压的各级数据里有无效数字')
            return
        if len(points) < 2 or (p['stop'] == 'HARD' and held < 3):
            self.bad(f'第 {i} 次按压有结论（{p["reason"]}），但只有 {held} 级数据')
            return
        # 每一段扣除系统变形后的柔度 (mm/N)；刚度是它的倒数，柔度接近 0 时不能相除
        c0, k_max = params['c0'], params['k_max']

        def own(a, b):
            return (b[1] - a[1]) / (b[0] - a[0]) - c0
        # 与在线相同的有效性要求；日志保留 4 位小数，两个数相减最多差 1e-4
        if any(b[0] - a[0] < MIN_FORCE_STEP - ROUND for a, b in zip(points, points[1:])):
            self.bad(f'第 {i} 次按压的相邻两级力差不足 {MIN_FORCE_STEP} N，不能算刚度')
            return
        pairs = [(b[0] - a[0], b[1] - a[1]) for j, a in enumerate(points) for b in points[j + 1:]]
        tol = params['depth_tol'] + ROUND
        if any(dx < -tol for _, dx in pairs):
            self.bad(f'第 {i} 次按压的力在增加，深度却反向，不应得出结论')
            return
        if any(dx - c0 * df < -tol - ROUND * c0 for df, dx in pairs):
            self.bad(f'第 {i} 次按压扣除 c0 后位移明显为负，不应得出结论')
            return
        parts = [own(a, b) for a, b in zip(points, points[1:])]
        if p['stop'] == 'HARD':
            c = own(points[-3], points[-1])
            fits = max(parts[-2:]) <= 1.01 / params['k_hard_min']
            verdict = '硬' if fits else '不确定'
        else:
            c = own(points[held - 2], points[held - 1]) if held >= 2 else parts[-1]
            verdict = self._slow_verdict(c, parts, params)
        said = p['reason'] if p['reason'] in READINGS else '不确定'
        if said != verdict and not (said == '不确定' and p['reason'].startswith('临界')):
            self.bad(f'第 {i} 次按压记为“{p["reason"]}”，按各级数据应为“{verdict}”')
        p['recomputed'] = k_max if c * k_max < 1 else 1 / c
        if (c * k_max < 1) != (p['capped'] == '1') and not near(c * k_max, 1, 0.01):
            self.bad(f'第 {i} 次按压的 capped = {p["capped"]}，与各级数据不符')
        if not near(p['stiffness'], p['recomputed'], 0.02 * p['recomputed']):
            self.bad(f'第 {i} 次按压的刚度记为 {p["stiffness"]}，按各级数据应为 {p["recomputed"]:.4g}')

    @staticmethod
    def _slow_verdict(c, parts, params):
        """正常压到最后的按压。c：最后两个保持级的柔度；parts：每一段的柔度。用柔度比较，留 1% 舍入余量。

        2027-01 之前的记录没有 k_medium_*，按当时的软硬二分类复算。"""
        if min(parts) >= 0.99 / params['k_soft_max']:
            return '软'
        lo, hi = params.get('k_medium_min', 0), params.get('k_medium_max', 0)
        if hi and len(parts) >= 2 and 0.99 / hi <= c <= 1.01 / lo and all(
                0.99 / params['k_hard_min'] < v < 1.01 / params['k_soft_max'] for v in parts):
            return '中'
        return '不确定'

    def _trajectory(self):
        times = [row[0] for row in self.track]
        if not finite(*times):
            self.bad('trajectory.csv 的时刻里有无效数字')
            return
        if any(b < a for a, b in zip(times, times[1:])):
            self.bad('trajectory.csv 的时间倒退')
        gaps = [(a, b) for a, b in zip(times, times[1:]) if b - a > 0.3]
        if gaps:
            self.notes.append(f'轨迹有 {len(gaps)} 处超过 0.3 s 的中断，最长 {max(b - a for a, b in gaps):.2f} s')
        for p in self.presses:
            if not finite(p['t_start'], p['t']):
                continue
            rows = [r for r in self.track if p['t_start'] - SLACK <= r[0] <= p['t'] + SLACK]
            p['samples'] = len(rows)
            if not rows:
                self.bad(f'第 {p["index"]} 次按压期间没有轨迹数据，请检查时钟是否一致')
                continue
            contact = self._contact(p['t_start'], rows)
            if contact is None:
                self.bad(f'第 {p["index"]} 次按压的接触时刻有多帧，位置落在不同的格子，无法确定按的是哪一格')
                continue
            x, y = contact                    # 接触瞬间的位置决定按的是哪一格
            p['xy'] = x, y
            if not finite(x, y):
                self.bad(f'第 {p["index"]} 次按压接触时的位置不是有效数字')
                continue
            at = self._cell(x, y)
            if at != p['cell']:
                self.bad(f'第 {p["index"]} 次按压记在 {p["cell"] and name(p["cell"])}，'
                         f'轨迹显示在 {at and name(at)}：检查行列是否写反')

    def _cell(self, x, y):
        size = self.run['cell_size']
        r, c = math.floor(N / 2 - y / size), math.floor(x / size + N / 2)
        return (r, c) if 0 <= r < N and 0 <= c < N else None

    def _contact(self, t, rows):
        """接触瞬间的 (x, y)：优先时刻完全相同的帧，其次是余量内最近的帧。同样近的几帧落在不同格子时返回 None。"""
        best = min(abs(r[0] - t) for r in rows)
        if best > SLACK:                     # 前后都没有足够近的帧：只能用接触之后的第一帧
            return rows[0][1:3]
        near_rows = [r for r in rows if abs(r[0] - t) <= best + 1e-9]
        if all(finite(*r[1:3]) for r in near_rows) and len({self._cell(*r[1:3]) for r in near_rows}) > 1:
            return None
        return near_rows[0][1:3]

    # ---------------- 地图和路线 ----------------
    def _map(self):
        self.start, self.goal = tuple(self.run['start']), tuple(self.run['goal'])
        for k in ('start', 'goal'):
            if self.result[k] != self.run[k]:
                self.bad(f'result.json 的 {k} = {self.result[k]}，run.json 是 {self.run[k]}')
        model = 'three_class_v1' if (self.run.get('press') or {}).get('k_medium_max') else 'two_class_v1'
        for f, data in (('run.json', self.run), ('result.json', self.result)):      # 旧记录没有这一项
            if data.get('material_model', model) != model:
                self.bad(f"{f} 的 material_model = {data['material_model']}，按压参数对应的是 {model}")
        cells = {(r, c): 'UNKNOWN' for r in range(N) for c in range(N)}
        cells[self.start] = 'HARD'
        paths = [frozenset(p) for p in simple_paths(self.start, self.goal)]
        possible, self.history = set(range(len(paths))), [(-math.inf, dict(cells))]
        read = {}
        for p in self.presses:
            cell = p['cell']
            if cell is None:
                continue
            i, old, new = p['index'], cells[cell], p['decision']
            if p['reason'] in READINGS:
                read.setdefault(cell, set()).add(READINGS[p['reason']])
            if p['quality'] in ('invalid', 'fault') and new != old:
                self.bad(f'第 {i} 次按压无效，{name(cell)} 却从 {old} 变成 {new}')
            # 旧方法的原因文字更长，只对逐级加力的记录核对“有读数才有结论”
            if new != old and new in READINGS.values() and p['stop'] != 'NONE' and new not in read.get(cell, ()):
                self.bad(f'第 {i} 次按压后 {name(cell)} 记为 {new}，但从没有测到过这个结果')
            cells[cell] = new
            blocked = {c for c, s in cells.items() if s in BLOCKED}
            now = {k for k, path in enumerate(paths) if not path & blocked}
            count = (len(now), len(possible - now), len(now - possible))
            if count != (p['remaining_routes'], p['newly_eliminated_routes'], p['restored_routes']):
                self.bad(f'第 {i} 次按压后的路线数（剩余、新排除、恢复）应为 {count}，记录为 '
                         f'{(p["remaining_routes"], p["newly_eliminated_routes"], p["restored_routes"])}')
            possible = now
            self.history.append((p['t'], dict(cells)))
        final = {tuple(map(int, k.split(','))): v for k, v in self.result['cells'].items()}
        if final != cells:
            self.bad(f'result.json 的地图与逐次按压的结果不一致：{[name(c) for c in cells if cells[c] != final.get(c)]}')
        last = self.presses[-1] if self.presses else None
        if last and last['cell'] and self.result['routes']['remaining_routes'] != last['remaining_routes']:
            self.bad(f"result.json 的剩余路线数 {self.result['routes']['remaining_routes']} 与最后一次按压不一致")

    def _car(self):
        linked = False
        step, at, last, held, before = self.run['times']['car'], self.start, None, None, -math.inf
        self.trail, self.hold_seconds, early = [self.start], 0.0, 0.0
        for line, (t, kind, detail) in enumerate(self.events, start=2):
            where = f'events.csv 第 {line} 行'
            if not finite(t) or t < before:
                self.bad(f'{where}：时刻 {t} 无效或倒退')
                continue
            before = t
            if kind == 'start':
                last = t
            elif kind == 'hold':
                if held is not None:
                    self.bad(f'{where}：重复的 hold，上一次停车还没有 release')
                    continue
                held = t
            elif kind == 'release':
                if held is None:
                    self.bad(f'{where}：孤立的 release，前面没有 hold')
                    continue
                self.hold_seconds += t - held
                last, held, early = t, None, FRAME
            elif kind == 'car':
                if not re.fullmatch('[A-E][1-5]', detail):
                    self.bad(f'{where}：格号 {detail!r} 无效')
                    continue
                cell = int(detail[1:]) - 1, 'ABCDE'.index(detail[0])
                state = next(c for when, c in reversed(self.history) if when <= t + SLACK / 10)[cell]
                if held is not None:
                    self.bad(f'暂停期间小车开到了 {detail}')
                if cell not in neighbours(at):
                    self.bad(f'小车从 {name(at)} 跳到 {detail}，不是相邻格')
                if state != 'HARD':
                    self.bad(f'小车开进 {detail} 时，这一格是 {state}')
                if last is not None and t - last < step - SLACK - early:
                    self.bad(f'小车开到 {detail} 只用了 {t - last:.3f} s，少于一步的 {step} s')
                at, last, early = cell, t, 0.0
                self.trail.append(cell)
            elif kind in ('linked', 'unlinked'):
                linked = kind == 'linked'
                if linked != self._connected(t):
                    self.bad(f'{where}：记为 {kind}，与当时已确认的硬格不符')
            elif kind != 'finish':
                self.bad(f'{where}：不认识的事件 {kind!r}')
        if held is not None:
            self.hold_seconds += self.events[-1][0] - held
        if 'link_times' in self.result:
            self._link_times(linked)
        if self.trail != [tuple(c) for c in self.result['car_trail']]:
            self.bad('events.csv 里的小车轨迹与 result.json 不一致')
        if self.result['car_steps'] != len(self.trail) - 1:
            self.bad(f"result.json 的 car_steps = {self.result['car_steps']}，按 events.csv 应为 {len(self.trail) - 1}")

    def _connected(self, t):
        """时刻 t 起点到终点是否已由确认的硬格连通。"""
        cells = next(c for when, c in reversed(self.history) if when <= t + SLACK / 10)
        seen, todo = {self.start}, [self.start]
        while todo:
            for nxt in neighbours(todo.pop()):
                if nxt not in seen and cells[nxt] == 'HARD':
                    seen.add(nxt)
                    todo.append(nxt)
        return self.goal in seen

    def _link_times(self, linked):
        """首次连通、断开和再连通、最终连通、小车到达的时刻。"""
        said, zero = self.result['link_times'], self.events[0][0] if self.events else 0.0
        if linked != self._connected(math.inf):
            self.bad('events.csv 漏记了硬格连通或断开')
        log = [(k, t - zero) for t, k, _ in self.events if k in ('linked', 'unlinked')]
        on = [t for k, t in log if k == 'linked']
        want = dict(first_linked=on[0] if on else None, final_linked=on[-1] if linked else None,
                    car_arrived=self.events[-1][0] - zero if self.result['outcome'] == 'done' else None)
        for k, v in want.items():
            if not (v is None and said[k] is None or near(v, said[k], 2 * TICK)):
                self.bad(f'result.json 的 {k} = {said[k]}，按 events.csv 应为 {v}')
        if [k for k, _ in said['changes']] != [k for k, _ in log[1:]]:
            self.bad('result.json 的连通变化次数与 events.csv 不一致')

    # ---------------- 结局和分数 ----------------
    def _ending(self):
        r, kinds = self.result, [e[1] for e in self.events]
        limit = self.run['time_limit']
        if limit is not None and (not finite(limit) or limit <= 0):
            self.bad('run.json 的 time_limit 应为正数或 null')
            return
        # 旧记录的 result.json 只保留 2 位小数
        if limit != r['time_limit'] and not near(r['time_limit'], limit, 0.0051):
            self.bad(f"result.json 的 time_limit = {r['time_limit']}，run.json 是 {limit}")
        if r['outcome'] == 'aborted':
            if 'finish' in kinds or r['actual_time'] is not None or r['t_end'] is not None:
                self.bad('记为 aborted（中途退出），却有结束时刻')
            if 'start' in kinds and not near(r['t_start'], self.events[0][0], TICK):
                self.bad(f"result.json 的 t_start = {r['t_start']}，events.csv 是 {self.events[0][0]}")
            return
        if r['outcome'] == 'fault' and 'start' not in kinds:
            self._stopped_before_start(kinds)
            return
        if not self.track:
            self.bad('trajectory.csv 没有数据')
        if kinds.count('start') != 1 or kinds.count('finish') != 1 or kinds[-1] != 'finish':
            self.bad('events.csv 应当只有一个 start 和一个 finish，而且 finish 在最后')
            return
        t0, t1, why = self.events[0][0], self.events[-1][0], self.events[-1][2]
        for k, t in (('t_start', t0), ('t_end', t1)):
            if not near(r[k], t, TICK):
                self.bad(f'result.json 的 {k} = {r[k]}，events.csv 是 {t}')
                r = {**r, k: t}
        # 是否超时用未舍入的时刻和 run.json 的原始上限判断，不把截止线提前
        self.seconds = r['t_end'] - r['t_start']
        if why != r['outcome']:
            self.bad(f'结局不一致：events.csv 是 {why}，result.json 是 {r["outcome"]}')
        if not near(self.seconds, r['actual_time'], 2 * TICK):
            self.bad(f'用时应为 {self.seconds:.4f} s，result.json 是 {r["actual_time"]}')
        if any(p['t'] > t1 + SLACK for p in self.presses):
            self.bad('结局之后还有按压记录')
        if self.track and self.track[-1][0] > t1 + SLACK:
            self.bad('结局之后还有轨迹记录')
        over = limit is not None and self.seconds >= limit - 1e-6
        if (r['outcome'] == 'timeout') != over and r['outcome'] != 'fault':
            self.bad(f'用时 {self.seconds:.4f} s、上限 {limit} s，与结局 {r["outcome"]} 矛盾')
        blocked = {tuple(map(int, k.split(','))) for k, s in r['cells'].items() if s in BLOCKED}
        passed = r['passed_blocked'] if 'passed_blocked' in r else r['passed_soft']      # 旧记录用后一个名字
        if {tuple(c) for c in passed} != blocked & set(self.trail) or (r['outcome'] == 'false_pass') != bool(passed):
            self.bad(f"passed_blocked = {passed} 与小车轨迹、地图或结局不符")
        self._path([tuple(c) for c in r['path']])
        if (r['outcome'] == 'done') != (self.trail[-1] == self.goal):
            self.bad(f'结局是 {r["outcome"]}，小车最后停在 {name(self.trail[-1])}')

    def _path(self, route):
        """path 是最后采用的路线（不含折返），与 car_trail（实际轨迹）不同：逐格相邻、不重复、全部确认为硬格。"""
        if not route:
            if self.result['outcome'] == 'done':
                self.bad('到达终点却没有 path')
            return
        cells = self.result['cells']
        if any(f'{c[0]},{c[1]}' not in cells for c in route):
            self.bad('path 里有板外的格子')
            return
        if route[-1] != self.goal or any(cells[f'{c[0]},{c[1]}'] != 'HARD' for c in route):
            self.bad('path 不是一条全部确认为硬格、通往终点的路线')
        if any(b not in neighbours(a) for a, b in zip(route, route[1:])) or len(set(route)) != len(route):
            self.bad('path 不是逐格相邻的路线，或重复经过同一格')
        if route[0] != self.start and route[0] not in self.trail:      # 退路断开时从小车当时的位置出发
            self.bad(f'path 的起点 {name(route[0])} 既不是起点，小车也没有到过')

    def _stopped_before_start(self, kinds):
        """还没收到第一帧就保护停止：只有停止时刻，没有起点、用时、按压和小车移动。"""
        r = self.result
        if kinds != ['finish'] or self.events[0][2] != 'fault' or not near(r['t_end'], self.events[0][0], TICK):
            self.bad('开局前终止的局，events.csv 应当只有一行 finish，时刻与 result.json 的 t_end 相同')
        if r['t_start'] is not None or r['actual_time'] is not None:
            self.bad('开局前终止的局不应有 t_start 和用时')
        if self.presses or len(self.trail) > 1:
            self.bad('开局前终止的局不应有按压或小车移动')
        self.notes.append('开局前就保护停止：没有开始计时')

    def _exploration(self, audit=True):
        """从原始按压表复算，不使用游戏进程的计数和路线推荐。"""
        unresolved = set()
        path = [self.start]
        retests = 0
        for p in self.presses:
            cell = p['cell']
            if audit and p['quality'] not in ('ok', 'uncertain', 'invalid', 'fault'):
                self.bad(f"未知测量质量 {p['quality']}")
            if audit and cell is not None and p['counted'] != '1':
                self.bad(f"第 {p['index']} 次按压有格子却标为漏记")
            if cell is None or p['counted'] != '1' or p['quality'] not in ('ok', 'uncertain'):
                continue
            if cell in unresolved:
                retests += 1
            else:
                path.append(cell)
            if p['decision'] in ('UNKNOWN', 'PENDING'):
                unresolved.add(cell)
            else:
                unresolved.discard(cell)
        self.probes = len(path) - 1
        self.moves = sum(abs(a[0] - b[0]) + abs(a[1] - b[1]) for a, b in zip(path, path[1:]))
        if not audit:
            return
        for field, value in [('effective_probes', self.probes), ('system_retests', retests), ('probe_moves', self.moves)]:
            if type(self.result.get(field)) is not int or self.result[field] != value:
                self.bad(f'{field} 应为 {value}，与按压表不一致')

    def _score(self):
        r = self.result
        version = r['scoring_version']
        if version not in (SCORING, LEGACY):
            self.bad(f"计分版本 {version!r} 未知，无法复算")
        if self.run.get('scoring_version', LEGACY) != version:
            self.bad('计分版本与 run.json 不一致')
        if version == SCORING:
            self._exploration()
        else:
            if self.run['time_limit'] is None:
                self.bad('旧版日志缺少时限')
            new = [k for k in ('legacy_time_score', 'effective_probes', 'system_retests', 'probe_moves') if k in r]
            if new:
                self.bad(f"计分版本是旧版，却有新版才写的字段 {'、'.join(new)}")
            self._exploration(audit=False)
        if self.truth is None:
            if r['score'] is not None or r.get('legacy_time_score') is not None or 'correct' in r:
                self.bad('没有真实布局却给了分数或核验结论')
            return
        rows = self.truth['rows']
        if (tuple(self.truth['start']), tuple(self.truth['goal'])) != (self.start, self.goal):
            self.bad('truth.json 的起终点与本局不一致')
            return
        if r['truth'] != rows or r['board'] != self.truth['board']:
            self.bad('result.json 里的真实布局与 truth.json 不一致')
        states = {tuple(map(int, k.split(','))): v for k, v in r['cells'].items()}
        self._materials(rows, states)
        driven = {c for c in self.trail if rows[c[0]][c[1]] == '1'}
        passed = sorted(driven | {c for c, s in states.items() if s == 'HARD' and rows[c[0]][c[1]] == '1'})
        blocked = sorted(c for c, s in states.items() if s in BLOCKED and rows[c[0]][c[1]] == '0')
        if passed != sorted(map(tuple, r['false_pass'])) or blocked != sorted(map(tuple, r['false_block'])):
            self.bad(f'误通行、误封锁应为 {passed}、{blocked}，记录为 {r["false_pass"]}、{r["false_block"]}')
        ideal = ideal_seconds(rows, self.start, self.goal, self.run['times'])
        if ideal is None:
            self.bad('truth.json 里的地图没有可走的路线')
            return
        self.ideal, steps = ideal
        if not near(self.ideal, r['optimal_time'], 0.006) or not steps == r['optimal_path_length'] == r['optimal_presses']:
            self.bad(f'理想用时应为 {self.ideal:.2f} s、{steps} 步，记录为 {r["optimal_time"]} s、'
                     f'{r["optimal_path_length"]} 步')
        route = [tuple(c) for c in r['optimal_path']]
        if (route[0], route[-1], len(route)) != (self.start, self.goal, steps + 1) or any(
                b not in neighbours(a) or rows[b[0]][b[1]] == '1' for a, b in zip(route, route[1:])):
            self.bad('optimal_path 不是一条最短可通行路线')
        safe = r['outcome'] == 'done' and not driven
        if r['correct'] is not safe:
            self.bad(f'核验结论 correct 应为 {safe}，记录为 {r["correct"]}')
        legacy = round(100 * min(1.0, self.ideal / self.seconds), 1) if safe and self.seconds else None
        if version == SCORING:
            if 'legacy_time_score' not in r or r['legacy_time_score'] != legacy:
                self.bad(f'旧版对照分应为 {legacy}')
            if safe and self.probes < steps:
                self.bad('安全到达时有效探测次数少于最短路线步数')
            self.score = round(100 * min(1.0, steps / self.probes), 1) if safe and self.probes else None
        else:
            self.score = legacy
            if safe and self.probes:
                preview = round(100 * min(1.0, steps / self.probes), 1)
                self.notes.append(f'旧局试算探索分 {preview}，计分探测 {self.probes} 次，移动 {self.moves} 格，保留原分')
        if r['score'] != self.score:
            self.bad(f'分数应为 {self.score}，记录为 {r["score"]}')
        extra = None if self.score is None else max(0.0, self.seconds - self.ideal)
        if not (extra is None and r['extra_time'] is None or near(extra, r['extra_time'], 0.006)):
            self.bad(f'多用时间应为 {extra}，记录为 {r["extra_time"]}')

    def _materials(self, rows, states):
        """材料布置与通行掩码一致；中、软认错的格子单独核对，它不影响能否通行。旧记录只有掩码。"""
        layout = self.truth.get('materials')
        if layout is None:
            return
        mask = [''.join('0' if v == 'H' else '1' for v in r) for r in layout]
        if mask != rows or self.result['truth_materials'] != layout:
            self.bad('truth.json 的材料布置与通行掩码或 result.json 不一致')
        wrong = sorted(c for c, s in states.items() if s in BLOCKED and rows[c[0]][c[1]] == '1'
                       and s != MATERIALS[layout[c[0]][c[1]]])
        if wrong != sorted(map(tuple, self.result['wrong_material'])):
            self.bad(f"中、软认错的格子应为 {wrong}，记录为 {self.result['wrong_material']}")

    # ---------------- 输出 ----------------
    def trace(self):
        """一局从按压到评分的追溯表（Markdown）。"""
        r, zero = self.result, self.events[0][0] if self.events else 0.0
        program = self.run.get('program', {})
        out = [f'### {self.dir.name}', '',
               f"- 地图：{(self.run.get('map') or {}).get('name', '未知')}，提交：{program.get('git_sha')}"
               f"{'（有未提交修改）' if program.get('git_dirty') else ''}，代码指纹：{program.get('code_sha256')}",
               f"- 命令：`{program.get('launch_command') or program.get('command')}`", '',
               '| 按压 | 起–止 (s) | 格 | 各级 力:深度 (N:mm) | 重算刚度 | 记录刚度 | 停止 | 结论 → 格子状态 | 剩余路线 |',
               '|---|---|---|---|---|---|---|---|---|']
        for p in self.presses:
            rows = ' '.join(f"{v['force']:.2f}:{v['depth']:.2f}" for v in self.levels if v['press'] == p['index'])
            begin = '?' if p['t_start'] is None else f"{p['t_start'] - zero:.2f}"
            k, own = (f'{v:.3g}' if v is not None else '—' for v in (p['stiffness'], p.get('recomputed')))
            mark = '≥' if p['capped'] == '1' else ''
            out.append(f"| {p['index']} | {begin}–{p['t'] - zero:.2f} | {name(p['cell']) if p['cell'] else '—'} | {rows or '—'} | "
                       f"{mark}{own} | {mark}{k} | {p['stop']} | {p['reason']} → {p['decision']} | {p['remaining_routes']} |")
        cars = [f'{d}@{t - zero:.2f}' for t, e, d in self.events if e == 'car']
        out += ['', f"- 小车：{name(self.start)}@0 → " + (' → '.join(cars) or '没有移动'),
                f'- 停车（暂停、数据中断）合计 {self.hold_seconds:.2f} s，已计入用时']
        if self.seconds is not None:
            out.append(f"- 用时：finish − start = {self.seconds:.2f} s；结局 {r['outcome']}")
        if self.ideal is not None:
            t = self.run['times']
            out.append(f"- 理想用时：最短 {r['optimal_path_length']} 步，每步移动 {t['travel']} s + 按压 {t['press']} s，"
                       f"小车每步 {t['car']} s → {self.ideal:.2f} s")
            if self.score is None:
                out.append('- 分数：无（未通过核验或缺少计分探测）')
            elif r['scoring_version'] == SCORING:
                out.append(f"- 探索分：最短 {r['optimal_presses']} 格 / 有效探测 {self.probes} 次 × 100 = "
                           f"**{self.score}**，移动 {self.moves} 格，旧版时间分 {r['legacy_time_score']}")
            else:
                out.append(f'- 时间分：round(100 × min(1, {self.ideal:.2f} / {self.seconds:.2f}), 1) = **{self.score}**')
        return '\n'.join(out)


MARKERS = (*FILES, 'truth.json')


def is_collect(folder):
    """批量采集的目录：由 run.json 的 command 或 collect 专用文件认出。"""
    if any((folder / f).is_file() for f in ('collect.json', 'collect.csv', 'plan.csv')):
        return True
    try:
        config = json.loads((folder / 'run.json').read_text(encoding='utf-8')).get('config') or {}
    except (OSError, ValueError, AttributeError):
        return False
    return config.get('command') == 'collect'


def find_dirs(root):
    """root 本身或它下面，含有任意一个记录文件的目录。缺了 presses.csv 的局也要找出来。"""
    root = Path(root)
    if any((root / f).is_file() for f in MARKERS):
        return [root]
    return sorted({f.parent for name in MARKERS for f in root.glob(f'**/{name}')})


def find_runs(root):
    """每一局游戏的目录。采集记录不在这里检查。"""
    return [f for f in find_dirs(root) if not is_collect(f)]


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('root', nargs='+', help='一局的目录，或包含多局的目录')
    ap.add_argument('--trace', action='store_true', help='打印追溯表')
    ap.add_argument('--roster', help='实验名单 CSV：名单里的局必须都在')
    a = ap.parse_args(argv)
    folders = [f for root in a.root for f in find_dirs(root)]
    games = [f for f in folders if not is_collect(f)]
    if len(games) < len(folders):
        print(f'跳过 {len(folders) - len(games)} 个采集目录：请用 check_collect 检查')
    problems = []
    if a.roster:
        found, problems, others = match(read_roster(a.roster), [f.name for f in games])
        if others:
            print(f'不在名单里：{"、".join(others)}')
    ids = [f.name for f in games]
    problems += [f'{n} 出现了 {ids.count(n)} 次：同一局不能算两遍' for n in sorted(set(ids)) if ids.count(n) > 1]
    if not games and not problems:
        print('没有找到游戏记录', file=sys.stderr)
        return 1
    failed = 0
    for f in games:
        r = Run(f)
        failed += bool(r.errors)
        text = '通过' if not r.errors else f'发现 {len(r.errors)} 个问题'
        if r.ok:
            text += '；' + '，'.join((str(r.result.get('outcome')), f"按压 {r.result.get('actual_presses')} 次",
                                    f"得分 {r.result.get('score')}"))
        print(f'{r.dir.name}：{text}')
        for line in r.errors:
            print(f'  ✗ {line}')
        for line in r.notes:
            print(f'  · {line}')
        if a.trace and r.ok:
            try:
                print('\n' + r.trace() + '\n')
            except (KeyError, TypeError, ValueError) as e:
                print(f'  ✗ 数据损坏，无法打印追溯表：{e!r}')
    for line in problems:
        print(f'✗ {line}')
    print(f'共 {len(games)} 局，{len(games) - failed} 局通过' + (f'；另有 {len(problems)} 个名单或重复问题' if problems else ''))
    return 1 if failed or problems else 0


if __name__ == '__main__':
    sys.exit(main())
