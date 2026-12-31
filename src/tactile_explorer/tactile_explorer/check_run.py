"""从日志独立复算一局，检查四份日志能否互相关联、结论和分数是否站得住。

  python3 -m tactile_explorer.check_run logs/explore                 # 检查目录下的每一局
  python3 -m tactile_explorer.check_run logs/explore/<run_id> --trace   # 另外打印从按压到评分的追溯表

只读文件，只用标准库；刚度、路线数、理想用时和分数都在这里另写一遍，不调用 press / route_planner / scoring，
否则同一个错误会在两边同时出现。发现问题时退出码为 1。
"""
import argparse
import csv
import json
import math
import sys
from pathlib import Path

N = 5
FILES = ('run.json', 'presses.csv', 'levels.csv', 'trajectory.csv', 'events.csv', 'result.json')
HEADERS = {
    'presses.csv': ('index t t_start row col attempt decision reason stiffness end_force end_depth quality stop capped '
                    'counted remaining_routes newly_eliminated_routes restored_routes run_id').split(),
    'levels.csv': 'press row col level force depth run_id'.split(),
    'trajectory.csv': 't x_mm y_mm height_mm normal_force'.split(),
    'events.csv': 't event detail'.split()}
SLACK = 2e-3        # 日志里的时刻保留 4 位小数
FRAME = 0.02        # 一帧最长间隔：恢复后的一步从最后一个停车帧算起，比 release 早一帧 (s)
MIN_FORCE_STEP = 0.3   # 力差小于它的停止点不参与计算 (N)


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
    soft = {(r, c) for r in range(N) for c in range(N) if rows[r][c] == '1'}
    paths = simple_paths(start, goal, soft)
    if not paths:
        return None
    # 相邻格距离都是 1，所以等长路线用时相同：第 i 格在 i × (移动 + 按压) 时确认，小车确认后才能开进去
    steps, car = min(map(len, paths)) - 1, 0.0
    for i in range(1, steps + 1):
        car = max(car, i * (times['travel'] + times['press'])) + times['car']
    return car, steps


def _num(text):
    return None if text in ('', None) else float(text)


class Run:
    def __init__(self, folder):
        self.dir, self.errors, self.notes = Path(folder), [], []
        self.ok = self._load()
        if self.ok:
            for check in (self._ids, self._presses, self._levels, self._trajectory, self._map, self._car, self._ending,
                          self._score):
                check()

    def bad(self, text):
        self.errors.append(text)

    # ---------------- 读取 ----------------
    def _load(self):
        missing = [f for f in FILES if not (self.dir / f).is_file()]
        if missing:
            self.bad(f'缺少文件：{"、".join(missing)}')
            return False
        try:
            self.run, self.result = (json.loads((self.dir / f).read_text(encoding='utf-8'))
                                     for f in ('run.json', 'result.json'))
            tables = {}
            for f, need in HEADERS.items():
                with open(self.dir / f, encoding='utf-8', newline='') as h:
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
            self.events = [(float(e['t']), e['event'], e['detail']) for e in tables['events.csv']]
            self.start, self.goal = tuple(self.result['start']), tuple(self.result['goal'])
            truth = self.dir / 'truth.json'
            self.truth = json.loads(truth.read_text(encoding='utf-8')) if truth.is_file() else None
        except (ValueError, KeyError) as e:
            self.bad(f'文件内容读不出来：{e!r}')
            return False
        return True

    # ---------------- 关联 ----------------
    def _ids(self):
        want = self.dir.name
        found = {'run.json': {self.run.get('run_id')}, 'result.json': {self.result.get('run_id')},
                 'presses.csv': {p['run_id'] for p in self.presses}, 'levels.csv': {v['run_id'] for v in self.levels}}
        if self.truth:
            found['truth.json'] = {self.truth.get('run_id')}
        for f, ids in found.items():
            if ids - {want}:
                self.bad(f'{f} 的 run_id 是 {sorted(map(str, ids))}，与目录名 {want} 不一致')
        if not self.track and self.result['outcome'] != 'aborted':
            self.bad('trajectory.csv 没有数据')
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
            i = p['index']
            if p['t'] < before - SLACK:
                self.bad(f'第 {i} 次按压的时刻比上一次早')
            if p['t_start'] is not None and not before - SLACK <= p['t_start'] <= p['t'] + SLACK:
                self.bad(f'第 {i} 次按压的起止时刻不对：{p["t_start"]} – {p["t"]}，上一次结束于 {before}')
            if p['t_start'] is None and p['counted'] == '1':
                self.bad(f'第 {i} 次按压计入次数，却没有起始时刻')
            if p['quality'] != 'ok' and not p['reason']:
                self.bad(f'第 {i} 次按压无效，但没有写原因')
            before = max(before, p['t'])
        for key, value in (('actual_presses', sum(p['counted'] == '1' for p in self.presses)),
                           ('lost_presses', sum(p['counted'] == '0' for p in self.presses)),
                           ('invalid_presses', sum(p['counted'] == '1' and p['quality'] == 'invalid'
                                                   for p in self.presses))):
            if self.result[key] != value:
                self.bad(f'result.json 的 {key} = {self.result[key]}，按 presses.csv 应为 {value}')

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
        if len(points) < 2 or (p['stop'] == 'HARD' and held < 3):
            self.bad(f'第 {i} 次按压有结论（{p["reason"]}），但只有 {held} 级数据')
            return
        # 每一段扣除系统变形后的柔度 (mm/N)；刚度是它的倒数，柔度接近 0 时不能相除
        c0, k_max = params['c0'], params['k_max']

        def own(a, b):
            return (b[1] - a[1]) / (b[0] - a[0]) - c0
        if any(b[0] <= a[0] for a, b in zip(points, points[1:])):
            self.bad(f'第 {i} 次按压的力没有逐级增加')
            return
        parts = [own(a, b) for a, b in zip(points, points[1:])]
        if p['stop'] == 'HARD':
            c = own(points[-3], points[-1])
            fits = max(parts[-2:]) <= 1.01 / params['k_hard_min']
            verdict = '硬' if fits else '不确定'
        else:
            c = own(points[held - 2], points[held - 1]) if held >= 2 else parts[-1]
            verdict = '软' if min(parts) >= 0.99 / params['k_soft_max'] else '不确定'
        said = p['reason'] if p['reason'] in ('硬', '软') else '不确定'
        if said != verdict and not (said == '不确定' and p['reason'].startswith('临界')):
            self.bad(f'第 {i} 次按压记为“{p["reason"]}”，按各级数据应为“{verdict}”')
        p['recomputed'] = k_max if c * k_max < 1 else 1 / c
        if p['stiffness'] is None or abs(p['stiffness'] - p['recomputed']) > 0.02 * p['recomputed']:
            self.bad(f'第 {i} 次按压的刚度记为 {p["stiffness"]}，按各级数据应为 {p["recomputed"]:.4g}')

    def _trajectory(self):
        times = [row[0] for row in self.track]
        if any(b < a for a, b in zip(times, times[1:])):
            self.bad('trajectory.csv 的时间倒退')
        gaps = [(a, b) for a, b in zip(times, times[1:]) if b - a > 0.3]
        if gaps:
            self.notes.append(f'轨迹有 {len(gaps)} 处超过 0.3 s 的中断，最长 {max(b - a for a, b in gaps):.2f} s')
        size = self.run.get('cell_size')
        for p in self.presses:
            if p['t_start'] is None:
                continue
            rows = [r for r in self.track if p['t_start'] - SLACK <= r[0] <= p['t'] + SLACK]
            p['samples'] = len(rows)
            if not rows:
                self.bad(f'第 {p["index"]} 次按压期间没有轨迹数据，请检查时钟是否一致')
                continue
            _, x, y, _, _ = rows[0]           # 接触瞬间的位置决定按的是哪一格
            r, c = math.floor(N / 2 - y / size), math.floor(x / size + N / 2)
            at = (r, c) if 0 <= r < N and 0 <= c < N else None
            if at != p['cell']:
                self.bad(f'第 {p["index"]} 次按压记在 {p["cell"] and name(p["cell"])}，'
                         f'轨迹显示在 {at and name(at)}：检查行列是否写反')

    # ---------------- 地图和路线 ----------------
    def _map(self):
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
            if p['reason'] in ('硬', '软'):
                read.setdefault(cell, set()).add({'硬': 'HARD', '软': 'SOFT'}[p['reason']])
            if p['quality'] in ('invalid', 'fault') and new != old:
                self.bad(f'第 {i} 次按压无效，{name(cell)} 却从 {old} 变成 {new}')
            # 旧方法的原因文字更长，只对逐级加力的记录核对“有读数才有结论”
            if new != old and new in ('HARD', 'SOFT') and p['stop'] != 'NONE' and new not in read.get(cell, ()):
                self.bad(f'第 {i} 次按压后 {name(cell)} 记为 {new}，但从没有测到过这个结果')
            cells[cell] = new
            soft = {c for c, s in cells.items() if s == 'SOFT'}
            now = {k for k, path in enumerate(paths) if not path & soft}
            count = (len(now), len(possible - now), len(now - possible))
            if count != (p['remaining_routes'], p['newly_eliminated_routes'], p['restored_routes']):
                self.bad(f'第 {i} 次按压后的路线数（剩余、新排除、恢复）应为 {count}，记录为 '
                         f'{(p["remaining_routes"], p["newly_eliminated_routes"], p["restored_routes"])}')
            possible = now
            self.history.append((p['t'], dict(cells)))
        final = {tuple(map(int, k.split(','))): v for k, v in self.result['cells'].items()}
        if final != cells:
            self.bad(f'result.json 的地图与逐次按压的结果不一致：{[name(c) for c in cells if cells[c] != final.get(c)]}')

    def _car(self):
        step, at, last, held = (self.run.get('times') or {}).get('car', 0.0), self.start, None, None
        self.trail, self.hold_seconds, early = [self.start], 0.0, 0.0
        for t, kind, detail in self.events:
            if kind == 'start':
                last = t
            elif kind == 'hold':
                held = t
            elif kind == 'release':
                self.hold_seconds += t - held
                last, held, early = t, None, FRAME
            elif kind == 'car':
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
        if held is not None:
            self.hold_seconds += self.events[-1][0] - held
        if self.trail != [tuple(c) for c in self.result['car_trail']]:
            self.bad('events.csv 里的小车轨迹与 result.json 不一致')

    # ---------------- 结局和分数 ----------------
    def _ending(self):
        r, kinds = self.result, [e[1] for e in self.events]
        self.seconds = None
        if r['outcome'] == 'aborted':
            if 'finish' in kinds or r['actual_time'] is not None:
                self.bad('记为 aborted（中途退出），却有结束时刻')
            return
        if kinds.count('start') != 1 or kinds.count('finish') != 1 or kinds[-1] != 'finish':
            self.bad('events.csv 应当只有一个 start 和一个 finish，而且 finish 在最后')
            return
        t0, t1, why = self.events[0][0], self.events[-1][0], self.events[-1][2]
        self.seconds = t1 - t0
        if why != r['outcome']:
            self.bad(f'结局不一致：events.csv 是 {why}，result.json 是 {r["outcome"]}')
        if r['actual_time'] is None or abs(self.seconds - r['actual_time']) > SLACK:
            self.bad(f'用时应为 {self.seconds:.4f} s，result.json 是 {r["actual_time"]}')
        if any(p['t'] > t1 + SLACK for p in self.presses):
            self.bad('结局之后还有按压记录')
        if self.track and self.track[-1][0] > t1 + SLACK:
            self.bad('结局之后还有轨迹记录')
        over = self.seconds >= r['time_limit'] - 0.01
        if (r['outcome'] == 'timeout') != over and r['outcome'] != 'fault':
            self.bad(f'用时 {self.seconds:.2f} s、上限 {r["time_limit"]} s，与结局 {r["outcome"]} 矛盾')
        if (r['outcome'] == 'done') != (self.trail[-1] == self.goal):
            self.bad(f'结局是 {r["outcome"]}，小车最后停在 {name(self.trail[-1])}')

    def _score(self):
        r = self.result
        self.ideal = self.score = None
        if self.truth is None:
            if r['score'] is not None:
                self.bad('没有真实布局却给了分数')
            return
        rows = self.truth['rows']
        if (tuple(self.truth['start']), tuple(self.truth['goal'])) != (self.start, self.goal):
            self.bad('truth.json 的起终点与本局不一致')
            return
        states = {tuple(map(int, k.split(','))): v for k, v in r['cells'].items()}
        driven = {c for c in self.trail if rows[c[0]][c[1]] == '1'}
        passed = sorted(driven | {c for c, s in states.items() if s == 'HARD' and rows[c[0]][c[1]] == '1'})
        blocked = sorted(c for c, s in states.items() if s == 'SOFT' and rows[c[0]][c[1]] == '0')
        if passed != sorted(map(tuple, r['false_pass'])) or blocked != sorted(map(tuple, r['false_block'])):
            self.bad(f'误通行、误封锁应为 {passed}、{blocked}，记录为 {r["false_pass"]}、{r["false_block"]}')
        ideal = ideal_seconds(rows, self.start, self.goal, self.run['times'])
        if ideal is None:
            self.bad('truth.json 里的地图没有可走的路线')
            return
        self.ideal, steps = ideal
        if abs(self.ideal - r['optimal_time']) > 0.006 or steps != r['optimal_path_length']:
            self.bad(f'理想用时应为 {self.ideal:.2f} s、{steps} 步，记录为 {r["optimal_time"]} s、'
                     f'{r["optimal_path_length"]} 步')
        safe = r['outcome'] == 'done' and not driven
        self.score = round(100 * min(1.0, self.ideal / self.seconds), 1) if safe and self.seconds else None
        if r['score'] != self.score:
            self.bad(f'分数应为 {self.score}，记录为 {r["score"]}')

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
            out.append(f'- 分数：round(100 × min(1, {self.ideal:.2f} / {self.seconds:.2f}), 1) = **{self.score}**'
                       if self.score is not None else '- 分数：无（没有安全到达终点）')
        return '\n'.join(out)


def find_runs(root):
    """root 本身是一局，或者它下面的每一局。collect 的采集记录不是游戏，不在这里检查。"""
    root = Path(root)
    folders = [root] if (root / 'presses.csv').is_file() else sorted(f.parent for f in root.glob('**/presses.csv'))
    return [f for f in folders if not (f / 'collect.json').is_file()]


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('root', nargs='+', help='一局的目录，或包含多局的目录')
    ap.add_argument('--trace', action='store_true', help='打印追溯表')
    a = ap.parse_args(argv)
    runs = [Run(f) for root in a.root for f in find_runs(root)]
    if not runs:
        print('没有找到 presses.csv', file=sys.stderr)
        return 1
    for r in runs:
        text = '通过' if not r.errors else f'发现 {len(r.errors)} 个问题'
        if r.ok:
            text += f"；{r.result['outcome']}，按压 {r.result['actual_presses']} 次，得分 {r.result['score']}"
        print(f'{r.dir.name}：{text}')
        for line in r.errors:
            print(f'  ✗ {line}')
        for line in r.notes:
            print(f'  · {line}')
        if a.trace and r.ok:
            print('\n' + r.trace() + '\n')
    failed = sum(bool(r.errors) for r in runs)
    print(f'共 {len(runs)} 局，{len(runs) - failed} 局通过')
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
