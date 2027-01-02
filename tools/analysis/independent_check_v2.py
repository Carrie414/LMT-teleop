"""exploration_v2 独立复算。只用标准库，只读一局的原始记录，不导入 tactile_explorer。

输入：run.json（起终点、参数、限时）、presses.csv（格子、停止原因、停止点、滑动、是否漏记）、levels.csv（逐级力和深度）、
events.csv、trajectory.csv、truth.json。result.json 和 presses.csv 的结论列只在最后用来比对，不作为输入。
用法：independent_check_v2.py <一局目录>... [--json 表.json] [-q]
"""
import argparse, csv, json, math, sys
from collections import deque
from pathlib import Path

FAULT = {'FORCE_INVALID', 'COMM_LOST', 'UNLOAD_FAILED'}
INVALID = {'FORCE_ABORT', 'OPERATOR_LIFT', 'LOST_CONTACT', 'DEPTH_REVERSED', 'OVER_CORRECTED', 'BAD_DATA'}
NORMAL = {'HARD', 'DEPTH', 'MAX_FORCE'}
WORD = {'H': 'HARD', 'M': 'MEDIUM', 'S': 'SOFT', '?': 'UNKNOWN', 'P': 'PENDING'}
nm = lambda c: 'ABCDE'[c[1]] + str(c[0] + 1) if c else '板外'
adj = lambda c: [(c[0] + a, c[1] + b) for a, b in ((0, 1), (1, 0), (0, -1), (-1, 0)) if 0 <= c[0] + a < 5 and 0 <= c[1] + b < 5]


def steps_between(ok, a, b):
    if not ok(a) or not ok(b): return None
    q, d = deque([a]), {a: 0}
    while q:
        c = q.popleft()
        for x in adj(c):
            if x not in d and ok(x): d[x] = d[c] + 1; q.append(x)
    return d.get(b)


def measure(points, stop, end, slip, lost, prm):
    """一次按压 -> (质量, 读数 H/M/S/?)。按 README 的逐级判定表重写。"""
    if lost: return 'invalid', '?'
    if stop in FAULT: return 'fault', '?'
    if stop in INVALID: return 'invalid', '?'
    pts, c0, tol = list(points), prm['c0'], prm['depth_tol']
    if stop == 'DEPTH' and pts and end[0] - pts[-1][0] >= .3: pts.append(end)
    if any(b[0] - a[0] < .3 for a, b in zip(pts, pts[1:])): return 'invalid', '?'
    for i, a in enumerate(pts):
        for b in pts[i + 1:]:
            if b[1] - a[1] < -tol or b[1] - a[1] - c0 * (b[0] - a[0]) < -tol: return 'invalid', '?'
    if stop not in NORMAL or len(pts) < 2: return 'uncertain', '?'
    def k(a, b):
        dF = b[0] - a[0]; own = b[1] - a[1] - c0 * dF
        return prm['k_max'] if own * prm['k_max'] < dF else dF / own
    seg = [k(a, b) for a, b in zip(pts, pts[1:])]
    if slip > prm['max_slip']: return 'invalid', '?'
    # 容差只吸收日志 4 位小数的舍入
    if stop == 'HARD' and len(seg) >= 2:
        return 'ok', 'H' if min(seg[-2:]) >= prm['k_hard_min'] * .999 else '?'
    if max(seg) <= prm['k_soft_max'] * 1.001: return 'ok', 'S'
    last = k(points[-2], points[-1]) if len(points) >= 2 else seg[-1]
    lo, hi = prm.get('k_medium_min', math.inf), prm.get('k_medium_max', -math.inf)
    if len(seg) >= 2 and lo * .999 <= last <= hi * 1.001 and all(prm['k_soft_max'] < s < prm['k_hard_min'] for s in seg): return 'ok', 'M'
    return 'ok', '?'


class Board:
    """每格结论：两次读不出 -> 待确认；硬与不可通行互相矛盾 -> 待确认，再测一次后取三次多数。"""
    def __init__(self, start):
        self.start, self.state, self.reads, self.unsure, self.conflict = start, {start: 'H'}, {}, {}, set()
    def learn(self, c, v):
        s = self.state.get(c, '?')
        if c == self.start: return 'H'
        if v == '?':
            if s in 'HMS': return s
            if s == 'P': self.conflict.discard(c); return s
            self.unsure[c] = self.unsure.get(c, 0) + 1
            self.state[c] = '?' if self.unsure[c] < 2 else 'P'
            return self.state[c]
        r = self.reads.setdefault(c, []); r.append(v)
        def common(x):
            b = [y for y in x if y != 'H']; return max(reversed(b), key=b.count)
        if c in self.conflict:
            self.conflict.discard(c); last = r[-3:]
            self.state[c] = 'H' if last.count('H') * 2 > len(last) else common(last)
        elif s in 'MS' and v in 'MS': self.state[c] = common(r)
        elif s in 'HMS' and s != v: self.state[c] = 'P'; self.conflict.add(c)
        else: self.state[c] = v
        return self.state[c]


def check(folder, quiet=False):
    d, bad, out = Path(folder), [], []
    say = out.append
    def need(ok, text):
        say(('  通过 ' if ok else '  不符 ') + text)
        if not ok: bad.append(text)
    read = lambda n: json.loads((d / n).read_text(encoding='utf-8'))
    rows = lambda n: list(csv.DictReader(open(d / n, newline='', encoding='utf-8')))
    run, truth = read('run.json'), read('truth.json')
    P, L, EV, TR = (rows(n + '.csv') for n in ('presses', 'levels', 'events', 'trajectory'))
    version = run.get('scoring_version', 'time_efficiency_v1')
    start, goal, prm, size = tuple(run['start']), tuple(run['goal']), run['press'], run['cell_size']
    mat = {(r, c): truth['materials'][r][c] for r in range(5) for c in range(5)}
    say(f"== {run['run_id']}　规则 {version}　限时 {run['time_limit']}　地图 {truth['board']} {'/'.join(truth['materials'])}")
    need(run['run_id'] == d.name == truth['run_id'] and all(x['run_id'] == d.name for x in P + L), '各文件属于同一局')
    need(tuple(truth['start']) == start and tuple(truth['goal']) == goal, f'起终点 {nm(start)}→{nm(goal)} 与真值表一致')
    need([int(p['index']) for p in P] == list(range(1, len(P) + 1)), f'按压编号 1–{len(P)} 连续')
    by = {}
    for v in L: by.setdefault(int(v['press']), []).append((int(v['level']), float(v['force']), float(v['depth'])))
    need(set(by) <= {int(p['index']) for p in P}, '逐级数据都有对应的按压')
    say('  #   格子 停止原因       质量       读数 结论     归类')
    board, waiting, path, retests = Board(start), set(), [start], 0
    tally = dict(off=0, invalid=0, fault=0, lost=0); hard_at = {}; t0 = None
    for e in EV:
        if e['event'] == 'start': t0 = float(e['t'])
    for p in P:
        i, t = int(p['index']), float(p['t'])
        cell = (int(p['row']), int(p['col'])) if p['row'] not in ('', '-1') else None
        lost = p['counted'] == '0'
        pts = [(f, x) for _, f, x in sorted(by.get(i, []))]
        q, v = measure(pts, p['stop'], (float(p['end_force'] or 0), float(p['end_depth'] or 0)), float(p['slip'] or 0), lost, prm)
        if p['t_start']:
            ts = float(p['t_start']); near = min(TR, key=lambda r: abs(float(r['t']) - ts))
            r, c = math.floor(2.5 - float(near['y_mm']) / size), math.floor(float(near['x_mm']) / size + 2.5)
            at = (r, c) if 0 <= r < 5 and 0 <= c < 5 else None
            if at != cell: bad.append(f'#{i} 轨迹在 {nm(at)}，记录为 {nm(cell)}')
        if lost: kind = '漏记'; tally['lost'] += 1
        elif cell is None: kind = '板外'; tally['off'] += 1
        elif q == 'invalid': kind = '无效'; tally['invalid'] += 1
        elif q == 'fault': kind = '故障'; tally['fault'] += 1
        elif cell in waiting: kind = '系统复测'; retests += 1
        else: kind = '计分探测'; path.append(cell)
        s = WORD[board.state.get(cell, '?')] if cell else 'UNKNOWN'
        if cell and not lost and q in ('ok', 'uncertain'):
            s = WORD[board.learn(cell, v)]
            (waiting.add if s in ('UNKNOWN', 'PENDING') else waiting.discard)(cell)
            if s == 'HARD': hard_at.setdefault(cell, []).append((t, True))
            elif cell in hard_at: hard_at[cell].append((t, False))
        say(f"  {i:<3} {nm(cell):<3} {p['stop']:<14} {q:<10} {v}    {s:<8} {kind}")
        if (p['quality'], p['decision']) != (q, s): bad.append(f"#{i} 复算 {q}/{s}，记录 {p['quality']}/{p['decision']}")
    need(not any(b.startswith('#') for b in bad), '每次按压的格子、质量和结论与原始数据一致')
    probes, moves = len(path) - 1, sum(abs(a[0] - b[0]) + abs(a[1] - b[1]) for a, b in zip(path, path[1:]))
    say(f"  计分路线 {'-'.join(map(nm, path))}：计分探测 {probes}，系统复测 {retests}，移动 {moves} 格，"
        f"板外 {tally['off']}，无效 {tally['invalid']}，故障 {tally['fault']}，漏记 {tally['lost']}")
    trail = [start]
    for e in EV:
        if e['event'] != 'car': continue
        c, t = (int(e['detail'][1]) - 1, 'ABCDE'.index(e['detail'][0])), float(e['t'])
        known = c == start or ([h for when, h in hard_at.get(c, []) if when <= t + 1e-3] or [False])[-1]
        if c not in adj(trail[-1]) or not known: bad.append(f'小车进入 {nm(c)} 时没有确认为硬，或不相邻')
        trail.append(c)
    driven = sorted({c for c in trail if mat[c] != 'H'})
    last = EV[-1] if EV else {'event': '', 'detail': '', 't': 'nan'}
    outcome = last['detail'] if last['event'] == 'finish' else 'aborted'
    need(sum(e['event'] == 'finish' for e in EV) == (outcome != 'aborted'), f'结局唯一：{outcome}')
    seconds = None if outcome == 'aborted' or t0 is None else float(last['t']) - t0
    need(outcome == 'aborted' or not P or float(P[-1]['t']) <= float(last['t']) + 1e-3, '结局之后没有按压')
    need((outcome == 'done') <= (trail[-1] == goal), f"小车 {'-'.join(map(nm, trail))}，走过真值阻断格 {[nm(c) for c in driven]}")
    if run['time_limit'] and seconds is not None: need((seconds >= run['time_limit'] - 1e-3) == (outcome == 'timeout') or outcome == 'fault', f"限时 {run['time_limit']} s 与结局一致")
    safe = outcome == 'done' and trail[-1] == goal and not driven
    short = steps_between(lambda c: mat[c] == 'H', start, goal)
    tm = run['times']; conf = arr = 0.
    for _ in range(short): conf += tm['travel'] + tm['press']; arr = max(arr, conf) + tm['car']
    explore = round(100 * min(1., short / probes), 1) if safe and probes else None
    clock = round(100 * min(1., arr / seconds), 1) if safe else None
    say(f"  最短 {short} 步；用时 {seconds if seconds is None else round(seconds, 3)} s；探索分 {explore}；旧版时间分 {clock}（理想 {arr:.1f} s）")
    # ---- 以下才读取 result.json，只比对 ----
    r = read('result.json')
    def same(key, want, tol=0):
        got = r.get(key, '缺失')
        ok = got == want if want is None or isinstance(want, (str, list, bool)) or tol == 0 else isinstance(got, (int, float)) and abs(got - want) <= tol
        if not ok: bad.append(f'result.{key} 记录 {got}，复算 {want}')
    same('scoring_version', version); same('outcome', outcome); same('correct', safe)
    same('optimal_path_length', short); same('optimal_presses', short); same('car_trail', [list(c) for c in trail]); same('car_steps', len(trail) - 1)
    same('actual_presses', len(P) - tally['lost']); same('lost_presses', tally['lost'])
    same('invalid_presses', sum(p['quality'] == 'invalid' and p['counted'] != '0' for p in P))
    same('actual_time', seconds, 2e-3)
    if version == 'exploration_v2':
        same('score', explore); same('effective_probes', probes); same('system_retests', retests); same('probe_moves', moves); same('legacy_time_score', clock)
    elif version == 'time_efficiency_v1':
        same('score', clock)
        if any(k in r for k in ('effective_probes', 'legacy_time_score', 'probe_moves', 'system_retests')): bad.append('标为旧版却有新版字段')
        if run['time_limit'] is None: bad.append('标为旧版却没有限时')
    else: bad.append(f'未知规则 {version}')
    need(not [b for b in bad if b.startswith(('result', '标为', '未知', '小车进入'))], 'result.json 与复算一致')
    say(f"结论：{'全部一致' if not bad else '不符 ' + '；'.join(dict.fromkeys(bad))}　结局 {outcome}")
    if not quiet: print('\n'.join(out) + '\n')
    layout = f"{'/'.join(truth['materials'])} {nm(start)}→{nm(goal)}"
    return dict(run_id=d.name, version=version, layout=layout, outcome=outcome, safe=safe, steps=short, presses=len(P), probes=probes, retests=retests, moves=moves,
                **tally, seconds=None if seconds is None else round(seconds, 3), score=explore if version == 'exploration_v2' else clock,
                exploration=explore, time_score=clock, cells='-'.join(map(nm, path[1:])), recorded=r.get('score'), bad=list(dict.fromkeys(bad)))


if __name__ == '__main__':
    ap = argparse.ArgumentParser(); ap.add_argument('runs', nargs='+'); ap.add_argument('--json'); ap.add_argument('-q', action='store_true')
    a = ap.parse_args(); table = []
    for f in a.runs:
        try: table.append(check(f, a.q))
        except (OSError, KeyError, ValueError, TypeError) as e: table.append(dict(run_id=Path(f).name, bad=[f'{type(e).__name__}: {e}'])); print(Path(f).name, '读取失败', repr(e))
    if len(table) > 1:
        print('run_id | 规则 | 结局 | 最短 | 按压 | 计分 | 复测 | 移动 | 板外/无效/故障/漏记 | 用时 | 本局分 | 探索分 | 时间分 | 一致')
        for t in table:
            if 'version' in t: print(f"{t['run_id']} | {t['version']} | {t['outcome']} | {t['steps']} | {t['presses']} | {t['probes']} | {t['retests']} | {t['moves']} | {t['off']}/{t['invalid']}/{t['fault']}/{t['lost']} | {t['seconds']} | {t['score']} | {t['exploration']} | {t['time_score']} | {'是' if not t['bad'] else '否 ' + t['bad'][0]}")
        for v in ('exploration_v2', 'time_efficiency_v1'):      # 两个版本各自求平均，不混
            s = [t['score'] for t in table if t.get('version') == v and t['score'] is not None and not t['bad']]
            if s: print(f'{v}：{len(s)} 局有分，平均 {sum(s) / len(s):.1f}')
        groups = {}
        for t in table:
            if t.get('version') == 'exploration_v2' and t['score'] is not None and not t['bad']: groups.setdefault(t['layout'], []).append(t)
        for g, ts in groups.items():
            ts.sort(key=lambda t: (-t['score'], t['moves'])); keys = [(t['score'], t['moves']) for t in ts]
            print('排名', g); [print(f"  第 {keys.index(k) + 1} 名{'（并列）' if keys.count(k) > 1 else ''} {t['run_id']} {k[0]} 分 / {k[1]} 格") for k, t in zip(keys, ts)]
    if a.json: Path(a.json).write_text(json.dumps(table, ensure_ascii=False, indent=1), encoding='utf-8')
    sys.exit(any(t['bad'] for t in table))
