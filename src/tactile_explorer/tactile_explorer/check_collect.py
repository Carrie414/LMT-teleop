"""独立核查批量采集（mock_game collect）的记录：用轨迹核实每次按的是哪一格，再检查 25 格 × reps 是否完整。

  python3 -m tactile_explorer.check_collect logs/collect/mock_follower
  python3 -m tactile_explorer.check_collect logs/collect/mock_follower --backend mock_follower   # 数据来源必须是它

续采的几个目录按 resumed_from 合成一批，请把它们一起放进来。程序被强行终止的那一段没有 collect.json 和
truth.json：已经写下的按压仍然核查，真值取自同一批的其他段。只读文件，不修改；有问题或不完整时退出码为 1。
"""
import argparse
import json
import sys

from .check_run import N, Run, find_dirs, is_collect, name, near

HEADERS = {
    'presses.csv': Run.HEADERS['presses.csv'] + ['label', 'recommended_row', 'recommended_col'],
    'levels.csv': Run.HEADERS['levels.csv'], 'trajectory.csv': Run.HEADERS['trajectory.csv'],
    'plan.csv': 'plan_id round row col attempts_before done_in'.split(),
    'collect.csv': 'press plan_id attempt planned_row planned_col actual_row actual_col x_mm y_mm status run_id'.split()}


def _cell(row, col):
    return (int(row), int(col)) if row != '' else None


class Part(Run):
    """一个采集目录。按压、逐级数据和轨迹的检查与 check_run 相同。"""
    FILES = ('run.json', *HEADERS, 'run.json')     # 最后一项是结果文件；collect.json 可能没有，在 _load 里读
    HEADERS = HEADERS
    CHECKS = ('_ids', '_presses', '_levels', '_trajectory', '_links', '_copies')

    def _text(self, name):
        text = super()._text(name)
        if name == 'trajectory.csv' and not (self.dir / 'collect.json').is_file():
            text = text[:text.rfind('\n') + 1]      # 被强行终止时，轨迹的最后一行可能只写了一半
        return text

    def _load(self):
        if not super()._load():
            return False
        self.config = self.run['config']
        done = self.dir / 'collect.json'
        self.result = json.loads(done.read_text(encoding='utf-8')) if done.is_file() else None
        if self.result is None:
            self.notes.append('没有 collect.json：程序被强行终止，只核查已经写下的按压')
        elif self.truth is None:
            self.bad('缺少文件：truth.json')
        elif self.result['run_id'] != self.dir.name or self.result['resumed_from'] != self.config['resumed_from']:
            self.bad('collect.json 的 run_id 或 resumed_from 与 run.json 不一致')
        self.run['cell_size'] = self.config['cell_size']
        self.plan = [(int(r['plan_id']), int(r['round']), (int(r['row']), int(r['col']))) for r in self.tables['plan.csv']]
        self.before = {int(r['plan_id']): (int(r['attempts_before']), r['done_in']) for r in self.tables['plan.csv']}
        self.filled = {}        # 计划位 -> 填进去的按压；只认这里重新推出的状态
        self.tries = []         # (计划位, 状态)
        return True

    def _links(self):
        for r in self.tables['collect.csv']:
            if r['run_id'] != self.dir.name:
                self.bad(f"collect.csv 的 run_id 是 {r['run_id']}，与目录名不一致")
        links = {int(r['press']): r for r in self.tables['collect.csv']}
        index = [p['index'] for p in self.presses]
        if sorted(links) != index or len(links) != len(self.tables['collect.csv']):
            self.bad('collect.csv 与 presses.csv 不是一一对应')
        cells = {i: cell for i, _, cell in self.plan}
        count = {i: n for i, (n, _) in self.before.items()}
        for p in self.presses:
            i, r = p['index'], links.get(p['index'])
            if r is None:
                continue
            slot = int(r['plan_id'])
            if slot not in cells:
                self.bad(f'第 {i} 次按压的计划位 {slot} 不在 plan.csv 里')
                continue
            want, actual = cells[slot], _cell(r['actual_row'], r['actual_col'])
            if _cell(r['planned_row'], r['planned_col']) != want or _cell(p['recommended_row'], p['recommended_col']) != want:
                self.bad(f'第 {i} 次按压的计划格与 plan.csv 的计划位 {slot}（{name(want)}）不一致')
            if actual != p['cell']:
                self.bad(f'第 {i} 次按压的实测格在 collect.csv 和 presses.csv 里不同')
            seen = p['t_start'] is not None
            if seen and not all(near(float(r[k]), v, 0.0011) for k, v in zip(('x_mm', 'y_mm'), p.get('xy', (None, None)))):
                self.bad(f'第 {i} 次按压的接触坐标与轨迹不一致')
            status = ('lost' if not seen else 'off_board' if p['cell'] is None else 'off_target' if p['cell'] != want
                      else 'invalid' if p['quality'] in ('invalid', 'fault') else 'ok')
            if status != r['status']:
                self.bad(f'第 {i} 次按压的状态记为 {r["status"]}，应为 {status}（计划 {name(want)}，'
                         f'实际 {name(p["cell"]) if p["cell"] else "不明"}）')
            if (p['counted'] == '1') != seen:
                self.bad(f'第 {i} 次按压的 counted 与是否看到接触不符')
            count[slot] += 1
            if int(r['attempt']) != count[slot] or p['attempt'] != count[slot]:
                self.bad(f'第 {i} 次按压应是计划位 {slot} 的第 {count[slot]} 次尝试')
            if slot in self.filled or self.before[slot][1]:
                self.bad(f'计划位 {slot} 已经完成，第 {i} 次按压又占用了它')
            self.tries.append((slot, status))
            if status == 'ok':
                self.filled.setdefault(slot, p)
        done = len(self.filled) + sum(bool(d) for _, d in self.before.values())
        r = self.result
        if r is None:
            return
        want = {'filled': done, 'planned': len(self.plan), 'presses': len(self.presses), 'complete': done == len(self.plan)}
        for k, v in want.items():
            if r[k] != v:
                self.bad(f'collect.json 的 {k} = {r[k]}，应为 {v}')

    def _copies(self):
        """有噪声时两次按压的数据不可能完全相同：相同说明同一条曲线被用了两次。"""
        if not self.config.get('realistic'):
            return
        curves = {}
        for v in self.levels:
            curves.setdefault(v['press'], []).append((v['force'], v['depth']))
        seen = {}
        for i, curve in curves.items():
            if len(curve) > 1 and tuple(curve) in seen:
                self.bad(f'第 {i} 次按压的各级数据与第 {seen[tuple(curve)]} 次完全相同')
            seen.setdefault(tuple(curve), i)


def check_batch(parts):
    """parts：同一批的各段，按先后排列。返回 (问题列表, 报告各行)。"""
    problems, first = [], parts[0]
    truths = [p.truth.get('materials') or [''.join('S' if v == '1' else 'H' for v in r) for r in p.truth['rows']]
              for p in parts if p.truth]        # 旧记录只有 0/1，1 是软格
    if not truths:
        problems.append('整批都没有 truth.json，无法核对标签')
    elif any(t != truths[0] for t in truths):
        problems.append('各段的 truth.json 不同')
    plan, reps = first.plan, first.config['reps']
    if [i for i, _, _ in plan] != list(range(1, 25 * reps + 1)):
        problems.append(f'plan.csv 的编号不是 1–{25 * reps} 连续不重复')
    for n in range(1, reps + 1):
        if len({c for _, k, c in plan if k == n}) != 25 or sum(k == n for _, k, _ in plan) != 25:
            problems.append(f'第 {n} 轮不是 25 个不同的格子')
    filled, count = {}, {i: 0 for i, _, _ in plan}
    for k, part in enumerate(parts):
        if part.plan != plan:
            problems.append(f'{part.dir.name} 的计划与第一段不同')
            continue
        for p in part.presses if truths else ():
            c = p['cell']
            label = '' if c is None else {'H': 'hard', 'M': 'medium', 'S': 'soft'}[truths[0][c[0]][c[1]]]
            if p['label'] != label:
                problems.append(f'{part.dir.name} 第 {p["index"]} 次按压的标签是 {p["label"]!r}，这一格的真值是 {label!r}')
        if part.config['part'] != k:
            problems.append(f'{part.dir.name} 应是第 {k} 段，记录为第 {part.config["part"]} 段')
        for i, state in part.before.items():
            if state != (count[i], filled[i][0] if i in filled else ''):
                problems.append(f'{part.dir.name} 开始时计划位 {i} 的进度与前几段不符')
        for i, _ in part.tries:
            count[i] += 1
        for i, p in part.filled.items():
            if i in filled:
                problems.append(f'计划位 {i} 在 {filled[i][0]} 和 {part.dir.name} 里各完成了一次')
            filled.setdefault(i, (part.dir.name, p))
    tries = [t for part in parts for t in part.tries]
    out = ['格子  完成/计划  其中不确定  未采用的尝试（无效/按偏/板外/断线）']
    for cell in ((r, c) for r in range(N) for c in range(N)):
        slots = [i for i, _, c in plan if c == cell]
        mine = [filled[i][1] for i in slots if i in filled]
        unsure = sum(p['reason'] not in ('硬', '中', '软') for p in mine)
        other = '/'.join(str(sum(i in slots and s == k for i, s in tries))
                         for k in ('invalid', 'off_target', 'off_board', 'lost'))
        out.append(f'{name(cell)}    {len(mine)}/{len(slots)}        {unsure}          {other}')
    missing = [i for i in count if i not in filled]
    for i in missing:
        why = '、'.join(s for k, s in tries if k == i) or '没有按过'
        problems.append(f'计划位 {i}（{name(plan[i - 1][2])}，第 {plan[i - 1][1]} 轮）没有有效测量：{why}')
    out.append(f'共 {len(plan)} 个计划位，完成 {len(plan) - len(missing)} 个，按压 {len(tries)} 次')
    return problems, out


def chains(parts):
    """按 resumed_from 排成一批一批。返回 (各批, 问题列表)。"""
    by_id, problems = {p.dir.name: p for p in parts}, []
    names = [p.dir.name for p in parts]
    problems += [f'{n} 出现了 {names.count(n)} 次：同一段不能算两遍' for n in sorted(set(names)) if names.count(n) > 1]
    parts, after = list(by_id.values()), {}
    for p in parts:
        parent = p.config['resumed_from']
        if parent == p.dir.name:
            problems.append(f'{p.dir.name} 记录为续采自它自己')
        elif parent and parent not in by_id:
            problems.append(f'{p.dir.name} 续采自 {parent}，但没有找到（或没有通过读取）那个目录')
        elif parent in after:
            problems.append(f'{parent} 被续采了两次：{after[parent].dir.name} 和 {p.dir.name}')
        elif parent:
            after[parent] = p
    out = []
    for p in parts:
        if not p.config['resumed_from']:
            batch = [p]
            while batch[-1].dir.name in after:
                batch.append(after[batch[-1].dir.name])
            out.append(batch)
    used = {p.dir.name for batch in out for p in batch}
    lost = [p.dir.name for p in parts if p.dir.name not in used]
    if lost:            # 自指、循环或缺少前一段：从任何起点都走不到
        problems.append(f'{"、".join(lost)} 不属于任何完整的批次（续采关系自指、成环或缺少起始段）')
    return out, problems


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('root', nargs='+')
    ap.add_argument('--backend', help='要求数据来自这种从端，例如 mock_follower')
    a = ap.parse_args(argv)
    parts = [Part(f) for root in a.root for f in find_dirs(root) if is_collect(f)]
    if not parts:
        print('没有找到采集记录', file=sys.stderr)
        return 1
    failed = 0
    for p in parts:
        if p.ok:
            backend = p.config.get('backend')
            if a.backend and backend != a.backend:
                p.bad(f'数据来自 {backend}，不是 {a.backend}')
            if backend == 'mock_follower' and 'gazebo' in str(p.dir.resolve()).lower():
                p.bad('模拟板的数据放在了 gazebo 目录里')
        print(f'{p.dir.name}：' + ('通过' if not p.errors else f'发现 {len(p.errors)} 个问题')
              + (f'；来源 {p.config.get("backend")}' if p.ok else ''))
        for line in p.errors:
            print(f'  ✗ {line}')
        for line in p.notes:
            print(f'  · {line}')
        failed += bool(p.errors)
    batches, problems = chains([p for p in parts if p.ok])
    for line in problems:
        print(f'✗ {line}')
    for batch in batches:
        print(f'\n批次 {" → ".join(p.dir.name for p in batch)}')
        try:
            found, lines = check_batch(batch)
        except (KeyError, ValueError, TypeError, AttributeError) as e:
            found, lines = [f'数据损坏，无法核对整批：{e!r}'], []
        print('\n'.join(lines))
        for line in found:
            print(f'✗ {line}')
        problems += found
    ok = bool(batches) and not failed and not problems
    print('\n结论：' + ('完整，通过' if ok else f'未通过（{failed} 个目录有问题，整批问题 {len(problems)} 个）'))
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
