"""实验辅助命令：计算标定阈值、统计盲测、汇总探索记录。

  python3 -m tactile_explorer.experiment calibrate calib.csv --out press.yaml
  python3 -m tactile_explorer.experiment blind blind.csv --params press.yaml
  python3 -m tactile_explorer.experiment summary logs/explore --roster 名单.csv
  python3 -m tactile_explorer.experiment materials logs/collect/mock_follower     # 实验 A：三类识别，续采各段自动合并

calibrate 和 blind 的逐级数据默认取自 CSV 同目录的 levels.csv，也可以用 --levels 指定。
blind 不满足放行条件、summary 的名单有缺失、有重复的局或日志检查未通过时，退出码为 1。
"""
import argparse
import json
import math
import statistics
import sys
from pathlib import Path

import yaml

from .calibration import (LABELS, NAMES, STEEL, VERDICTS, calibration_record, compute_thresholds, evaluate, fit_c0, read_labeled,
                          read_sources, release_problems, source_problems, stiffness_rows)
from .check_collect import Part, chains, is_collect
from .check_run import Run, find_dirs, find_runs
from .press import PressParams
from .roster import match, read_roster
from .scoring import SCORING_VERSION


# ---------------- 汇总 ----------------
STATUS = {'verified': '核验成功', 'rejected': '核验失败', 'unverified': '无法核验', 'failed': '未到达', 'missing': '没有结果',
          'damaged': '日志检查未通过'}


def status_of(r):
    """到达终点不等于成功：还要用真实布局核验走过的每一格。"""
    if r is None:
        return 'missing'
    if r.get('_errors'):
        return 'damaged'
    if r.get('outcome') != 'done':
        return 'failed'
    if 'correct' not in r:
        return 'unverified'
    return 'verified' if r['correct'] is True else 'rejected'


def summary(root):
    """[(目录名, result.json 的内容；缺失或损坏时为 None)]。

    每一局先用 check_run 复算，查出的问题放进 '_errors'：这样的局不进入任何平均。
    2026-12-31 之前的旧记录没有 run.json 和 run_id，无法复算，只检查数值是否有效。
    """
    out = []
    for folder in find_runs(root):
        try:
            r = json.loads((folder / 'result.json').read_text(encoding='utf-8'))
        except (OSError, ValueError):
            r = None
        if isinstance(r, dict):
            old = 'run_id' not in r and not (folder / 'run.json').is_file()
            r = {**r, '_errors': _bad_numbers(r) if old else Run(folder).errors}
        out.append((folder.name, r if isinstance(r, dict) else None))
    return out


def _bad_numbers(r):
    need = {'用时': seconds(r), '按压次数': presses_of(r)} if r.get('outcome') == 'done' else {}
    return [f'{k}不是有效数字：{v!r}' for k, v in need.items()
            if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v)]


def seconds(r):
    return r.get('actual_time', r.get('duration_s'))


def presses_of(r):
    return r.get('actual_presses', r.get('total_presses'))


def score_of(r):
    """只汇总当前评分规则的分数；旧记录的分数含义不同，不混在一起。"""
    return r['score'] if r.get('scoring_version') == SCORING_VERSION and 'run_id' in r else None


def _text(v):
    return '-' if v is None else f'{v:.1f}'


def _stats(values, unit):
    if not values:
        return '无'
    return (f'平均 {statistics.mean(values):.1f}，中位数 {statistics.median(values):.1f}，'
            f'范围 {min(values):.1f}–{max(values):.1f}{unit}（n = {len(values)}）')


def print_summary(rows, roster=None):
    """打印汇总，返回问题列表。roster：read_roster 的结果；给出时只统计其中的 formal。"""
    problems, counts = [], {}
    names = [n for n, _ in rows]
    for n in sorted(set(names)):
        if names.count(n) > 1:
            problems.append(f'{n} 出现 {names.count(n)} 次，只算第一份')
    results = {}
    for n, r in rows:
        results.setdefault(n, r)
    kinds = {}
    if roster:
        found, more, _ = match(roster, results)
        problems += more
        kinds = {found[w]: k for w, k in roster.items() if found[w]}
    print('记录  类别  地图  结果  核验  按压  无效  弹跳  小车步数  误通行  用时(s)  计分探测  系统复测  探头格数  探索分')
    for n, r in results.items():
        kind = kinds.get(n, '名单外' if roster else '-')
        if r is None:
            print(n, kind, '没有 result.json 或内容损坏')
            problems.append(f'{n} 没有 result.json 或内容损坏（留在分母里，不计入平均）')
            continue
        if r['_errors']:
            print(n, kind, STATUS['damaged'])
            problems.append(f"{n} 日志检查未通过（{len(r['_errors'])} 个问题，不计入平均）：{r['_errors'][0]}")
            continue
        print(n, kind, r.get('board', '-'), r.get('outcome'), STATUS[status_of(r)], presses_of(r), r.get('invalid_presses', '-'),
              r.get('bounces', '-'), r.get('car_steps', r.get('moves', '-')), len(r.get('false_pass') or []),
              _text(seconds(r)), r.get('effective_probes', '-'), r.get('system_retests', '-'),
              r.get('probe_moves', '-'), _text(score_of(r)))

    if roster:
        chosen = [results.get(found[w]) if found[w] else None for w, k in roster.items() if k == 'formal']
        print(f'\n正式首测 {len(chosen)} 局（名单里 kind = formal；失败和缺失都留在分母里）')
    else:
        chosen = list(results.values())
        print(f'\n全部 {len(chosen)} 局。没有给名单：可能混有试录和补测，不能当作正式统计')
    total = len(chosen)
    for r in chosen:
        counts[status_of(r)] = counts.get(status_of(r), 0) + 1
    reached = sum(counts.get(k, 0) for k in ('verified', 'rejected', 'unverified'))
    print(f'到达终点 {reached}/{total}：' + '，'.join(f'{STATUS[k]} {counts.get(k, 0)}/{total}'
                                                for k in ('verified', 'rejected', 'unverified')))
    print(f"未到达 {counts.get('failed', 0)}/{total}，没有结果 {counts.get('missing', 0)}/{total}，"
          f"{STATUS['damaged']} {counts.get('damaged', 0)}/{total}")
    good = [r for r in chosen if status_of(r) == 'verified']
    print(f'安全完成 {len(good)}/{total}（按真实布局核验）')
    print('以下只统计核验成功的局：')
    current = [r for r in good if score_of(r) is not None]
    scores = [r['score'] for r in current]
    for key, label, unit in [('effective_probes', '计分探测', '次'), ('probe_moves', '格间移动', '格'),
                             ('system_retests', '系统复测', '次')]:
        print(f'  {label} {_stats([r[key] for r in current], " " + unit)}')
    groups = {}
    for r in current:
        layout = (r['board'], tuple(r.get('truth_materials') or r['truth']), tuple(r['start']), tuple(r['goal']))
        groups.setdefault(layout, []).append(r)
    for (board, _, start, goal), games in groups.items():
        if len(games) < 2:
            continue
        ranked = sorted(games, key=lambda r: (-r['score'], r['probe_moves']))
        keys = [(r['score'], r['probe_moves']) for r in ranked]
        order = '、'.join(f"第 {keys.index(k) + 1} 名{'（并列）' if keys.count(k) > 1 else ''} {r['run_id']} "
                         f"({r['score']:.1f}分/{r['probe_moves']}格)" for k, r in zip(keys, ranked))
        print(f'  {board} {start}→{goal}（探索分从高到低，同分移动少优先，再相同并列）：{order}')
    print(f'  用时 {_stats([seconds(r) for r in good], " s")}')
    print(f'  按压 {_stats([presses_of(r) for r in good], " 次")}')
    print(f'  得分 {_stats(scores, "")}' + (f'；另有 {len(good) - len(scores)} 局的计分版本不同，未计入'
                                          if len(scores) < len(good) else ''))
    for line in problems:
        print(f'✗ {line}')
    return problems


# ---------------- 实验 A：材料识别 ----------------
MATERIALS = {'H': 'hard', 'M': 'medium', 'S': 'soft'}


def materials(root):
    """按批次统计三类识别。分母是计划位，没有完成的计划位也算在内；按压总数和可用刚度数另列。返回问题数。"""
    parts = [Part(f) for f in find_dirs(root) if is_collect(f)]
    bad = [p for p in parts if p.errors]
    for p in bad:
        print(f'✗ {p.dir.name} 检查未通过，不统计：{p.errors[0]}')
    batches, problems = chains([p for p in parts if p.ok and not p.errors])
    for batch in batches:
        truth = next((p.truth['materials'] for p in batch if p.truth and 'materials' in p.truth), None)
        if truth is None:
            problems.append(f'{batch[0].dir.name} 没有三材料真值（旧记录），不统计')
            continue
        filled = {}
        for p in batch:
            filled.update(p.filled)
        tries = [q for p in batch for q in p.presses]
        print(f'\n批次 {" → ".join(p.dir.name for p in batch)}，来源 {batch[0].config["backend"]}')
        print(f'计划位 {len(batch[0].plan)}，完成 {len(filled)}；按压 {len(tries)} 次，'
              f'其中无效 {sum(q["quality"] in ("invalid", "fault") for q in tries)}')
        print('真值   计划位  ' + '  '.join(f'{v:>4}' for v in (*VERDICTS[:4], '未完成')) + '   召回    可用刚度  范围 (N/mm)      同格标准差中位数')
        recalls, wrong_pass = [], 0
        for code, label in MATERIALS.items():
            slots = {i: cell for i, _, cell in batch[0].plan if truth[cell[0]][cell[1]] == code}
            got = {i: filled[i] for i in slots if i in filled}
            said = [q['reason'] if q['reason'] in VERDICTS[:3] else '不确定' for q in got.values()]
            row = [said.count(v) for v in VERDICTS[:4]] + [len(slots) - len(got)]
            ks, cells = [], {}
            for i, q in got.items():
                if q['stiffness'] is not None and q['capped'] != '1':
                    ks.append(q['stiffness'])
                    cells.setdefault(slots[i], []).append(q['stiffness'])
            sds = [statistics.stdev(v) for v in cells.values() if len(v) > 1]
            right = said.count(NAMES[label])
            recalls.append(right / len(slots) if slots else None)
            wrong_pass += said.count('硬') if code != 'H' else 0
            print(f'{NAMES[label]}     {len(slots):>5}  ' + '  '.join(f'{v:>5}' for v in row) + f'   {right}/{len(slots)}'
                  f'   {len(ks):>4}      ' + (f'{min(ks):.2f}–{max(ks):.2f}' if ks else '—')
                  + '        ' + (f'{statistics.median(sds):.3f}' if sds else '—'))
        if None not in recalls:
            print(f'三类等权平均召回 {sum(recalls) / 3:.1%}；误放行（中或软判成硬）{wrong_pass} 次')
    for line in problems:
        print(f'✗ {line}')
    return len(bad) + len(problems) + (not batches)


# ---------------- 标定与盲测 ----------------
def _record_path(params):
    return Path(params).with_suffix('.calib.json')


def print_report(r):
    print('真值      ' + '  '.join(f'{v:>4}' for v in VERDICTS) + '    合计')
    for k in LABELS:
        row = r.matrix[k]
        print(f'{NAMES[k]:<8}' + '  '.join(f'{row[v]:>5}' for v in VERDICTS) + f'  {sum(row.values()):>5}')
    wrong = len(r.false_pass) + len(r.false_block) + len(r.mixed)
    unsure, invalid = (sum(c[v] for c in r.matrix.values()) for v in ('不确定', '无效'))
    print(f'共 {r.total} 次：正确 {r.total - wrong - unsure - invalid}，错误 {wrong}，不确定 {unsure}，无效 {invalid}')
    rates = '，'.join(f'{NAMES[k]} ' + ('—' if r.recall(k) is None else f'{r.recall(k):.0%}') for k in LABELS)
    balanced = r.balanced()
    print(f'每类召回：{rates}；三类等权平均 ' + ('—（缺一类）' if balanced is None else f'{balanced:.0%}'))
    edge = [p for p in r.false_pass if p.edge]
    if edge:
        print(f'误放行里有 {len(edge)} 次按在紧邻硬块的位置')
    for p in r.false_pass:
        print(f'✗ 误放行：{p.key[0]} 第 {p.key[1]} 次按压，{NAMES[p.label]}格判成硬')
    for p, old, new in r.changed:
        print(f'· 判定不同：{p.key[0]} 第 {p.key[1]} 次按压，在线 {old}（{p.row["reason"]}），重放 {new}')


def calibrate(a):
    presses = read_labeled(a.csv, a.levels)
    steel = [p for p in presses if p.label == STEEL]
    if steel or not a.simulation:
        c0 = fit_c0(presses)                 # 钢块不足 3 次就停，不会默认 c0 = 0
    else:
        c0 = 0.0
    bounds = compute_thresholds(stiffness_rows(presses, c0))
    found = {**{k: round(v, 4) for k, v in bounds.items()}, 'c0': round(c0, 5)}
    params = PressParams.from_dict(found)    # 检查取值
    check = evaluate(presses, params)        # 拟合值与在线判定的规则不完全相同，用同一批数据核对一遍
    if check.false_pass or check.false_block or check.mixed:
        print_report(check)
        raise ValueError('用新阈值按在线规则重放标定数据就有误判，不输出配置')
    sources = read_sources(presses, a.csv)
    limits = ([] if steel else ['标定时没有钢块数据，c0 按 0 处理']) + (['用 --simulation 生成'] if a.simulation else []) + source_problems(sources)
    releasable = not limits
    head = '' if releasable else '# 仅供仿真：' + '；'.join(limits) + '。不能用于真机\n'
    # 只写标定得到的值，不覆盖接触阈值等其他参数
    Path(a.out).write_text(head + yaml.safe_dump(found, sort_keys=False), encoding='utf-8')
    _record_path(a.out).write_text(json.dumps(calibration_record(presses, params, limits, a.csv, sources),
                                              ensure_ascii=False, indent=2), encoding='utf-8')
    print(f"软 <= {found['k_soft_max']:.3f}，中 {found['k_medium_min']:.3f}–{found['k_medium_max']:.3f}，硬 >= "
          f"{found['k_hard_min']:.3f} N/mm，之间的空隙要复测；c0 = {c0:.4f} mm/N")
    print(f'已写入 {a.out} 和 {_record_path(a.out)}：把前者的内容合并到 explorer_*.yaml 的 press 部分')
    conf = Path(a.out).with_suffix('.assist.conf')
    conf.write_text(head + '# 从端（follower_panda、Gazebo 控制器、mock_follower）必须使用的值，抄进它的配置文件\n'
                    + ''.join(f'{k} = {v}\n' for k, v in params.assist_values().items()), encoding='utf-8')
    print(f'从端也要用同样的值：{conf}（探索节点会核对，不一致就拒绝开局）')
    print('用这份配置重放标定数据（不是盲测成绩）：')
    print_report(check)
    if not releasable:
        print('注意：这份配置不能用于真机：' + '；'.join(limits))
    return 0


def blind(a):
    params = PressParams.from_dict(yaml.safe_load(Path(a.params).read_text(encoding='utf-8')))
    presses = read_labeled(a.csv, a.levels)
    record = _record_path(a.params)
    report = evaluate(presses, params)
    print_report(report)
    problems = release_problems(report, presses, params,
                                json.loads(record.read_text(encoding='utf-8')) if record.is_file() else None,
                                read_sources(presses, a.csv))
    for line in problems:
        print(f'✗ {line}')
    print('结论：' + ('不满足真机放行条件' if problems else '核对集满足放行条件（只是数据条件，仍需现场验收签字）'))
    return 1 if problems else 0


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    c = sub.add_parser('calibrate', help='由标定数据计算阈值')
    c.add_argument('csv')
    c.add_argument('--out', default='press.yaml')
    c.add_argument('--simulation', action='store_true', help='仿真数据，允许没有钢块（c0 = 0）；结果不能用于真机')
    b = sub.add_parser('blind', help='用冻结配置重放核对集')
    b.add_argument('csv')
    b.add_argument('--params', required=True)
    for p in (c, b):
        p.add_argument('--levels', help='默认是 CSV 同目录的 levels.csv')
    m = sub.add_parser('summary', help='汇总探索记录')
    m.add_argument('root')
    m.add_argument('--roster', help='实验名单 CSV（run_id,kind），格式见 roster.py')
    t = sub.add_parser('materials', help='实验 A：统计批量采集的三类识别')
    t.add_argument('root')
    a = ap.parse_args(argv)
    if a.cmd == 'materials':
        return 1 if materials(a.root) else 0
    if a.cmd == 'summary':
        rows = summary(a.root)
        if not rows:
            raise SystemExit(f'{a.root} 下没有游戏记录')
        return 1 if print_summary(rows, read_roster(a.roster) if a.roster else None) else 0
    try:
        return calibrate(a) if a.cmd == 'calibrate' else blind(a)
    except (KeyError, ValueError, OSError) as e:
        print(f'✗ {e}', file=sys.stderr)
        return 1


if __name__ == '__main__':
    sys.exit(main())
