"""实验辅助命令：生成交错顺序、计算标定阈值、统计盲测、汇总真机结果。

  python3 -m tactile_explorer.experiment schedule --policies A0 A1 --reps 3
  python3 -m tactile_explorer.experiment calibrate calib.csv --out press.yaml
  python3 -m tactile_explorer.experiment blind blind.csv --params press.yaml
  python3 -m tactile_explorer.experiment summary logs/explore
"""
import argparse
import json
import random
import statistics
from pathlib import Path

import yaml

from .calibration import compute_thresholds, evaluate, read_presses
from .press import PressParams

# 布局编号 -> (旋转次数, 是否交换起终点)。方案默认用 1、2；3、4 是同一块板的另外两种独立布局
LAYOUTS = {1: (0, False), 2: (2, True), 3: (3, False), 4: (1, True)}


def schedule(policies, layouts, reps, seed):
    """随机交错：每个重复内打乱全部“策略 × 布局”组合，避免顺序效应集中在某一组。"""
    rng = random.Random(seed)
    order = []
    for rep in range(1, reps + 1):
        block = [(p, layout, rep) for p in policies for layout in layouts]
        rng.shuffle(block)
        order += block
    return order


def summary(root):
    results = []
    for f in sorted(Path(root).glob('**/result.json')):
        results.append({**json.loads(f.read_text(encoding='utf-8')), 'dir': f.parent.name})
    return results


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    s = sub.add_parser('schedule', help='生成真机实验顺序')
    s.add_argument('--policies', nargs='+', default=['A0', 'A1'])
    s.add_argument('--layouts', nargs='+', type=int, default=[1, 2], choices=sorted(LAYOUTS))
    s.add_argument('--reps', type=int, default=3)
    s.add_argument('--seed', type=int, default=1)
    c = sub.add_parser('calibrate', help='由标定数据计算阈值')
    c.add_argument('csv')
    c.add_argument('--out', default='press.yaml')
    b = sub.add_parser('blind', help='统计盲测结果')
    b.add_argument('csv')
    b.add_argument('--params', required=True)
    m = sub.add_parser('summary', help='汇总探索记录')
    m.add_argument('root')
    a = ap.parse_args(argv)

    if a.cmd == 'schedule':
        order = schedule(a.policies, a.layouts, a.reps, a.seed)
        print(f'共 {len(order)} 次，随机种子 {a.seed}')
        for i, (p, layout, rep) in enumerate(order, 1):
            k, swap = LAYOUTS[layout]
            print(f'{i:>2}. 策略 {p}  布局 {layout}（板顺时针转 {k * 90}°{"，交换起终点" if swap else ""}）'
                  f'  第 {rep} 次    policy:={p} quarter_turns:={k} swap:={str(swap).lower()}')
    elif a.cmd == 'calibrate':
        soft_max, hard_min = compute_thresholds(read_presses(a.csv))
        params = PressParams(k_soft_max=round(soft_max, 4), k_hard_min=round(hard_min, 4)).validate()
        Path(a.out).write_text(yaml.safe_dump(params.to_dict(), sort_keys=False), encoding='utf-8')
        print(f'软 <= {soft_max:.3f} N/mm，硬 >= {hard_min:.3f} N/mm，之间为不确定。已写入 {a.out}')
    elif a.cmd == 'blind':
        params = PressParams.from_dict(yaml.safe_load(Path(a.params).read_text(encoding='utf-8')))
        r = evaluate(read_presses(a.csv), params)
        print(f"正确 {r['correct']}，错误 {r['wrong']}，不确定 {r['uncertain']}")
    else:
        rows = summary(a.root)
        if not rows:
            raise SystemExit(f'{a.root} 下没有 result.json')
        print('记录  策略  布局  结果  正确  按压  移动  折返  误通行  用时(s)')
        for r in rows:
            print(r['dir'], r['policy'], r.get('board', '-'), r['outcome'], r.get('correct', '-'),
                  r['total_presses'], r['moves'], r['backtracks'], len(r.get('false_pass', [])),
                  '-' if r['duration_s'] is None else f"{r['duration_s']:.1f}")
        print('\n按布局的平均按压次数（只含完成的探索，失败见上表）：')
        for board in sorted({r.get('board', '-') for r in rows}):
            line = []
            for p in sorted({r['policy'] for r in rows}):
                n = [r['total_presses'] for r in rows
                     if r.get('board', '-') == board and r['policy'] == p and r['outcome'] == 'done']
                line.append(f'{p}: {statistics.mean(n):.1f}（{len(n)} 次）' if n else f'{p}: 无')
            print(f'  {board}  ' + '，'.join(line))


if __name__ == '__main__':
    main()
