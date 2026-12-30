"""实验辅助命令：计算标定阈值、统计盲测、汇总探索记录。

  python3 -m tactile_explorer.experiment calibrate calib.csv --out press.yaml
  python3 -m tactile_explorer.experiment blind blind.csv --params press.yaml
  python3 -m tactile_explorer.experiment summary logs/explore
"""
import argparse
import json
import statistics
from pathlib import Path

import yaml

from .calibration import compute_thresholds, evaluate, read_c0, read_presses
from .scoring import SCORING_VERSION
from .press import PressParams


def summary(root):
    results = []
    for f in sorted(Path(root).glob('**/result.json')):
        results.append({**json.loads(f.read_text(encoding='utf-8')), 'dir': f.parent.name})
    return results


def seconds(r):
    return r.get('actual_time', r.get('duration_s'))


def score_of(r):
    """只汇总当前评分规则的分数；旧记录的分数含义不同，不混在一起。"""
    return r['score'] if r.get('scoring_version') == SCORING_VERSION else None


def _text(v):
    return '-' if v is None else f'{v:.1f}'


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    c = sub.add_parser('calibrate', help='由标定数据计算阈值')
    c.add_argument('csv')
    c.add_argument('--out', default='press.yaml')
    b = sub.add_parser('blind', help='统计盲测结果')
    b.add_argument('csv')
    b.add_argument('--params', required=True)
    m = sub.add_parser('summary', help='汇总探索记录')
    m.add_argument('root')
    a = ap.parse_args(argv)

    if a.cmd == 'calibrate':
        c0 = read_c0(a.csv)
        if c0 is None:
            print('注意：没有 steel（厚钢块）数据，c0 按 0 处理，硬格的刚度会偏低')
        soft_max, hard_min = compute_thresholds(read_presses(a.csv, c0 or 0.0))
        found = dict(k_soft_max=round(soft_max, 4), k_hard_min=round(hard_min, 4), c0=round(c0 or 0.0, 5))
        PressParams.from_dict(found)  # 检查取值
        # 只写标定得到的三个值，不覆盖接触阈值等其他参数
        Path(a.out).write_text(yaml.safe_dump(found, sort_keys=False), encoding='utf-8')
        print(f'软 <= {soft_max:.3f} N/mm，硬 >= {hard_min:.3f} N/mm，之间为不确定；c0 = {c0 or 0.0:.4f} mm/N')
        print(f'已写入 {a.out}：把这三行合并到 explorer_*.yaml 的 press 部分')
        print(f'从端也要用同样的值：--assist_k_hard={found["k_hard_min"]} --assist_c0={found["c0"]}')
    elif a.cmd == 'blind':
        params = PressParams.from_dict(yaml.safe_load(Path(a.params).read_text(encoding='utf-8')))
        r = evaluate(read_presses(a.csv, params.c0, params.k_max), params)
        print(f"正确 {r['correct']}，错误 {r['wrong']}，不确定 {r['uncertain']}")
    else:
        rows = summary(a.root)
        if not rows:
            raise SystemExit(f'{a.root} 下没有 result.json')
        print('记录  地图  结果  安全到达  按压  无效  弹跳  小车步数  误通行  用时(s)  总分')
        for r in rows:
            print(r['dir'], r.get('board', '-'), r['outcome'], r.get('correct', '-'), r.get('actual_presses', r.get('total_presses')),
                  r.get('invalid_presses', '-'), r.get('bounces', '-'), r.get('car_steps', r.get('moves', '-')),
                  len(r.get('false_pass', [])), _text(seconds(r)), _text(score_of(r)))
        done = [r for r in rows if r['outcome'] == 'done']
        print(f'\n完成 {len(done)}/{len(rows)} 局', end='')
        if done:
            print(f"，平均按压 {statistics.mean(r.get('actual_presses', r.get('total_presses')) for r in done):.1f} 次，"
                  f"平均用时 {statistics.mean(seconds(r) for r in done):.1f} s")
        else:
            print()


if __name__ == '__main__':
    main()
