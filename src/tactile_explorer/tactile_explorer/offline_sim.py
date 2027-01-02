"""离线策略比较。

  FAST       现在使用的“最快路线”规则（route_planner.py），到达终点即完成
  A0 A1 A2   旧规则（planner.py），只能按相邻格，要求验证最短；保留作对照

  python3 -m tactile_explorer.offline_sim                       # 672 次：2 地图 × 4 方向 × 4 规则 × (1 + 20)
  python3 -m tactile_explorer.offline_sim --random_maps 1000 --n_blocked 8   # 另加随机地图（无噪声）

噪声：每次按压从标定范围（对数正态）里采样刚度，按“地图、种子、格子、复按序号”配对，
所以同一条件下不同策略按同一格得到相同读数，差异只来自策略。
没有标定数据时使用 --help 里列出的假设值；标定后请用 --calibration 换成实测数据。
"""
import argparse
import csv
import math
import random
import statistics
import zlib
from pathlib import Path

from .calibration import STEEL, compute_thresholds, fit_c0, read_labeled, stiffness_rows
from .maps import MAPS, MATERIAL_CELL, MATERIAL_LABEL, load_board, medium_count, random_board, verify
from .planner import Action, Cell, FINISHED, POLICIES, Planner
from .press import PressParams, classify
from .route_planner import CarSim, RoutePlanner, Times
from .scoring import SCORING_VERSION, exploration_score

RULES = POLICIES + ('FAST',)

# 假设值：类别 -> (刚度中位数 N/mm, 对数标准差)
DEFAULT_STIFFNESS = {'hard': (8.0, 0.20), 'medium': (1.75, 0.10), 'soft': (0.4, 0.25)}


def label_of(board, cell):
    return MATERIAL_LABEL[board.material(cell)]


def sample_stiffness(model, label, key):
    """key 决定随机数，保证配对。"""
    median, sigma = model[label]
    return median * math.exp(random.Random(zlib.crc32(repr(key).encode())).gauss(0, sigma))


def read_cell(board, cell, seed, model, params):
    """模拟按一格，不确定时复测一次。返回 (判断, 按压次数)。"""
    label = label_of(board, cell)
    for attempt in (1, 2):
        if seed is None:
            verdict = MATERIAL_CELL[board.material(cell)]
        else:
            verdict = classify(sample_stiffness(model, label, (board.name, seed, cell, attempt)), params)
        if verdict is not Cell.UNKNOWN:
            break
    return verdict, attempt


def reference_run(board, times=Times()):
    """不知道布局、判断全对、每次都按首选时的（按压次数, 总用时, 路线步数）。用来核对推荐规则。"""
    row, path = _run_fast(board, lambda cell: (MATERIAL_CELL[board.material(cell)], 1), times)
    if not path:
        raise ValueError(f'{board.name} 没有可走的路线')
    return row['presses'], row['seconds'], len(path) - 1


def run_fast(board, seed, model, params):
    """最快路线规则，每次都按首选。correct = 路线上没有误判的格子。"""
    row, _ = _run_fast(board, lambda cell: read_cell(board, cell, seed, model, params), Times())
    return {**row, 'seed': '' if seed is None else seed}


def _run_fast(board, read, times):
    planner, probe, presses, travel, clock = RoutePlanner(board.start, board.goal, times), board.start, 0, 0.0, 0.0
    probes = moves = 0
    car = CarSim(planner)
    while True:
        path = planner.hard_path()
        options = [] if path else planner.options(probe, car.cell, limit=1)
        if not options:
            break
        cell = options[0].cell
        distance = math.dist(cell, probe)
        travel += distance
        again = planner.cells[cell] is Cell.PENDING
        if not again:
            probes += 1
            moves += abs(cell[0] - probe[0]) + abs(cell[1] - probe[1])
        probe = cell
        verdict, n = read(cell)
        presses += n
        spent = distance * times.travel + n * times.press
        clock += spent
        car.advance(options[0].route, spent)
        planner.cells[cell] = Cell.PENDING if verdict is Cell.UNKNOWN else verdict
        if again and verdict is Cell.UNKNOWN:
            planner.exhausted.add(cell)
    _, false_pass, false_block = verify(board, planner.cells, ())
    correct = bool(path) and not any(board.is_blocked(c) for c in path)
    seconds = clock + car.finish() if path else clock
    score = exploration_score(probes, board.shortest_length()) if correct else ''
    return dict(board=board.name, policy='FAST', seed='', outcome='done' if path else 'no_path', correct=int(correct),
                false_pass=len(false_pass), false_block=len(false_block), presses=presses, moves=round(travel, 2),
                backtracks=0, seconds=seconds, effective_probes=probes, probe_moves=moves,
                scoring_version=SCORING_VERSION, score=score), path


def run_once(board, policy, seed, model, params):
    """seed = None 表示无噪声。"""
    if policy == 'FAST':
        return run_fast(board, seed, model, params)
    planner = Planner(board.start, board.goal, policy)
    presses = moves = backtracks = 0
    probe = board.start
    cells = set()
    distance = 0
    backtracking = False
    while True:
        advice = planner.advise()
        if advice.action in FINISHED:
            break
        if advice.action is Action.MOVE:
            planner.moved_to(advice.cell)
            moves += 1
            backtracks += not backtracking
            backtracking = True
            continue
        backtracking = False
        if advice.cell not in cells:
            cells.add(advice.cell)
            distance += abs(probe[0] - advice.cell[0]) + abs(probe[1] - advice.cell[1])
            probe = advice.cell
        verdict, n = read_cell(board, advice.cell, seed, model, params)
        presses += n
        if verdict is Cell.HARD:
            moves += 1
        planner.record(advice.cell, Cell.PENDING if verdict is Cell.UNKNOWN else verdict)
    ok, false_pass, false_block = verify(board, planner.cells, advice.path)
    return dict(board=board.name, policy=policy, seed='' if seed is None else seed,
                outcome=advice.action.value, correct=int(ok), false_pass=len(false_pass),
                false_block=len(false_block), presses=presses, moves=moves, backtracks=backtracks, seconds='',
                effective_probes=len(cells), probe_moves=distance, scoring_version=SCORING_VERSION,
                score=exploration_score(len(cells), board.shortest_length()) if ok and cells else '')


def summarize(rows):
    """每种策略的汇总，以及相对 A0 的配对差异。"""
    base = {(r['board'], r['seed']): r['presses'] for r in rows if r['policy'] == 'A0'}
    out = []
    for policy in RULES:
        mine = [r for r in rows if r['policy'] == policy]
        if not mine:
            continue
        verified = [r for r in mine if r['score'] != '']
        diff = [r['presses'] - base[(r['board'], r['seed'])] for r in mine]
        out.append(dict(policy=policy, runs=len(mine), correct=sum(r['correct'] for r in mine),
                        false_pass=sum(r['false_pass'] > 0 for r in mine),
                        unverified=sum(r['outcome'] == 'unverified' for r in mine),
                        mean_probes=statistics.mean(r['effective_probes'] for r in verified) if verified else None,
                        mean_probe_moves=statistics.mean(r['probe_moves'] for r in verified) if verified else None,
                        mean_score=statistics.mean(r['score'] for r in verified) if verified else None,
                        mean_presses=statistics.mean(r['presses'] for r in mine),
                        mean_moves=statistics.mean(r['moves'] for r in mine),
                        mean_diff=statistics.mean(diff), fewer=sum(d < 0 for d in diff),
                        equal=sum(d == 0 for d in diff), more=sum(d > 0 for d in diff)))
    return out


def print_summary(title, rows):
    print(f'\n== {title} ==')
    print('策略  次数  正确  有误通行  未验证  平均按压  平均移动  比A0  (少/平/多)  成功局探测/移动格数/探索分')
    for s in summarize(rows):
        detail = '无' if s['mean_score'] is None else (
            f"{s['mean_probes']:.2f} / {s['mean_probe_moves']:.2f} / {s['mean_score']:.1f}")
        print(f"{s['policy']:<4} {s['runs']:>5} {s['correct']:>5} {s['false_pass']:>8} {s['unverified']:>7} "
              f"{s['mean_presses']:>9.2f} {s['mean_moves']:>9.2f} {s['mean_diff']:>+6.2f}  "
              f"({s['fewer']}/{s['equal']}/{s['more']})  {detail}")
    scores = [r['score'] for r in rows if r['policy'] == 'FAST' and r['score'] != '']
    if scores:
        print(f'FAST 一直照推荐走的探索分：平均 {statistics.mean(scores):.1f}，最低 {min(scores):.1f}，最高 {max(scores):.1f}')


def model_from_calibration(path):
    presses = read_labeled(path)
    steel = any(p.label == STEEL for p in presses)
    if not steel:
        print('注意：没有钢块数据，按 c0 = 0 处理；离线仿真可以，不能据此设置真机')
    rows = stiffness_rows(presses, fit_c0(presses) if steel else 0.0)
    bounds = compute_thresholds(rows)
    model = {}
    for label in DEFAULT_STIFFNESS:
        logs = [math.log(k) for name, k in rows if name == label and math.isfinite(k)]
        if len(logs) < 3:
            raise ValueError(f'标定数据里 {label} 的有限刚度少于 3 次')
        model[label] = (math.exp(statistics.median(logs)), statistics.stdev(logs))
    return model, PressParams(**bounds).validate()


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter,
                                 epilog=f'默认刚度假设（中位数 N/mm，对数标准差）：{DEFAULT_STIFFNESS}')
    ap.add_argument('--seeds', type=int, default=20, help='噪声种子数')
    ap.add_argument('--random_maps', type=int, default=0, help='额外的随机可解地图数量（无噪声）')
    ap.add_argument('--n_blocked', type=int, default=8, help='随机地图里不可通行的格数')
    ap.add_argument('--calibration', help='标定 CSV；不给则使用假设值')
    ap.add_argument('--out', default='logs/offline', help='输出目录')
    args = ap.parse_args(argv)

    if args.calibration:
        model, params = model_from_calibration(args.calibration)
    else:
        model, params = DEFAULT_STIFFNESS, PressParams()
        print('注意：没有给标定数据，噪声使用假设的刚度分布，结果只用于开发')

    rows = [run_once(load_board(m, k), policy, seed, model, params)
            for m in MAPS for k in range(4) for seed in [None, *range(args.seeds)] for policy in RULES]
    print(f'固定地图共 {len(rows)} 次')
    print_summary('无噪声', [r for r in rows if r['seed'] == ''])
    print_summary('有噪声', [r for r in rows if r['seed'] != ''])
    if args.random_maps:
        extra = [run_once(random_board(i, args.n_blocked, medium_count(args.n_blocked)), p, None, model, params) for i in range(args.random_maps)
                 for p in RULES]
        print_summary(f'随机地图 {args.random_maps} 张，每张 {args.n_blocked} 个不可通行格（无噪声）', extra)
        rows += extra

    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    with open(out / 'offline_runs.csv', 'w', encoding='utf-8', newline='') as f:
        w = csv.DictWriter(f, rows[0].keys())
        w.writeheader()
        w.writerows(rows)
    print(f'\n明细：{out / "offline_runs.csv"}')


if __name__ == '__main__':
    main()
