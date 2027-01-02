"""三材料：地图、场景快照、分类、路线排除和旧数据兼容。刚度都是合成值，不代表实物。"""
import json
import random
import re
from pathlib import Path

import pytest
from helpers import UNSURE_K
from test_runs import Game, edit_json

from tactile_explorer import check_run
from tactile_explorer.gazebo_board import make_sdf
from tactile_explorer.maps import Board, load_board, make_board, random_board, verify_run, wrong_material
from tactile_explorer.planner import BLOCKED, Cell
from tactile_explorer.press import PressParams, Stop, judge_levels
from tactile_explorer.route_planner import RoutePlanner, all_routes
from tactile_explorer.scene import Scene, load_materials, make_scene
from tactile_explorer.session import Outcome

PACKAGE = Path(check_run.__file__).parent
B1, B2 = (0, 1), (1, 1)


# ---------------- 布局 ----------------
def test_map_2_is_the_agreed_layout():
    b = load_board(2)
    assert b.materials == ('HHHMS', 'HMHHH', 'HHSMH', 'HSHHH', 'HHHSH')
    assert [b.count(m) for m in 'HMS'] == [18, 3, 4] and (b.start, b.goal) == ((0, 0), (4, 4))
    assert b.rows == ('00011', '01000', '00110', '01000', '00010') and b.shortest_length() == 8   # 通行掩码与旧图相同


def test_known_prefix_still_removes_the_same_routes():
    """固定前缀 B2、D3：都是中等，各按一次就排除。8512 → 1512 → 326；10 步长路线仍在。"""
    p = RoutePlanner((0, 0), (4, 4))
    counts = [p.stats().remaining]
    for cell in (B2, (2, 3)):
        p.cells[cell] = Cell.MEDIUM
        counts.append(p.stats().remaining)
    assert counts == [8512, 1512, 326]
    b = load_board(2)
    lengths = {len(r) - 1 for r in all_routes(b.start, b.goal)[0] if not any(b.is_blocked(c) for c in r)}
    assert min(lengths) == 8 and 10 in lengths


@pytest.mark.parametrize('n', [6, 8, 10])
def test_random_maps(n):
    """6/8/10 个不可通行格各 10 张固定种子：可解、起终点为硬、配比正确、可以复现。"""
    for seed in range(10):
        b = make_board('random', seed, n)
        medium = b.count('M')
        assert medium == {6: 2, 8: 3, 10: 4}[n] and b.count('S') == n - medium and b.shortest_length() >= 8
        assert b.material(b.start) == b.material(b.goal) == 'H' and make_board('random', seed, n).materials == b.materials
        assert make_board('random', seed, n, medium_share=0.0).rows == b.rows      # 改配比不改通行掩码
    assert make_board('random', 1, n, medium_share=1.0).count('S') == 0


def test_old_n_soft_keeps_its_meaning():
    """n_soft = 8 仍然是 8 个软格、没有中等格，而且是同一张图；不能和新参数混用。"""
    old, new = make_board('random', 7, n_soft=8), make_board('random', 7, 8)
    assert (old.count('S'), old.count('M')) == (8, 0) and old.rows == new.rows and 'soft8' in old.name
    assert old.rows == random_board(7, 8).rows
    with pytest.raises(ValueError, match='n_soft 是旧参数'):
        make_board('random', 7, n_blocked=8, n_soft=8)
    assert Board(['00011', '01000', '00110', '01000', '00010']).materials[0] == 'HHHSS'     # 旧的 0/1 地图


def test_medium_counts_as_blocked_everywhere():
    b = load_board(2)
    cells = {(r, c): Cell.UNKNOWN for r in range(5) for c in range(5)}
    assert verify_run(b, {**cells, B2: Cell.HARD}, [(0, 0), B2], False)[1] == [B2]           # 中判成硬：误通行
    assert verify_run(b, {**cells, B1: Cell.MEDIUM}, [(0, 0)], False)[2] == [B1]             # 硬判成中：误封锁
    assert verify_run(b, {**cells, B2: Cell.SOFT}, [(0, 0)], False)[1:] == ([], [])          # 中判成软：不影响通行
    assert wrong_material(b, {**cells, B2: Cell.SOFT, (2, 3): Cell.MEDIUM}) == [B2]


# ---------------- 场景快照 ----------------
def test_scene_is_reproducible_and_in_range():
    b, config = load_board(2), load_materials()
    s = make_scene(b, property_seed=3)
    assert s == make_scene(b, property_seed=3) and '待实测替换' in config['status']
    for i, (k, d) in enumerate(zip(s.stiffness, s.damping)):
        m = config['materials'][b.material(divmod(i, 5))]
        assert m['stiffness'][0] <= k <= m['stiffness'][1] and m['damping'][0] <= d <= m['damping'][1]
    hard = [k for i, k in enumerate(s.stiffness) if b.material(divmod(i, 5)) == 'H']
    assert len(set(hard)) == 18                                   # 每格各抽一次，不是整类同一个数


def test_three_seeds_are_independent():
    b = load_board(2)
    s = make_scene(b, property_seed=3, noise_seed=1)
    assert make_scene(b, property_seed=3, noise_seed=9).physics_sha() == s.physics_sha()       # 换噪声，物性不变
    assert make_scene(b, property_seed=4, noise_seed=1).physics_sha() != s.physics_sha()
    other = make_scene(make_board('random', 5, 8), layout_seed=5, property_seed=3)
    same = [i for i in range(25) if other.board.material(divmod(i, 5)) == b.material(divmod(i, 5))]
    assert same and all(other.stiffness[i] == s.stiffness[i] for i in same)                    # 换布局，抽样不串位
    assert make_scene(b, noise=False).noise == {} and not any('noise' in v for v in make_scene(b, noise=False).follower_args())


def test_every_backend_gets_the_same_snapshot(tmp_path):
    """保存、读回、传给 mock_follower 和 Gazebo 的数值都相同，单位为 N/m、N·s/m。"""
    s = make_scene(load_board(2), property_seed=3)
    s.save(tmp_path / 'scene.json')
    assert Scene.load(tmp_path / 'scene.json').to_dict() == json.loads(json.dumps(s.to_dict())) or \
        Scene.load(tmp_path / 'scene.json').physics_sha() == s.physics_sha()
    args = dict(a[2:].split('=', 1) for a in s.follower_args())
    mock = [float(v) for v in args['board_k_cells'].split(',')]
    sdf = make_sdf(s)
    springs = [float(v) for v in re.findall(r'<spring_stiffness>([\d.]+)<', sdf)]
    # 换算回静止时的力 / 位移：写进 SDF 的数值补偿了物理引擎在 1 ms 步长下的偏差
    gazebo = [k / (1 + (d * 1e-3 + k * 1e-6) / 0.5) for k, d in zip(springs, s.damping)]
    assert len(mock) == len(gazebo) == 25 and args['board_map'] == '/'.join(s.board.materials)
    for k, a, g in zip(s.stiffness, mock, gazebo):
        assert a == pytest.approx(k * 1000, rel=1e-4) and g == pytest.approx(k * 1000, rel=1e-4)
    assert '<size>0.0390 0.0390' in sdf                           # 40 mm 格距，39 mm 模块
    data = json.loads((tmp_path / 'scene.json').read_text(encoding='utf-8'))
    data['stiffness'][0] = 1.0
    (tmp_path / 'scene.json').write_text(json.dumps(data), encoding='utf-8')
    with pytest.raises(ValueError, match='指纹'):
        Scene.load(tmp_path / 'scene.json')


def test_bad_material_files_are_rejected(tmp_path):
    config = load_materials()
    for change, word in (({'units': {**config['units'], 'stiffness': 'N/m'}}, '单位'),
                         ({'materials': {**config['materials'], 'M': {'stiffness': [2, 1], 'damping': [1, 1]}}}, '范围无效')):
        f = tmp_path / 'm.json'
        f.write_text(json.dumps({**config, **change}), encoding='utf-8')
        with pytest.raises(ValueError, match=word):
            load_materials(f)


@pytest.mark.parametrize('module', ['press', 'planner', 'route_planner', 'session', 'autopilot', 'auto_operator', 'view',
                                    'dashboard'])
def test_online_code_never_imports_the_truth(module):
    """分类器、规划器、界面和自动操作者不接触地图、场景快照和材料配置。"""
    text = (PACKAGE / f'{module}.py').read_text(encoding='utf-8')
    assert not re.search(r'(from|import)\s+\S*(maps|scene|scoring|materials)\b', text)


# ---------------- 一局里的中等格 ----------------
def test_medium_is_excluded_at_once_without_a_retest(tmp_path):
    g = Game(tmp_path, load_board(2))
    g.press(B2)
    s = g.s
    assert s.planner.cells[B2] is Cell.MEDIUM and s.press_count == 1 and s.routes.remaining < s.routes.total
    assert all(B2 not in o.route for o in s.options) and s.target != B2 and '复测' not in s.advice_text()
    g.play()
    run = g.finish()
    assert run.errors == [] and g.result['correct'] and g.result['wrong_material'] == []


def test_medium_and_soft_corrections_never_open_a_route(tmp_path):
    g = Game(tmp_path, load_board(2))
    s, left = g.s, None
    for k, state in ((1.8, Cell.MEDIUM), (0.4, Cell.SOFT), (1.8, Cell.MEDIUM), (UNSURE_K, Cell.MEDIUM), (1.8, Cell.MEDIUM)):
        g.press(B2, k)
        assert s.planner.cells[B2] is state and all(B2 not in o.route for o in s.options)
        left = left or s.routes.remaining
        assert s.routes.remaining == left and s.routes.restored == 0 and B2 not in s._conflicts
    g.rec.close()


def test_medium_against_hard_is_a_conflict(tmp_path):
    """硬和中矛盾：影响能否通行，要再测一次，三次取多数。"""
    for third, state in ((8.0, Cell.HARD), (1.8, Cell.MEDIUM), (0.4, Cell.SOFT)):
        g = Game(tmp_path, load_board(2), hazard=None)
        g.press(B1, 8.0)
        g.press(B1, 1.8)
        assert g.s.planner.cells[B1] is Cell.PENDING and g.s.target == B1
        g.press(B1, third)
        assert g.s.planner.cells[B1] is state
        g.rec.close()


def test_driving_over_a_medium_cell_fails(tmp_path):
    g = Game(tmp_path, load_board(2))
    g.press(B1)
    g.press(B2, 8.0)                      # 中等格误读成硬，小车开了上去
    g.idle(3)
    run = g.finish()
    assert run.errors == [] and g.result['outcome'] == 'stuck' and g.s.car == B2
    assert g.result['score'] is None and B2 in map(tuple, g.result['false_pass'])


# ---------------- 连通时间 ----------------
ROUTE = [(0, 1), (0, 2), (1, 2), (1, 3), (1, 4), (2, 4), (3, 4), (4, 4)]


def test_link_times_are_separate_from_arrival(tmp_path):
    """先连通，走过的格子读数矛盾后断开，复测后再连通，最后小车到达：四个时刻各自记录。"""
    g = Game(tmp_path, load_board(2))
    for cell in ROUTE:
        g.press(cell)
    g.press((3, 4), 0.4)
    g.press((3, 4), 8.0)
    g.idle(10)
    run, t = g.finish(), g.result['link_times']
    assert run.errors == [] and g.result['outcome'] == 'done'
    assert [k for k, _ in t['changes']] == ['unlinked', 'linked']
    assert 0 < t['first_linked'] < t['final_linked'] < t['car_arrived'] == pytest.approx(g.result['actual_time'])
    for key in ('first_linked', 'final_linked', 'car_arrived'):
        edit_json(g.rec.dir, 'result.json', link_times={**t, key: t[key] + 0.5})
        assert any(key in e for e in check_run.Run(g.rec.dir).errors)


def test_no_link_when_the_route_was_never_complete(tmp_path):
    g = Game(tmp_path, load_board(2), time_limit=145.0)
    g.press(B1)
    g.idle(g.s.time_limit)
    assert g.finish().errors == [] and g.result['link_times'] == dict(first_linked=None, changes=[], final_linked=None,
                                                                      car_arrived=None)


# ---------------- 旧数据 ----------------
def as_old_log(folder):
    """把一份记录改回 2027-01 之前的写法：软硬二分类，没有材料、连通时间。"""
    run = json.loads((folder / 'run.json').read_text(encoding='utf-8'))
    press = {k: v for k, v in run['press'].items() if 'medium' not in k}
    edit_json(folder, 'run.json', press=press)
    for name, drop in (('run.json', ['material_model']), ('truth.json', ['materials']), (
            'result.json', ['material_model', 'link_times', 'truth_materials', 'wrong_material'])):
        data = json.loads((folder / name).read_text(encoding='utf-8'))
        for k in drop:
            data.pop(k, None)
        if name == 'result.json':
            data['passed_soft'] = data.pop('passed_blocked')
        (folder / name).write_text(json.dumps(data), encoding='utf-8')
    f = folder / 'events.csv'
    f.write_text(''.join(v for v in f.read_text(encoding='utf-8').splitlines(True) if 'linked' not in v), encoding='utf-8')


def test_old_two_class_logs_still_pass(tmp_path):
    old = Board(['00011', '01000', '00110', '01000', '00010'], name='map2')
    g = Game(tmp_path, old)
    g.play()
    g.finish()
    as_old_log(g.rec.dir)
    assert check_run.Run(g.rec.dir).errors == []


def test_two_class_parameters_only_replay_old_data():
    """没有中等范围的旧配置：1.8 仍是“临界”，结果标为旧模型；只写一部分边界会被拒绝。"""
    old = PressParams(k_medium_min=0, k_medium_max=0).validate()
    levels = [(f, (f - 1) / 1.8) for f in range(1, 6)]
    assert judge_levels(levels, Stop.MAX_FORCE, old, levels[-1]).verdict is Cell.UNKNOWN and old.material_model == 'two_class_v1'
    assert judge_levels(levels, Stop.MAX_FORCE, PressParams(), levels[-1]).verdict is Cell.MEDIUM
    with pytest.raises(ValueError, match='四个一起写'):
        PressParams.from_dict({'k_soft_max': 0.7, 'k_hard_min': 4.0, 'c0': 0.0})


# ---------------- 自动回归：随机图上从头玩到尾 ----------------
@pytest.mark.parametrize('n', [6, 8, 10])
def test_smoke_games(tmp_path, n):
    """三档各 10 张固定种子：能到达、不误通行、小车只走硬格，日志可以复算。"""
    for seed in range(10):
        board = make_board('random', seed, n)
        g = Game(tmp_path, board, f'b{n}_{seed}')
        scene = make_scene(board, property_seed=seed)
        while g.s.target:
            g.press(g.s.target, scene.true_stiffness(g.s.target))
        g.idle(20)
        run = g.finish()
        assert run.errors == [] and g.result['correct'] and g.result['wrong_material'] == []
        assert all(board.material(c) == 'H' for c in g.s.car_trail) and 0 < g.result['score'] <= 100
        assert all(s in BLOCKED for c, s in g.s.planner.cells.items() if s not in (Cell.HARD, Cell.UNKNOWN))


def test_noise_moves_the_reading_but_not_the_cell():
    """同一格重复按压：真实刚度不变，读数在小范围内波动，类别不变。"""
    scene, rng = make_scene(load_board(2), property_seed=1), random.Random(4)
    for cell in ((0, 0), B2, (0, 4)):
        k, seen = scene.true_stiffness(cell), set()
        for _ in range(20):
            points = [(f, max(0.0, (f - 1) / k) + rng.uniform(-0.01, 0.01)) for f in range(1, 6) if (f - 1) / k < 8]
            stop = Stop.HARD if k > 3 else Stop.MAX_FORCE if len(points) == 5 else Stop.DEPTH
            r = judge_levels(points, stop, PressParams(), points[-1])
            seen.add((r.verdict, round(r.stiffness, 6)))
            assert r.stiffness == pytest.approx(k, rel=0.25)
        assert len({v for v, _ in seen}) == 1 and len(seen) == 20
