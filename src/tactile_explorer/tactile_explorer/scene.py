"""仿真场景快照：布局 + 每格的刚度和阻尼 + 噪声设置。先生成一份，再交给具体从端。

mock_follower 和 Gazebo 都用同一份快照，不各自抽样，所以换从端时布局和物性都不变。
布局、物性、测量噪声用三个互不相关的随机种子；同一格的物性开局抽一次，局内固定，重复按压只有噪声不同。

快照里有真值：只给物理后端和核验用，不能传给分类器、规划器、实时界面和自动操作者。
物性范围来自 materials/*.json，是仿真假设；“布局相同”不等于“物性已经和实体板匹配”。
"""
import hashlib
import json
import math
import random
from dataclasses import dataclass, field
from pathlib import Path

from .maps import MATERIAL_CELL, Board
from .planner import N

CONFIGS = Path(__file__).resolve().parent / 'materials'
DEFAULT_MATERIALS = 'sim_v1'
N_PER_M = 1000.0     # 1 N/mm = 1000 N/m


def load_materials(name=DEFAULT_MATERIALS):
    """name：materials/ 里的名字，或一个 JSON 文件的路径。"""
    path = Path(name) if str(name).endswith('.json') else CONFIGS / f'{name}.json'
    if not path.is_file():
        raise ValueError(f'找不到材料配置 {path}')
    config = json.loads(path.read_text(encoding='utf-8'))
    units = config.get('units', {})
    if units.get('stiffness') != 'N/mm' or units.get('damping') != 'N*s/m':
        raise ValueError(f'{path} 的单位必须是 stiffness: N/mm、damping: N*s/m，现在是 {units}')
    if config['distribution'] != 'uniform':
        raise ValueError(f'{path}：只支持 uniform 分布')
    for key in MATERIAL_CELL:
        m = config['materials'][key]
        for what in ('stiffness', 'damping'):
            lo, hi = m[what]
            if not (math.isfinite(hi) and 0 < lo <= hi):
                raise ValueError(f'{path}：{key} 的 {what} 范围无效 {m[what]}')
    return config


@dataclass(frozen=True)
class Scene:
    board: Board
    materials: str                  # 材料配置的版本
    stiffness: tuple                # 25 个值，按行排列，N/mm
    damping: tuple                  # 25 个值，N·s/m
    noise: dict = field(default_factory=dict)    # depth_std (mm)、force_std (N)、bound_sigma；空 = 无噪声
    seeds: dict = field(default_factory=dict)    # layout、property、noise
    status: str = ''

    def true_stiffness(self, cell):
        return self.stiffness[cell[0] * N + cell[1]]

    def physics_sha(self):
        """布局和物性的指纹，不含噪声：续采换噪声种子时它不变。"""
        data = [self.board.materials, self.stiffness, self.damping]
        return hashlib.sha256(json.dumps(data).encode()).hexdigest()[:16]

    def summary(self):
        """写进 run.json 的部分：不含布局和各格数值。"""
        return {'materials': self.materials, 'status': self.status, 'seeds': self.seeds, 'noise': self.noise,
                'physics_sha': self.physics_sha()}

    def to_dict(self):
        b = self.board
        return {'board': b.name, 'rows': b.materials, 'start': b.start, 'goal': b.goal, **self.summary(),
                'units': {'stiffness': 'N/mm', 'damping': 'N*s/m', 'depth_std': 'mm', 'force_std': 'N'},
                'stiffness': self.stiffness, 'damping': self.damping}

    def save(self, path):
        Path(path).write_text(json.dumps(self.to_dict(), ensure_ascii=False, indent=2), encoding='utf-8')

    @classmethod
    def load(cls, path):
        d = json.loads(Path(path).read_text(encoding='utf-8'))
        if d['units']['stiffness'] != 'N/mm' or len(d['stiffness']) != N * N or len(d['damping']) != N * N:
            raise ValueError(f'{path} 的单位或格数不对')
        scene = cls(Board(d['rows'], d['start'], d['goal'], d['board']), d['materials'], tuple(d['stiffness']),
                    tuple(d['damping']), d['noise'], d['seeds'], d['status'])
        if scene.physics_sha() != d['physics_sha']:
            raise ValueError(f'{path} 的内容与指纹不符，可能被改过')
        return scene

    def follower_args(self):
        """mock_follower 的参数。它使用国际单位：刚度 N/m，阻尼 N·s/m。"""
        args = [f'--board_map={self.board.as_text()}',
                '--board_k_cells=' + ','.join(f'{k * N_PER_M:.6g}' for k in self.stiffness),
                '--board_d_cells=' + ','.join(f'{d:.6g}' for d in self.damping),
                f"--sim_seed={self.seeds['noise']}"]
        if self.noise:
            args += [f"--sim_noise_mm={self.noise['depth_std']}", f"--sim_noise_n={self.noise['force_std']}",
                     f"--sim_noise_bound={self.noise['bound_sigma']}"]
        return args


def make_scene(board, materials=DEFAULT_MATERIALS, layout_seed=0, property_seed=0, noise_seed=1, noise=True):
    config = load_materials(materials)
    rng = random.Random(f'property/{property_seed}')
    cells = [config['materials'][board.material((r, c))] for r in range(N) for c in range(N)]
    # 每格固定抽两个 0–1 的数，再映射到这一格材料的范围：换布局时其他格子的抽样不受影响
    draws = [(rng.random(), rng.random()) for _ in cells]

    def value(bounds, u):
        return round(bounds[0] + (bounds[1] - bounds[0]) * u, 6)
    return Scene(board, config['version'], tuple(value(m['stiffness'], u) for m, (u, _) in zip(cells, draws)),
                 tuple(value(m['damping'], v) for m, (_, v) in zip(cells, draws)), dict(config['noise']) if noise else {},
                 {'layout': layout_seed, 'property': property_seed, 'noise': noise_seed}, config['status'])
