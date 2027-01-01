"""生成 Gazebo 实验板（SDF）。

Gazebo 默认物理引擎 DART 不支持按材料设置接触刚度，所以每个格子做成一块独立的压板：
竖直移动关节 + 关节弹簧，刚度和阻尼取自场景快照（scene.py）。外观完全相同，看不出材料。

  python3 -m tactile_explorer.gazebo_board --map 2 --quarter_turns 2 --swap --out board.sdf --scene scene.json
"""
import argparse
from pathlib import Path

from .geometry import BoardFrame
from .maps import load_board
from .planner import N
from .scene import N_PER_M, make_scene


STEP = 0.001      # Gazebo 物理步长 (s)，empty.sdf 的默认值


def joint_spring(k, d, mass, dt=STEP):
    """写进 SDF 的弹簧刚度 (N/m)，使压板静止时的 力 / 位移 正好等于 k。

    DART 把关节弹簧和阻尼按隐式处理，接触力另外求解；压板很轻时，静态位移会偏大 1 + (d·dt + k·dt²) / m 倍
    （2027-01-02 用砝码静压验证：50 g 的压板在 2 / 8 N/mm 下偏大 44% / 56%）。这里反过来解出要写的刚度。
    """
    if k * dt * dt >= 0.5 * mass:
        raise ValueError(f'压板质量 {mass} kg 太小，{dt * 1e3:g} ms 步长下算不准 {k:g} N/m 的弹簧')
    return k * (1 + d * dt / mass) / (1 - k * dt * dt / mass)


def make_sdf(scene, origin=(0.5, 0.0, 0.30), yaw_deg=-90.0, cell=0.04, gap=0.001, travel=0.03, mass=0.5):
    """scene：场景快照；origin：板面中心（基座系，m）。SDF 用国际单位：N/m、N·s/m。

    格宽 40 mm、模块 39 mm、缝 1 mm，配合约 10 mm 的球形探头使用；法兰直径约 63 mm，不能直接拿来按。"""
    frame, thick = BoardFrame.from_yaw(origin, yaw_deg), 0.01
    if origin[2] <= travel + thick:
        raise ValueError('板面太低，放不下压板行程')
    size, base_h = N * cell, origin[2] - thick - travel
    pads = []
    for r in range(N):
        for c in range(N):
            x, y, z = frame.to_base(((c - (N - 1) / 2) * cell, ((N - 1) / 2 - r) * cell, -thick / 2))
            k, d = scene.stiffness[r * N + c] * N_PER_M, scene.damping[r * N + c]
            pads.append(f'''
    <link name="pad_{r}_{c}">
      <pose>{x:.5f} {y:.5f} {z:.5f} 0 0 0</pose>
      <gravity>false</gravity>
      <inertial><mass>{mass}</mass><inertia><ixx>1e-4</ixx><iyy>1e-4</iyy><izz>1e-4</izz></inertia></inertial>
      <collision name="c"><geometry><box><size>{cell - gap:.4f} {cell - gap:.4f} {thick}</size></box></geometry></collision>
      <visual name="v"><geometry><box><size>{cell - gap:.4f} {cell - gap:.4f} {thick}</size></box></geometry>
        <material><ambient>0.8 0.8 0.8 1</ambient><diffuse>0.8 0.8 0.8 1</diffuse></material></visual>
    </link>
    <joint name="spring_{r}_{c}" type="prismatic">
      <parent>base</parent><child>pad_{r}_{c}</child>
      <axis><xyz>0 0 1</xyz>
        <limit><lower>{-travel}</lower><upper>0</upper></limit>
        <dynamics><spring_reference>0</spring_reference><spring_stiffness>{joint_spring(k, d, mass):.3f}</spring_stiffness><damping>{d:.2f}</damping></dynamics>
      </axis>
    </joint>''')
    return f'''<?xml version="1.0"?>
<sdf version="1.9">
  <model name="tactile_board">
    <joint name="fix" type="fixed"><parent>world</parent><child>base</child></joint>
    <link name="base">
      <pose>{origin[0]} {origin[1]} {base_h / 2:.5f} 0 0 0</pose>
      <inertial><mass>20</mass><inertia><ixx>1</ixx><iyy>1</iyy><izz>1</izz></inertia></inertial>
      <collision name="c"><geometry><box><size>{size:.4f} {size:.4f} {base_h:.5f}</size></box></geometry></collision>
      <visual name="v"><geometry><box><size>{size:.4f} {size:.4f} {base_h:.5f}</size></box></geometry>
        <material><ambient>0.3 0.35 0.4 1</ambient><diffuse>0.3 0.35 0.4 1</diffuse></material></visual>
    </link>{''.join(pads)}
  </model>
</sdf>
'''


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--map', type=int, default=2)
    ap.add_argument('--quarter_turns', type=int, default=0)
    ap.add_argument('--swap', action='store_true')
    ap.add_argument('--materials', default='sim_v1', help='材料配置，见 materials/')
    ap.add_argument('--property_seed', type=int, default=0)
    ap.add_argument('--out', default='tactile_board.sdf')
    ap.add_argument('--scene', help='同时保存场景快照')
    a = ap.parse_args(argv)
    scene = make_scene(load_board(a.map, a.quarter_turns, a.swap), a.materials, property_seed=a.property_seed)
    Path(a.out).write_text(make_sdf(scene), encoding='utf-8')
    if a.scene:
        scene.save(a.scene)
    print(f'已写入 {a.out}')


if __name__ == '__main__':
    main()
