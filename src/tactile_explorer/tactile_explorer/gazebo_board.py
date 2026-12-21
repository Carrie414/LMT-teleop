"""生成 Gazebo 软硬实验板（SDF）。

Gazebo 默认物理引擎 DART 不支持按材料设置接触刚度，所以每个格子做成一块独立的压板：
竖直移动关节 + 关节弹簧，弹簧刚度就是这一格的软硬。外观完全相同，看不出软硬。

  python3 -m tactile_explorer.gazebo_board --map 2 --quarter_turns 2 --swap --out board.sdf
"""
import argparse
from pathlib import Path

from .geometry import BoardFrame
from .maps import load_board
from .planner import N


def make_sdf(board, origin=(0.5, 0.0, 0.30), yaw_deg=-90.0, cell=0.08, gap=0.006, k_hard=8000.0, k_soft=400.0,
             travel=0.03, mass=0.05, as_world_model=False):
    """origin：板面中心（基座系，m）；刚度单位 N/m。"""
    frame, thick = BoardFrame.from_yaw(origin, yaw_deg), 0.01
    if origin[2] <= travel + thick:
        raise ValueError('板面太低，放不下压板行程')
    size, base_h = N * cell, origin[2] - thick - travel
    pads = []
    for r in range(N):
        for c in range(N):
            x, y, z = frame.to_base(((c - (N - 1) / 2) * cell, ((N - 1) / 2 - r) * cell, -thick / 2))
            k = k_soft if board.is_soft((r, c)) else k_hard
            d = 2 * 0.7 * (k * mass) ** 0.5 + 2.0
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
        <dynamics><spring_reference>0</spring_reference><spring_stiffness>{k}</spring_stiffness><damping>{d:.2f}</damping></dynamics>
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
    ap.add_argument('--out', default='tactile_board.sdf')
    a = ap.parse_args(argv)
    Path(a.out).write_text(make_sdf(load_board(a.map, a.quarter_turns, a.swap)), encoding='utf-8')
    print(f'已写入 {a.out}')


if __name__ == '__main__':
    main()
