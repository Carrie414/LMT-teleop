"""Gazebo fr3（带 10 mm 球形探头）+ 三材料实验板 + 逐级加力 + 外力回传 + 探索推荐 + RViz。Leader 另开终端运行。

  ros2 launch tactile_explorer explore_gazebo.launch.py leader_ip:=127.0.0.1
  ros2 launch tactile_explorer explore_gazebo.launch.py headless:=false   # 另开 Gazebo 窗口（录像用，仿真会变慢）
  ros2 launch tactile_explorer explore_gazebo.launch.py keyboard:=true rviz:=false   # 键盘主端
  ros2 launch tactile_explorer explore_gazebo.launch.py auto:=true headless:=true rviz:=false dashboard:=false   # 自动操作者

场景快照先生成一份，板（SDF）、从端参数和探索节点用的都是它。从端的判定参数取自 explorer_gazebo.yaml，
写进 assist.conf 后交给控制器，探索节点开局前再核对一遍。
"""
import os
import sys

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, Shutdown, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from tactile_explorer.gazebo_board import make_sdf
from tactile_explorer.press import PressParams

sys.path.insert(0, os.path.join(get_package_share_directory('tactile_explorer'), 'launch'))
from common import common_arguments, dashboard, explorer, get, rviz, scene  # noqa: E402


def config_noise(found):
    n = found.noise
    return {'sim_noise_n': n['force_std'], 'sim_noise_mm': n['depth_std'], 'sim_noise_bound': n['bound_sigma'],
            'sim_seed': found.seeds['noise']} if n else {}


def setup(context):
    keyboard = IfCondition(get(context, 'keyboard')).evaluate(context)
    if keyboard and (IfCondition(get(context, 'auto')).evaluate(context) or int(get(context, 'collect_reps'))):
        raise RuntimeError('键盘、自动操作者和批采只能选择一种')
    if keyboard and get(context, 'leader_ip') != '127.0.0.1':
        raise RuntimeError('键盘模式只支持本机 Gazebo，leader_ip 必须是 127.0.0.1')
    found, scene_path = scene(context)
    folder = os.path.dirname(scene_path)
    share = get_package_share_directory('tactile_explorer')
    with open(os.path.join(share, 'config', 'explorer_gazebo.yaml'), encoding='utf-8') as f:
        data = yaml.safe_load(f)
    config, follower = (data[k]['ros__parameters'] for k in ('explorer', 'gazebo_follower'))
    origin, probe = config['board_origin'], config['probe_offset']
    path = os.path.join(folder, 'board.sdf')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(make_sdf(found, origin, config['board_yaw_deg'], config['cell_size']))
    # 从端配置：判定参数与探索节点相同；末端是法兰，所以接触高度 = 板面 + 探头长
    conf = os.path.join(folder, 'assist.conf')
    speed = follower.pop('max_linear_velocity')
    values = {**follower, **PressParams.from_dict(config['press']).assist_values(), **config_noise(found),
              'assist_surface_z': origin[2] + probe}
    with open(conf, 'w', encoding='utf-8') as f:
        f.writelines(f'{k} = {v}\n' for k, v in values.items())
    controllers = os.path.join(folder, 'controllers.yaml')
    with open(os.path.join(get_package_share_directory('teleop_controllers'), 'config', 'teleop_controllers.yaml'),
              encoding='utf-8') as f:
        data = yaml.safe_load(f)
    data['teleop_cartesian_impedance_controller']['ros__parameters'].update(
        assist_config=conf, max_linear_velocity=speed, follow_target_orientation=False)       # 探头保持竖直向下
    with open(controllers, 'w', encoding='utf-8') as f:
        yaml.safe_dump(data, f)
    teleop = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('teleop_bringup'), 'launch',
                                                   'teleop_sim.launch.py')),
        launch_arguments={'force_feedback': 'true', 'leader_ip': get(context, 'leader_ip'), 'simulated': 'true',
                          'probe_length': str(probe), 'headless': get(context, 'headless'),
                          'controller_params': controllers}.items())
    spawn = Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-file', path, '-name', 'tactile_board'])
    reps = int(get(context, 'collect_reps'))
    if reps:        # 实验 A：批量采集代替游戏；退出时关闭整个仿真
        return [teleop, TimerAction(period=6.0, actions=[spawn]),
                Node(package='tactile_explorer', executable='gazebo_collect', name='explorer', output='screen',
                     parameters=[os.path.join(share, 'config', 'explorer_gazebo.yaml'), {
                         'scene_file': scene_path, 'assist_conf': conf, 'reps': reps, 'log_dir': get(context, 'log_dir'),
                         'resume': get(context, 'collect_resume'), 'map_seed': int(get(context, 'seed')),
                         'truth_map': ParameterValue(get(context, 'map'), value_type=str)}],
                     on_exit=[Shutdown()])]
    return [teleop, TimerAction(period=6.0, actions=[spawn]),
            explorer(context, 'explorer_gazebo.yaml', base_frame='fr3_link0', simulated=True, scene_file=scene_path,
                     assist_conf=conf, wait_for_engage=keyboard),
            Node(package='tactile_explorer', executable='keyboard_operator', output='screen',
                 parameters=[{'origin': origin, 'yaw': float(config['board_yaw_deg']), 'offset': float(probe),
                              'cell': float(config['cell_size'])}], on_exit=[Shutdown()]) if keyboard else
            Node(package='tactile_explorer', executable='auto_operator', output='screen',
                 parameters=[{'probe_offset': probe}], condition=IfCondition(get(context, 'auto')))]


def generate_launch_description():
    return LaunchDescription(common_arguments(truth_map=2) + [
        DeclareLaunchArgument('leader_ip', default_value='127.0.0.1', description='Leader 所在机器的 IP'),
        DeclareLaunchArgument('keyboard', default_value='false', description='键盘操纵仿真探头（本机图形窗口）'),
        DeclareLaunchArgument('auto', default_value='false', description='自动操作者（不需要 Falcon）'),
        DeclareLaunchArgument('collect_reps', default_value='0', description='> 0：不玩游戏，每格自动按这么多次（实验 A 用 5）'),
        DeclareLaunchArgument('collect_resume', default_value='', description='接着采这个目录里没有完成的计划位'),
        DeclareLaunchArgument('headless', default_value='true', description='只运行物理，不开 Gazebo 窗口；窗口会让仿真低于实时，录 Gazebo 画面时才设 false'),
        OpaqueFunction(function=setup),
        dashboard(),
        rviz('fr3_link0'),
    ])
