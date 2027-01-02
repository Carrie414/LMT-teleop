"""三个启动文件共用的部分。"""
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from tactile_explorer.maps import MEDIUM_SHARE, make_board
from tactile_explorer.scene import make_scene

SHARE = get_package_share_directory('tactile_explorer')


def common_arguments(truth_map):
    return [
        DeclareLaunchArgument('map', default_value=str(truth_map), description='真值地图：1、2、random；0 = 不核验'),
        DeclareLaunchArgument('seed', default_value='0', description='map:=random 时的地图编号，相同编号得到同一张'),
        DeclareLaunchArgument('n_blocked', default_value='0', description='map:=random 时的不可通行格数，方案用 6、8、10；0 = 默认 8'),
        DeclareLaunchArgument('medium_share', default_value=str(MEDIUM_SHARE), description='不可通行格里中等材料的比例'),
        DeclareLaunchArgument('n_soft', default_value='0',
                              description='旧参数，含义不变：全部不可通行格都是软格；0 = 不用。不能与 n_blocked 同时给出'),
        DeclareLaunchArgument('materials', default_value='sim_v1', description='仿真材料配置：sim_v1、legacy_v0 或 JSON 文件'),
        DeclareLaunchArgument('property_seed', default_value='0', description='仿真：每格刚度和阻尼的随机种子'),
        DeclareLaunchArgument('noise_seed', default_value='1', description='仿真：测量噪声的随机种子'),
        DeclareLaunchArgument('noise', default_value='true', description='仿真：是否加入有界的力和位移噪声'),
        DeclareLaunchArgument('quarter_turns', default_value='0', description='板顺时针转几个 90°'),
        DeclareLaunchArgument('swap', default_value='false', description='是否交换起终点'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('dashboard', default_value='true', description='游戏窗口：热力图、曲线、信息栏、结束画面'),
        DeclareLaunchArgument('time_limit', default_value='0.0', description='整局实验限时（秒），0 为不限时'),
        DeclareLaunchArgument('log_dir', default_value='logs/explore'),
        DeclareLaunchArgument('trial_name', default_value=''),
    ]


def get(context, name):
    return LaunchConfiguration(name).perform(context)


def is_true(context, name):
    return get(context, name).lower() in ('true', '1')


def layout(context):
    """按 launch 参数得到布局；map = 0 时返回 None。"""
    name = get(context, 'map')
    if name == '0':
        return None
    return make_board(name, int(get(context, 'seed')), int(get(context, 'n_blocked')) or None,
                      int(get(context, 'quarter_turns')), is_true(context, 'swap'), float(get(context, 'medium_share')),
                      int(get(context, 'n_soft')) or None)


def scene(context):
    """仿真场景快照。返回 (Scene, 文件路径)：从端和探索节点用的是同一份，不各自抽样。"""
    board = layout(context)
    if board is None:
        raise RuntimeError('仿真需要 map:=1、map:=2 或 map:=random')
    found = make_scene(board, get(context, 'materials'), int(get(context, 'seed')), int(get(context, 'property_seed')),
                       int(get(context, 'noise_seed')), is_true(context, 'noise'))
    path = os.path.join(tempfile.mkdtemp(prefix='tactile_scene_'), 'scene.json')
    found.save(path)
    return found, path


def explorer(context, config, **extra):
    board = layout(context)
    params = {
        'log_dir': get(context, 'log_dir'), 'time_limit': float(get(context, 'time_limit')),
        'trial_name': get(context, 'trial_name'), 'truth_map': ParameterValue(get(context, 'map'), value_type=str),
        'map_seed': int(get(context, 'seed')), 'n_soft': int(get(context, 'n_soft')),
        'n_blocked': int(get(context, 'n_blocked')), 'medium_share': float(get(context, 'medium_share')),
        'quarter_turns': int(get(context, 'quarter_turns')), 'swap': is_true(context, 'swap'), **extra}
    if board is not None:
        params.update(start=list(board.start), goal=list(board.goal))
    return Node(package='tactile_explorer', executable='explorer', name='explorer', output='screen',
                parameters=[os.path.join(SHARE, 'config', config), params])


def dashboard():
    return Node(package='tactile_explorer', executable='dashboard', output='screen',
                condition=IfCondition(LaunchConfiguration('dashboard')))


def rviz(frame):
    return GroupAction([
        Node(package='rviz2', executable='rviz2', output='log',
             arguments=['-d', os.path.join(SHARE, 'rviz', 'explore.rviz'), '-f', frame]),
        Node(package='tactile_explorer', executable='rviz_board', output='screen'),     # 棋盘、小车和信息栏
    ], condition=IfCondition(LaunchConfiguration('rviz')))
