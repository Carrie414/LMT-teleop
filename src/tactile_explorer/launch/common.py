"""三个启动文件共用的部分。"""
import os

from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from tactile_explorer.maps import make_board

SHARE = get_package_share_directory('tactile_explorer')


def common_arguments(truth_map):
    return [
        DeclareLaunchArgument('map', default_value=str(truth_map), description='真值地图：1、2、random；0 = 不核验'),
        DeclareLaunchArgument('seed', default_value='0', description='map:=random 时的地图编号，相同编号得到同一张'),
        DeclareLaunchArgument('n_soft', default_value='8', description='map:=random 时的软格数，方案用 6、8、10'),
        DeclareLaunchArgument('quarter_turns', default_value='0', description='板顺时针转几个 90°'),
        DeclareLaunchArgument('swap', default_value='false', description='是否交换起终点'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('dashboard', default_value='true', description='游戏窗口：热力图、曲线、信息栏、结束画面'),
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
    return make_board(name, int(get(context, 'seed')), int(get(context, 'n_soft')), int(get(context, 'quarter_turns')),
                      is_true(context, 'swap'))


def explorer(context, config, **extra):
    board = layout(context)
    params = {
        'log_dir': get(context, 'log_dir'),
        'trial_name': get(context, 'trial_name'), 'truth_map': ParameterValue(get(context, 'map'), value_type=str),
        'map_seed': int(get(context, 'seed')), 'n_soft': int(get(context, 'n_soft')),
        'quarter_turns': int(get(context, 'quarter_turns')), 'swap': is_true(context, 'swap'), **extra}
    if board is not None:
        params.update(start=list(board.start), goal=list(board.goal))
    return Node(package='tactile_explorer', executable='explorer', name='explorer', output='screen',
                parameters=[os.path.join(SHARE, 'config', config), params])


def dashboard():
    return Node(package='tactile_explorer', executable='dashboard', output='screen',
                condition=IfCondition(LaunchConfiguration('dashboard')))


def rviz(frame):
    return Node(package='rviz2', executable='rviz2', output='log',
                arguments=['-d', os.path.join(SHARE, 'rviz', 'explore.rviz'), '-f', frame],
                condition=IfCondition(LaunchConfiguration('rviz')))
