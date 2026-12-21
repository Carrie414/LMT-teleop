"""三个启动文件共用的部分。"""
import os

from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from tactile_explorer.maps import load_board

SHARE = get_package_share_directory('tactile_explorer')


def common_arguments(truth_map):
    return [
        DeclareLaunchArgument('policy', default_value='A0', choices=['A0', 'A1', 'A2'], description='推荐策略'),
        DeclareLaunchArgument('map', default_value=str(truth_map), description='板的真值地图编号；0 = 不核验'),
        DeclareLaunchArgument('quarter_turns', default_value='0', description='板顺时针转几个 90°'),
        DeclareLaunchArgument('swap', default_value='false', description='是否交换起终点'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('log_dir', default_value='logs/explore'),
        DeclareLaunchArgument('trial_name', default_value=''),
    ]


def get(context, name):
    return LaunchConfiguration(name).perform(context)


def is_true(context, name):
    return get(context, name).lower() in ('true', '1')


def layout(context):
    """按 launch 参数得到布局；map = 0 时返回 None。"""
    number = int(get(context, 'map'))
    return load_board(number, int(get(context, 'quarter_turns')), is_true(context, 'swap')) if number else None


def explorer(context, config, **extra):
    board = layout(context)
    params = {
        'policy': get(context, 'policy'), 'log_dir': get(context, 'log_dir'),
        'trial_name': get(context, 'trial_name'), 'truth_map': int(get(context, 'map')),
        'quarter_turns': int(get(context, 'quarter_turns')), 'swap': is_true(context, 'swap'), **extra}
    if board is not None:
        params.update(start=list(board.start), goal=list(board.goal))
    return Node(package='tactile_explorer', executable='explorer', name='explorer', output='screen',
                parameters=[os.path.join(SHARE, 'config', config), params])


def rviz(frame):
    return Node(package='rviz2', executable='rviz2', output='log',
                arguments=['-d', os.path.join(SHARE, 'rviz', 'explore.rviz'), '-f', frame],
                condition=IfCondition(LaunchConfiguration('rviz')))
