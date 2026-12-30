"""Gazebo fr3 + 软硬实验板 + P-F 外力回传 + 探索推荐 + RViz。Leader 另开终端运行。

  ros2 launch tactile_explorer explore_gazebo.launch.py leader_ip:=127.0.0.1
"""
import os
import sys
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from tactile_explorer.gazebo_board import make_sdf

sys.path.insert(0, os.path.join(get_package_share_directory('tactile_explorer'), 'launch'))
from common import common_arguments, dashboard, explorer, get, layout, rviz  # noqa: E402


def setup(context):
    board = layout(context)
    if board is None:
        raise RuntimeError('Gazebo 需要 map:=1、map:=2 或 map:=random')
    path = os.path.join(tempfile.mkdtemp(prefix='tactile_board_'), 'board.sdf')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(make_sdf(board))
    teleop = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('teleop_bringup'), 'launch',
                                                   'teleop_sim.launch.py')),
        launch_arguments={'force_feedback': 'true', 'leader_ip': get(context, 'leader_ip')}.items())
    spawn = Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-file', path, '-name', 'tactile_board'])
    return [teleop, TimerAction(period=6.0, actions=[spawn]),
            explorer(context, 'explorer_gazebo.yaml', base_frame='fr3_link0', simulated=True)]


def generate_launch_description():
    return LaunchDescription(common_arguments(truth_map=2) + [
        DeclareLaunchArgument('leader_ip', default_value='127.0.0.1', description='Leader 所在机器的 IP'),
        OpaqueFunction(function=setup),
        dashboard(),
        rviz('fr3_link0'),
    ])
