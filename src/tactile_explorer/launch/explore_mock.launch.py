"""不需要 Gazebo 和机械臂：mock_follower（软硬板）+ 探索推荐 + RViz。

  ros2 launch tactile_explorer explore_mock.launch.py                      # 然后另开终端运行 leader_falcon（接 Falcon）
  ros2 launch tactile_explorer explore_mock.launch.py auto:=true           # 自动操作者，不需要 Falcon
  ros2 launch tactile_explorer explore_mock.launch.py map:=random seed:=7 n_soft:=8   # 随机地图
  ros2 launch tactile_explorer explore_mock.launch.py leader_ip:=192.168.10.2   # Leader 在树莓派上
"""
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

sys.path.insert(0, os.path.join(get_package_share_directory('tactile_explorer'), 'launch'))
from common import common_arguments, dashboard, explorer, get, layout, rviz  # noqa: E402


def setup(context):
    board = layout(context)
    if board is None:
        raise RuntimeError('模拟从端需要 map:=1、map:=2 或 map:=random')
    return [
        ExecuteProcess(cmd=[get(context, 'mock_follower'), f"--leader_ip={get(context, 'leader_ip')}",
                            '--monitor_ip=127.0.0.1', f'--board_map={board.as_text()}', '--log=false'],
                       output='screen'),
        Node(package='teleop_bridge', executable='udp_monitor', output='screen'),
        explorer(context, 'explorer_mock.yaml', simulated=True),
    ]


def generate_launch_description():
    return LaunchDescription(common_arguments(truth_map=2) + [
        DeclareLaunchArgument('leader_ip', default_value='127.0.0.1', description='Leader 所在机器的 IP'),
        DeclareLaunchArgument('mock_follower', default_value='mock_follower', description='mock_follower 的路径'),
        DeclareLaunchArgument('auto', default_value='false', description='自动操作者（不需要 Falcon）'),
        OpaqueFunction(function=setup),
        Node(package='tactile_explorer', executable='auto_operator', output='screen',
             condition=IfCondition(LaunchConfiguration('auto'))),
        dashboard(),
        rviz('base'),
    ])
