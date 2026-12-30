"""真机 Panda 的显示和探索部分。机械臂由 follower_panda（libfranka，不依赖 ROS）单独控制，本文件只接收监视数据。

  ros2 launch tactile_explorer explore_panda.launch.py map:=2 use_vision:=true
"""
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SHARE = get_package_share_directory('tactile_explorer')
sys.path.insert(0, os.path.join(SHARE, 'launch'))
from common import common_arguments, dashboard, explorer, is_true, rviz  # noqa: E402


def setup(context):
    return [explorer(context, 'explorer_real.yaml', use_vision=is_true(context, 'use_vision'),
                     base_frame='panda_link0')]


def generate_launch_description():
    return LaunchDescription(common_arguments(truth_map=0) + [
        DeclareLaunchArgument('use_vision', default_value='false', description='用 ArUco 定位板和起终点'),
        Node(package='teleop_bridge', executable='udp_monitor', output='screen',
             parameters=[{'base_frame': 'panda_link0', 'joint_prefix': 'panda_joint'}]),
        Node(package='tactile_explorer', executable='board_vision', name='board_vision', output='screen',
             parameters=[os.path.join(SHARE, 'config', 'explorer_real.yaml'), {'base_frame': 'panda_link0'}],
             condition=IfCondition(LaunchConfiguration('use_vision'))),
        OpaqueFunction(function=setup),
        dashboard(),
        rviz('panda_link0'),
    ])
