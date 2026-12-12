"""只启动桥接节点（控制器已经在跑时用）

    ros2 launch teleop_bringup bridge.launch.py tag:=run01
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bridge_yaml = os.path.join(get_package_share_directory('teleop_bridge'), 'config', 'bridge.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('tag', default_value=''),
        DeclareLaunchArgument('log_dir', default_value='logs'),
        DeclareLaunchArgument('leader_ip', default_value=''),
        Node(
            package='teleop_bridge',
            executable='teleop_bridge',
            name='teleop_bridge',
            output='screen',
            parameters=[bridge_yaml, {
                'tag': LaunchConfiguration('tag'),
                'log_dir': LaunchConfiguration('log_dir'),
                'leader_ip': LaunchConfiguration('leader_ip'),
            }],
        ),
    ])
