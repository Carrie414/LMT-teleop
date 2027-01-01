"""Gazebo + 带探头的 fr3 + 初始控制器。对应 franka_gazebo_bringup 的示例启动文件，只是换成我们自己的模型。

单独使用：ros2 launch teleop_bringup gazebo_fr3_probe.launch.py
通常由 teleop_sim.launch.py probe_length:=0.08 调用。headless:=true 时只运行物理，不开窗口。
"""
import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    def get(name):
        return LaunchConfiguration(name).perform(context)
    model = xacro.process_file(
        os.path.join(get_package_share_directory('teleop_bringup'), 'urdf', 'fr3_probe.gazebo.xacro'),
        mappings={'robot_type': 'fr3', 'hand': 'false', 'gazebo_effort': 'true', 'probe_length': get('probe_length')})
    os.environ['GZ_SIM_RESOURCE_PATH'] = os.path.dirname(get_package_share_directory('franka_description'))
    headless = get('headless').lower() in ('true', '1')
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': '-r -s empty.sdf' if headless else '-r empty.sdf'}.items())
    spawn = Node(package='ros_gz_sim', executable='create', arguments=['-topic', '/robot_description'], output='screen')
    controllers = Node(
        package='controller_manager', executable='spawner', output='screen',
        arguments=['joint_state_broadcaster', *filter(None, [get('initial_controller')]), '--controller-manager-timeout', '60'])
    return [
        gazebo,
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
             parameters=[{'robot_description': model.toxml()}]),
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock']),
        spawn,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[controllers]))]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('probe_length', default_value='0.08', description='法兰面到探头尖端 (m)'),
        DeclareLaunchArgument('initial_controller', default_value='gravity_compensation_example_controller'),
        DeclareLaunchArgument('headless', default_value='false', description='只运行物理，不开 Gazebo 窗口'),
        OpaqueFunction(function=setup)])
