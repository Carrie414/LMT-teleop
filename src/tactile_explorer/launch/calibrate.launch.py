"""标定模式：登记样本并显示标定页面，不玩游戏。从端要先启动（真机 follower_panda，或加 mock:=true 用模拟板）。

  ros2 launch tactile_explorer calibrate.launch.py board_id:=LMT-B01 map:=2
  ros2 launch tactile_explorer calibrate.launch.py board_id:=SIM-B01 mock:=true      # 离线演练，另开终端运行 leader_falcon
"""
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

SHARE = get_package_share_directory('tactile_explorer')
sys.path.insert(0, os.path.join(SHARE, 'launch'))
from common import common_arguments, get, is_true, scene  # noqa: E402


def setup(context):
    mock = is_true(context, 'mock')
    params = {'board_id': ParameterValue(get(context, 'board_id'), value_type=str), 'purpose': get(context, 'purpose'),
              'truth_map': ParameterValue(get(context, 'map'), value_type=str),
              'quarter_turns': int(get(context, 'quarter_turns')), 'log_dir': get(context, 'calib_dir')}
    out = []
    if mock:
        found, path = scene(context)
        params['scene_file'] = path
        out.append(ExecuteProcess(cmd=['mock_follower', '--leader_ip=127.0.0.1', '--monitor_ip=127.0.0.1', '--log=false',
                                       *found.follower_args()], output='screen'))
    config = os.path.join(SHARE, 'config', 'explorer_mock.yaml' if mock else 'explorer_real.yaml')
    return [*out, Node(package='teleop_bridge', executable='udp_monitor', output='screen'),
            # yaml 里的参数写在 explorer 名下，所以沿用这个节点名
            Node(package='tactile_explorer', executable='calibration', name='explorer', output='screen',
                 parameters=[config, params]),
            Node(package='tactile_explorer', executable='calibration_page', output='screen')]


def generate_launch_description():
    return LaunchDescription(common_arguments(truth_map=2) + [
        DeclareLaunchArgument('board_id', description='板号，必填'),
        DeclareLaunchArgument('purpose', default_value='fit', description='fit = 标定拟合，check = 独立核对'),
        DeclareLaunchArgument('calib_dir', default_value='logs/calib'),
        DeclareLaunchArgument('mock', default_value='false'),
        OpaqueFunction(function=setup)])
