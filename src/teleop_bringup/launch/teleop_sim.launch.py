"""阶段 1/2 Follower 端一键启动：Gazebo fr3 + 笛卡尔阻抗控制器 + 桥接节点

    ros2 launch teleop_bringup teleop_sim.launch.py
    ros2 launch teleop_bringup teleop_sim.launch.py force_feedback:=true leader_ip:=192.168.10.2   # P-F + 树莓派
    ros2 launch teleop_bringup teleop_sim.launch.py tag:=delay_050ms_run1 log_dir:=$HOME/teleop_logs

流程：
  1) 调用 franka_gazebo_bringup 的 gazebo_franka_arm_example_controller.launch.py 启动 Gazebo + fr3
     （它需要一个初始控制器，默认 gravity_compensation_example_controller，机械臂停在 ready 位姿）
  2) 等 switch_delay 秒，用 spawner 以 inactive 状态加载我们的 teleop_cartesian_impedance_controller
  3) spawner 结束后，switch_controllers：停掉初始控制器、激活我们的控制器（激活瞬间保持当前位姿）
  4) 启动 teleop_bridge（UDP <-> /teleop/*）

如果你已经用别的方式启动了 Gazebo，传 start_gazebo:=false，只做 2)~4)。
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            RegisterEventHandler, SetEnvironmentVariable, TimerAction)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

TELEOP_CONTROLLER = 'teleop_cartesian_impedance_controller'
STATE_BROADCASTER = 'franka_robot_state_broadcaster'
WRENCH_TOPIC = f'/{STATE_BROADCASTER}/external_wrench_in_base_frame'


def start_gazebo_text(start_gazebo):
    return PythonExpression(["'", start_gazebo, "'.lower() in ('true', '1')"])


def generate_launch_description():
    controllers_yaml = os.path.join(get_package_share_directory('teleop_controllers'), 'config',
                                    'teleop_controllers.yaml')
    bridge_yaml = os.path.join(get_package_share_directory('teleop_bridge'), 'config', 'bridge.yaml')

    start_gazebo = LaunchConfiguration('start_gazebo')
    initial_controller = LaunchConfiguration('initial_controller')
    load_gripper = LaunchConfiguration('load_gripper')
    switch_delay = LaunchConfiguration('switch_delay')
    start_bridge = LaunchConfiguration('start_bridge')
    controller_params = LaunchConfiguration('controller_params')
    tag = LaunchConfiguration('tag')
    log_dir = LaunchConfiguration('log_dir')
    leader_ip = LaunchConfiguration('leader_ip')
    force_feedback = LaunchConfiguration('force_feedback')

    args = [
        DeclareLaunchArgument('start_gazebo', default_value='true'),
        # 用重力补偿控制器做初始控制器：零任务力矩 + 插件重力补偿，机械臂停在生成时的 ready 位姿
        # （load_gripper:=false 时末端 = 法兰，实测 (0.307, 0, 0.590)、朝下，在工作空间盒内）。
        # 不要用 joint_impedance_example_controller：它让关节 4、5 按余弦摆动，切换时机械臂正在动，
        # 激活位姿每次不同，还可能落在工作空间盒外（控制器会拒绝激活）。
        DeclareLaunchArgument('initial_controller', default_value='gravity_compensation_example_controller',
                              description='Gazebo 启动时的初始控制器，之后切换成我们的控制器'),
        DeclareLaunchArgument('load_gripper', default_value='false'),
        DeclareLaunchArgument('switch_delay', default_value='10.0',
                              description='切换控制器前等待 Gazebo 和 controller_manager 的秒数'),
        DeclareLaunchArgument('start_bridge', default_value='true'),
        DeclareLaunchArgument('controller_params', default_value=controllers_yaml),
        DeclareLaunchArgument('force_feedback', default_value='false',
                              description='P-F：启动 franka_robot_state_broadcaster 并把外力发给 Leader'),
        DeclareLaunchArgument('leader_ip', default_value='',
                              description='树莓派 IP；设置后由本机先连树莓派，WSL / 虚拟机也能用'),
        DeclareLaunchArgument('tag', default_value='', description='日志子目录名（和 Leader 的 tag 对应）'),
        DeclareLaunchArgument('log_dir', default_value='logs'),
        DeclareLaunchArgument('probe_length', default_value='0',
                              description='> 0：使用带球形探头的 fr3 模型，值为法兰面到尖端的距离 (m)；0 = 原来的法兰末端'),
        DeclareLaunchArgument('simulated', default_value='true', description='本文件只用于 Gazebo，状态包标明是仿真'),
        DeclareLaunchArgument('headless', default_value='false', description='带探头时：只运行物理，不开 Gazebo 窗口'),
    ]
    probe_length = LaunchConfiguration('probe_length')
    with_probe = PythonExpression([start_gazebo_text(start_gazebo), ' and float(', probe_length, ') > 0'])
    flange_only = PythonExpression([start_gazebo_text(start_gazebo), ' and not float(', probe_length, ') > 0'])
    gazebo_probe = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('teleop_bringup'), 'launch',
                                                   'gazebo_fr3_probe.launch.py')),
        launch_arguments={'probe_length': probe_length, 'initial_controller': initial_controller,
                          'headless': LaunchConfiguration('headless')}.items(),
        condition=IfCondition(with_probe))

    franka_gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('franka_gazebo_bringup'), 'launch',
            'gazebo_franka_arm_example_controller.launch.py')),
        launch_arguments={
            'controller': initial_controller,
            'load_gripper': load_gripper,
        }.items(),
        condition=IfCondition(flange_only),
    )

    spawn_teleop = ExecuteProcess(
        cmd=['ros2', 'run', 'controller_manager', 'spawner', TELEOP_CONTROLLER,
             '--controller-manager', '/controller_manager',
             # 控制器类型写在 param-file 的 `type:` 里。Jazzy 的 spawner 已经没有 --controller-type 参数，
             # 传了会直接报 "unrecognized arguments"，控制器加载不上，后面的 --strict 切换也会失败。
             '--param-file', controller_params,
             '--inactive'],
        output='screen',
    )

    switch = ExecuteProcess(
        cmd=['ros2', 'control', 'switch_controllers',
             '--deactivate', initial_controller,
             '--activate', TELEOP_CONTROLLER,
             '--strict'],
        output='screen',
    )
    # start_gazebo:=false 且没有初始控制器时，只激活我们的
    switch_only_activate = ExecuteProcess(
        cmd=['ros2', 'control', 'switch_controllers', '--activate', TELEOP_CONTROLLER],
        output='screen',
    )

    def after_spawn():
        return RegisterEventHandler(OnProcessExit(
            target_action=spawn_teleop,
            on_exit=[
                TimerAction(period=0.5, actions=[switch],
                            condition=IfCondition(PythonExpression(["'", initial_controller, "' != ''"]))),
                TimerAction(period=0.5, actions=[switch_only_activate],
                            condition=IfCondition(PythonExpression(["'", initial_controller, "' == ''"]))),
            ]))

    # P-F 的外力来源：franka_ros2 自带的状态广播器（类型已在 franka_gazebo_controllers.yaml 里注册）
    spawn_broadcaster = ExecuteProcess(
        cmd=['ros2', 'run', 'controller_manager', 'spawner', STATE_BROADCASTER,
             '--controller-manager', '/controller_manager'],
        output='screen',
        condition=IfCondition(force_feedback),
    )
    wrench_topic = PythonExpression(["'", WRENCH_TOPIC, "' if '", force_feedback, "'.lower() == 'true' else ''"])

    bridge = Node(
        package='teleop_bridge',
        executable='teleop_bridge',
        name='teleop_bridge',
        output='screen',
        parameters=[bridge_yaml, {'tag': ParameterValue(tag, value_type=str), 'log_dir': log_dir,
                                   'leader_ip': ParameterValue(leader_ip, value_type=str),
                                   'simulated': ParameterValue(LaunchConfiguration('simulated'), value_type=bool),
                                   'ee_wrench_topic': ParameterValue(wrench_topic, value_type=str)}],
        condition=IfCondition(start_bridge),
    )

    # Fast DDS 2.14 的共享内存传输在新节点加入时，可能让正在发布的线程 sleep 333 ms（SharedMemTransport::find_port），
    # 外力、位姿或命令随之中断，超过 50 / 100 ms 的时限就会停车或作废。只用 UDP 就没有这条路径；已设置该变量时以用户的为准。
    # ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST 时 rmw 会强制加回共享内存，这里的设置无效，跑 Gazebo 时不要用它。
    udp_only = SetEnvironmentVariable('FASTDDS_BUILTIN_TRANSPORTS',
                                      EnvironmentVariable('FASTDDS_BUILTIN_TRANSPORTS', default_value='UDPv4'))

    return LaunchDescription(args + [
        udp_only,                # 必须在所有进程之前
        franka_gazebo,
        gazebo_probe,
        TimerAction(period=switch_delay, actions=[spawn_teleop]),
        after_spawn(),
        # 错开 5 s，避免和阻抗控制器的加载 / 切换同时进行
        TimerAction(period=PythonExpression([switch_delay, ' + 5.0']), actions=[spawn_broadcaster]),
        TimerAction(period=switch_delay, actions=[bridge]),
    ])
