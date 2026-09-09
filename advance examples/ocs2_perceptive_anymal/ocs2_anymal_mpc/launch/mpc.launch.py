"""
mpc.launch.py —— 普通 MPC 的完整演示：求解 + dummy 仿真 + 三个命令终端。

同时拉起：
  visualization.launch.py     ocs2_quadruped_interface 的 RViz
  robot_state_publisher       发布 URDF TF
  ocs2_anymal_mpc_mpc_node    求解
  ocs2_anymal_mpc_dummy_mrt_node  前向积分可视化
  gait_command_node / target_command_node / motion_command_node

prefix 默认 xterm -e，因为三个 command 节点都要从 stdin 读键盘。
可用环境变量 OCS2_TERMINAL_PREFIX 覆盖，例如 gnome-terminal --。

参数：
  description_name  URDF 路径，同时作为 C++ 节点 argv[1]
  config_name       配置子目录名，例如 c_series
  target_command    target_command_node 的 task.info / targetCommand.info 路径
"""

import os

import xacro
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from launch.substitutions import LaunchConfiguration


def _robot_state_publisher_node(context, *args, **kwargs):
    # NOTE: description_name doubles as the URDF file path here for historical
    # reasons (the C++ MPC node also takes it as argv[1] -> getUrdfString()).
    # In ROS 2 Jazzy/Lyrical robot_state_publisher requires the URDF as a
    # `robot_description` parameter, so we parse the file here.
    urdf_file = context.launch_configurations['description_name']
    robot_description = xacro.process_file(urdf_file).toxml()
    return [Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'publish_frequency': 100.0,
            'use_tf_static': True,
            'robot_description': robot_description,
        }],
    )]


def generate_launch_description():
    # Default to xterm because it is the most portable choice across desktop
    # Linux, WSL, and container environments (e.g. distrobox), where
    # gnome-terminal is typically unavailable. Override via OCS2_TERMINAL_PREFIX,
    # e.g. `export OCS2_TERMINAL_PREFIX="gnome-terminal --"`.
    prefix = os.environ.get("OCS2_TERMINAL_PREFIX", "xterm -e")


    return LaunchDescription([
        DeclareLaunchArgument(
            name='robot_name'
        ),
        DeclareLaunchArgument(
            name='config_name',
            default_value=''
        ),
        DeclareLaunchArgument(
            name='rviz',
            default_value='true'
        ),
        DeclareLaunchArgument(
            name='target_command',
            default_value=''
        ),
        DeclareLaunchArgument(
            name='description_name',
            default_value='ocs2_anymal_description'
        ),
        
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(get_package_share_directory(
                    'ocs2_quadruped_interface'), 'launch/visualization.launch.py')
            ),
            launch_arguments={
                'description_name': LaunchConfiguration('description_name'),
            }.items()
        ),
        OpaqueFunction(function=_robot_state_publisher_node),
        # 求解器。argv = URDF 路径 + 配置名（c_series）。
        Node(
            package='ocs2_anymal_mpc',
            executable='ocs2_anymal_mpc_mpc_node',
            name='ocs2_anymal_mpc_mpc_node',
            arguments=[LaunchConfiguration('description_name'), LaunchConfiguration('config_name')],
            output='screen'
        ),
        # dummy 仿真，独占终端方便看 rollout 日志。
        Node(
            package='ocs2_anymal_mpc',
            executable='ocs2_anymal_mpc_dummy_mrt_node',
            name='ocs2_anymal_mpc_dummy_mrt_node',
            prefix=prefix,
            arguments=[LaunchConfiguration('description_name'), LaunchConfiguration('config_name')],
            output='screen'
        ),
        # 键盘选步态 → anymal_mpc_mode_schedule。
        Node(
            package='ocs2_anymal_commands',
            executable='gait_command_node',
            name='gait_command_node',
            prefix=prefix,
            output='screen'
        ),
        # 键盘 6 维相对位姿。arguments 是 targetCommand.info。
        Node(
            package='ocs2_anymal_commands',
            executable='target_command_node',
            name='target_command_node',
            prefix=prefix,
            arguments=[LaunchConfiguration('target_command')],
            output='screen'
        ),
        # 离线动作回放。'dummy' 表示发话题给本地 dummy MRT，不走控制器服务。
        Node(
            package='ocs2_anymal_commands',
            executable='motion_command_node',
            name='motion_command_node',
            prefix=prefix,
            arguments=['dummy'],
            output='screen'
        ),
    ])
