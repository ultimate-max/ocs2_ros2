"""
perceptive_mpc_demo.launch.py —— 感知 MPC 过障演示。

资源都在 ocs2_ros2 里，不依赖工作空间的 legged_* 包：
  URDF / 网格     ocs2_robotic_assets（ocs2_ros2/submodules）
  分割参数        本包 config/perception_parameters.yaml
  楼梯 PNG        本包 data/stairs.png
  平面分割库      convex_plane_decomposition_ros（ocs2_ros2/submodules）
  地形模型        segmented_planes_terrain_model → ocs2_switched_model_interface

只拉起：
  robot_state_publisher
  rviz2（config/rviz/demo_config.rviz）
  ocs2_anymal_loopshaping_mpc_perceptive_demo

没有 gait / target / motion 命令窗口。地形和前向距离在 launch 参数里给死，
节点内部自己跑平面分割、外推参考、闭环 MPC。

默认地形是 31 cm 踏面 / 16 cm 踢面的上下楼梯（data/stairs.png）：
  x=1.00 开始上楼，x=3.48–4.68 平台，x=4.68–6.85 下楼回到地面。
  forward_distance 默认 8 m，才能走完下楼。

关键参数：
  terrain_name      data/ 下的 PNG，默认 stairs.png
  terrain_scale     高程缩放，楼梯必须是 1.28（白色=8×0.16 m）
  forward_distance  要走的前方距离 [m]，默认 8.0
  forward_velocity  默认 0.5 m/s
  adaptReferenceToTerrain  True：机身参考贴地形
  perception_parameter_file  凸平面分割 yaml（默认本包）

原来的单级台阶：
  terrain_name:=step.png terrain_scale:=0.35 forward_distance:=3.0
"""

import os

import xacro
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    loopshaping_share = get_package_share_directory('ocs2_anymal_loopshaping_mpc')
    rviz_config_file = os.path.join(loopshaping_share, 'config', 'rviz', 'demo_config.rviz')
    perception_yaml = os.path.join(loopshaping_share, 'config', 'perception_parameters.yaml')
    # Meshes are package://ocs2_robotic_assets/... — also inside ocs2_ros2.
    urdf_model_path = os.path.join(
        get_package_share_directory('ocs2_robotic_assets'),
        'resources', 'anymal_c', 'urdf', 'anymal.urdf',
    )
    # ROS 2 Jazzy/Lyrical robot_state_publisher no longer accepts a URDF path
    # as positional argument; parse here and pass as `robot_description`.
    robot_description = xacro.process_file(urdf_model_path).toxml()

    return LaunchDescription([
        DeclareLaunchArgument(
            name='robot_name',
            default_value='anymal_c'
        ),
        DeclareLaunchArgument(
            name='config_name',
            default_value='c_series'
        ),
        DeclareLaunchArgument(
            name='terrain_name',
            default_value='stairs.png',
            description='PNG under ocs2_anymal_loopshaping_mpc/data (stairs.png, step.png, ...).',
        ),
        DeclareLaunchArgument(
            name='terrain_scale',
            default_value='1.28',
            description='White-pixel height in metres. Use 1.28 for stairs.png, 0.35 for step.png.',
        ),
        DeclareLaunchArgument(
            name='forward_distance',
            default_value='8.0',
            description='How far to walk in +x [m]. Stairs need ~8 m to finish the descent.',
        ),
        DeclareLaunchArgument(
            name='forward_velocity',
            default_value='0.5',
            description='Heading speed [m/s] used to build the gait and base reference.',
        ),
        DeclareLaunchArgument(
            name='perception_parameter_file',
            default_value=perception_yaml,
            description='Convex plane decomposition yaml. Default is this package, not convex_plane_decomposition_ros.',
        ),
        LogInfo(msg=[
            '[perceptive_mpc_demo] terrain=', LaunchConfiguration('terrain_name'),
            ' scale=', LaunchConfiguration('terrain_scale'),
            ' distance=', LaunchConfiguration('forward_distance'),
            ' vel=', LaunchConfiguration('forward_velocity'),
        ]),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name='robot_state_publisher',
            output='screen',
            parameters=[{
                'publish_frequency': 100.0,
                'use_tf_static': True,
                'robot_description': robot_description,
            }],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz_ocs2',
            output='screen',
            arguments=["-d", rviz_config_file]
        ),
        # 单进程过障：读 PNG、分割平面、闭环 MPC、再循环发布可视化。
        Node(
            package='ocs2_anymal_loopshaping_mpc',
            executable='ocs2_anymal_loopshaping_mpc_perceptive_demo',
            name='ocs2_anymal_loopshaping_mpc_perceptive_demo',
            output='screen',
            parameters=[
                {
                    'config_name': LaunchConfiguration('config_name'),
                    'forward_velocity': LaunchConfiguration('forward_velocity'),
                    'forward_distance': LaunchConfiguration('forward_distance'),
                    'terrain_name': LaunchConfiguration('terrain_name'),
                    'ocs2_anymal_description': urdf_model_path,
                    'terrain_scale': LaunchConfiguration('terrain_scale'),
                    'adaptReferenceToTerrain': True
                },
                LaunchConfiguration('perception_parameter_file')
            ]
        ),
    ])
