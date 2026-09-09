"""
perceptive_mpc_demo.launch.py —— 感知 MPC 过障演示。

只拉起：
  robot_state_publisher
  rviz2（config/rviz/demo_config.rviz）
  ocs2_anymal_loopshaping_mpc_perceptive_demo

没有 gait / target / motion 命令窗口。地形和前向距离在 launch 参数里给死，
节点内部自己跑平面分割、外推参考、闭环 MPC。

关键参数：
  terrain_name      data/ 下的 PNG，默认 step.png
  terrain_scale     高程缩放，默认 0.35
  forward_distance  要走的前方距离 [m]，默认 3.0
  forward_velocity  在 Node 参数里写死 0.5 m/s
  adaptReferenceToTerrain  True：机身参考贴地形
  perception_parameter_file  凸平面分割 yaml
"""

import xacro
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    rviz_config_file = get_package_share_directory('ocs2_anymal_loopshaping_mpc') + "/config/rviz/demo_config.rviz"
    urdf_model_path = get_package_share_directory('ocs2_robotic_assets') + "/resources/anymal_c/urdf/anymal.urdf"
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
            default_value='step.png'
        ),
        DeclareLaunchArgument(
            name='terrain_scale',
            default_value='0.35'
        ),
        DeclareLaunchArgument(
            name='forward_distance',
            default_value='3.0'
        ),
        DeclareLaunchArgument(
            name='perception_parameter_file',
            default_value=get_package_share_directory(
                'convex_plane_decomposition_ros') + '/config/parameters.yaml'
        ),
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
                    'forward_velocity': 0.5,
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
