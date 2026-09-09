"""
visualize.launch.py —— 只在 RViz 里看 URDF，不跑 MPC。

拉起三个节点：
  robot_state_publisher      发布 TF / robot_description
  joint_state_publisher_gui  用滑条改 12 个关节角
  rviz2                      加载 config/visualize_urdf.rviz

参数 robot_name：
  anymal_c  默认。URDF 来自 ocs2_robotic_assets
  camel     本包 urdf/anymal_camel_rsl.urdf（README 建议先不要用）

这和 mpc.launch.py 无关：这里没有求解器，也没有 dummy MRT。
"""

import xacro
from launch import LaunchDescription, LaunchContext
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def get_urdf_file(robot_name):
    if robot_name == 'anymal_c':
        urdf_file = get_package_share_directory('ocs2_robotic_assets') + "/resources/anymal_c/urdf/anymal.urdf"
    elif robot_name == 'camel':
        urdf_file = get_package_share_directory('ocs2_anymal_models') + "/urdf/anymal_camel_rsl.urdf"
    else:
        raise ValueError("Invalid robot_name: " + robot_name)
    return urdf_file


def launch_setup(context, *args, **kwargs):
    rviz_config_file = get_package_share_directory('ocs2_anymal_models') + "/config/visualize_urdf.rviz"

    robot_name = LaunchConfiguration('robot_name').perform(context)
    print("Visualizing robot: " + robot_name)
    urdf_file = get_urdf_file(robot_name)
    robot_description = xacro.process_file(urdf_file).toxml()

    return [
        # 把 URDF 变成 TF。Jazzy 起必须走 robot_description 参数，不能再把路径当 argv。
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[
                {
                    'publish_frequency': 100.0,
                    'use_tf_static': True,
                    'robot_description': robot_description,
                },
            ],
        ),
        # GUI 滑条发布 /joint_states，用来检查各关节转动方向和零位。
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            name='joint_state_publisher',
            output='screen',
            parameters=[
                {
                    'use_gui': True,
                    'rate': 100.0
                },
            ]
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz_ocs2',
            output='screen',
            arguments=["-d", rviz_config_file]
        )
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            name='robot_name',
            default_value='anymal_c',
            description='Name of the robot to visualize'
        ),
        OpaqueFunction(function=launch_setup)
    ])
