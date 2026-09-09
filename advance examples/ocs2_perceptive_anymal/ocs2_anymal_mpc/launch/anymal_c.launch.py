"""
anymal_c.launch.py —— 普通 MPC 演示的推荐入口。

把 URDF 指到 ocs2_robotic_assets 的 anymal_c，配置用本包 config/c_series，
再 include mpc.launch.py。新手直接：

  ros2 launch ocs2_anymal_mpc anymal_c.launch.py
"""

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
from launch.substitutions import ThisLaunchFileDir


def generate_launch_description():
    target_command = get_package_share_directory('ocs2_anymal_mpc') + "/config/c_series/targetCommand.info"
    description_name = get_package_share_directory('ocs2_robotic_assets') + "/resources/anymal_c/urdf/anymal.urdf"

    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                [ThisLaunchFileDir(), '/mpc.launch.py']),
            launch_arguments={
                'robot_name': 'anymal_c',
                'config_name': 'c_series',
                'description_name': description_name,
                'target_command': target_command
            }.items()
        )
    ])
