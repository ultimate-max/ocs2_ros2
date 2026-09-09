"""
anymal_c.launch.py —— loopshaping MPC 交互演示入口。

配置仍用本包 c_series；targetCommand.info 复用 ocs2_anymal_mpc 那一份。
过障请改用 perceptive_mpc_demo.launch.py。
"""

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import ThisLaunchFileDir
from ament_index_python.packages import get_package_share_directory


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
