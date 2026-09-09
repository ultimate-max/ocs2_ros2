# RViz 可视化入口。
#
# 被 ocs2_anymal_mpc 和 ocs2_anymal_loopshaping_mpc 的 mpc.launch.py include。
# 只启动 rviz2，加载本包 share/config/config.rviz。
# 机器人模型、joint_states、TF 由其它节点（dummy / models launch）提供。
#
# description_name 声明了但当前未使用。

import os
import sys

import launch
import launch_ros.actions
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    rviz_config_file = get_package_share_directory('ocs2_quadruped_interface') + "/config/config.rviz"
    ld = launch.LaunchDescription([
        launch.actions.DeclareLaunchArgument(
            name='description_name',
            default_value=''
        ),
        launch_ros.actions.Node(
            package='rviz2',
            executable='rviz2',
            name='rviz_ocs2',
            output='screen',
            arguments=["-d", rviz_config_file]
        )
    ])
    return ld


if __name__ == '__main__':
    generate_launch_description()
