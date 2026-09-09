/*
 * target_command_node —— 交互式机身位姿目标入口。
 *
 * 用法：
 *   ros2 run ocs2_anymal_commands target_command_node /path/to/task.info
 * launch 里 argv[1] 就是 target_command 参数指向的 task.info。
 *
 * 终端输入 6 个数（空格分隔）：
 *   dx  dy  dz  roll_deg  pitch_deg  dyaw_deg
 * 限幅见下面的 relativeBaseLimit。
 *
 * 真正的“命令 → 轨迹”在 PoseCommandToCostDesiredRos；本文件只负责
 * 建节点、接到 OCS2 通用键盘发布器 TargetTrajectoriesKeyboardPublisher。
 * 后者会订阅 MPC observation，收到后再调用我们提供的转换函数。
 */

#include <ocs2_core/Types.h>
#include <ocs2_core/misc/LoadData.h>
#include <ocs2_ros_interfaces/command/TargetTrajectoriesKeyboardPublisher.h>

#include <string>

#include "ocs2_anymal_commands/PoseCommandToCostDesiredRos.h"

int main(int argc, char* argv[]) {
  const std::string robotName = "anymal";

  const std::string filename = [&] {
    std::vector<std::string> programArgs =
        rclcpp::remove_ros_arguments(argc, argv);

    if (programArgs.size() <= 1) {
      throw std::runtime_error("No task file specified. Aborting.");
    }
    return programArgs[1];
  }();

  // ros node handle
  rclcpp::init(argc, argv);
  rclcpp::Node::SharedPtr node =
      rclcpp::Node::make_shared(robotName + "_mpc_pose_command_node");

  // 回调在拿到当前 observation 后生成两点参考：当前状态 → 期望机身位姿。
  switched_model::PoseCommandToCostDesiredRos targetPoseCommand(node, filename);
  auto commandLineToTargetTrajectoriesFun =
      [&](const ocs2::vector_t& commandLineTarget,
          const ocs2::SystemObservation& observation) {
        return targetPoseCommand.commandLineToTargetTrajectories(
            commandLineTarget, observation);
      };

  // 键盘输入限幅：[m, m, m, deg, deg, deg]
  // 平移和 yaw 相对当前机身；roll/pitch 是绝对世界姿态。
  const ocs2::scalar_array_t relativeBaseLimit{10.0, 10.0, 0.2,
                                               45.0, 45.0, 360.0};
  ocs2::TargetTrajectoriesKeyboardPublisher targetTrajectoriesKeyboardPublisher(
      node, robotName, relativeBaseLimit, commandLineToTargetTrajectoriesFun);

  const std::string commandMsg =
      "Enter XYZ displacement and RollPitchYaw for the robot, separated by "
      "spaces";
  targetTrajectoriesKeyboardPublisher.publishKeyboardCommand(commandMsg);

  // Successful exit
  return 0;
}
