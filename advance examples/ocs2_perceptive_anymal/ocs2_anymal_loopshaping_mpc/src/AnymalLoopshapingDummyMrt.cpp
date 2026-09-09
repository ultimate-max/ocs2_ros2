//
// Created by rgrandia on 13.02.20.
//
// dummy_mrt —— loopshaping 版本的可视化仿真。
//
// 观测状态是 48 维（系统 24 + 滤波器 24）。quadrupedLoopshapingDummyNode 负责
// 和 MPC 交换增广状态，再拆回 24 维画机器人。
// 频率仍来自 task.info 的 mpcDesiredFrequency / mrtDesiredFrequency。
//
// 注意：loopshaping 的 mpc.launch.py 只拉 gait + target，没有 motion_command_node。
//

#include <ocs2_mpc/MPC_Settings.h>
#include <ocs2_quadruped_loopshaping_interface/QuadrupedLoopshapingDummyNode.h>

#include "ocs2_anymal_loopshaping_mpc/AnymalLoopshapingInterface.h"
#include "rclcpp/rclcpp.hpp"

int main(int argc, char* argv[]) {
  std::vector<std::string> programArgs =
      rclcpp::remove_ros_arguments(argc, argv);

  if (programArgs.size() < 3) {
    throw std::runtime_error(
        "No robot name and config folder specified. Aborting.");
  }
  const std::string urdfPath(programArgs[1]);
  const std::string configName(programArgs[2]);

  // Initialize ros node
  rclcpp::init(argc, argv);
  rclcpp::Node::SharedPtr node =
      rclcpp::Node::make_shared("anymal_loopshaping_mrt");

  std::string urdfString = anymal::getUrdfString(urdfPath);

  auto anymalInterface = anymal::getAnymalLoopshapingInterface(
      urdfString, anymal::getConfigFolderLoopshaping(configName));
  const auto mpcSettings =
      ocs2::mpc::loadSettings(anymal::getTaskFilePathLoopshaping(configName));
  quadrupedLoopshapingDummyNode(node, *anymalInterface,
                                mpcSettings.mrtDesiredFrequency_,
                                mpcSettings.mpcDesiredFrequency_);

  return 0;
}
