//
// Created by rgrandia on 13.02.20.
//
// mpc_node —— loopshaping MPC 求解进程。
//
// argv 与普通 MPC 相同：[1] URDF 路径  [2] 配置名（c_series）。
// 接口换成 getAnymalLoopshapingInterface，ROS 循环是 quadrupedLoopshapingMpcNode。
// algorithm 仍由 task.info 决定 DDP / SQP。
//
// 本进程不加载地形图。地形出现在 PerceptiveMpcDemo，或运行时由其它节点注入。
// 交互式演示用 mpc.launch.py（带 gait/target），过障用 perceptive_mpc_demo.launch.py。
//

#include <ocs2_ddp/DDP_Settings.h>
#include <ocs2_mpc/MPC_Settings.h>
#include <ocs2_quadruped_loopshaping_interface/QuadrupedLoopshapingMpc.h>
#include <ocs2_quadruped_loopshaping_interface/QuadrupedLoopshapingMpcNode.h>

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
      rclcpp::Node::make_shared("anymal_loopshaping_mpc");

  std::string urdfString = anymal::getUrdfString(urdfPath);

  auto anymalInterface = anymal::getAnymalLoopshapingInterface(
      urdfString, anymal::getConfigFolderLoopshaping(configName));
  const auto mpcSettings =
      ocs2::mpc::loadSettings(anymal::getTaskFilePathLoopshaping(configName));

  switch (anymalInterface->modelSettings().algorithm_) {
    case switched_model::Algorithm::DDP: {
      const auto ddpSettings = ocs2::ddp::loadSettings(
          anymal::getTaskFilePathLoopshaping(configName));
      auto mpcPtr = getDdpMpc(*anymalInterface, mpcSettings, ddpSettings);
      quadrupedLoopshapingMpcNode(node, *anymalInterface, std::move(mpcPtr));
      break;
    }
    case switched_model::Algorithm::SQP: {
      const auto sqpSettings = ocs2::sqp::loadSettings(
          anymal::getConfigFolderLoopshaping(configName) +
          "/multiple_shooting.info");
      auto mpcPtr = getSqpMpc(*anymalInterface, mpcSettings, sqpSettings);
      quadrupedLoopshapingMpcNode(node, *anymalInterface, std::move(mpcPtr));
      break;
    }
  }

  return 0;
}
