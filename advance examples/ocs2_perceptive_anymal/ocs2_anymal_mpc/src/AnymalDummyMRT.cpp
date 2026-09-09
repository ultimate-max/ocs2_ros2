/*
 * AnymalDummyMRT.cpp
 *
 *  Created on: Apr 10, 2018
 *      Author: farbod
 *
 * dummy_mrt —— 没有真机器人时的可视化仿真。
 *
 * 和 mpc_node 读同一份 URDF / 配置。quadrupedDummyNode 会：
 *   订阅 MPC 策略，用 rollout 把状态往前积分，再把关节 / 足端画到 RViz。
 *
 * 频率来自 task.info 的 mpc{}：
 *   mpcDesiredFrequency  MPC 期望 Hz（演示里 20）
 *   mrtDesiredFrequency  dummy 前向积分 Hz（演示里 400）
 *
 * 本节点不求解最优控制。键盘命令由 gait / target / motion 三个节点发过来。
 */

#include <ocs2_mpc/MPC_Settings.h>
#include <ocs2_quadruped_interface/QuadrupedDummyNode.h>

#include "ocs2_anymal_mpc/AnymalInterface.h"
#include "rclcpp/rclcpp.hpp"

int main(int argc, char* argv[])
{
    std::vector<std::string> programArgs =
        rclcpp::remove_ros_arguments(argc, argv);

    if (programArgs.size() < 3)
    {
        throw std::runtime_error(
            "No robot name and config folder specified. Aborting.");
    }
    const std::string urdfPath(programArgs[1]);
    const std::string configName(programArgs[2]);

    // Initialize ros node
    rclcpp::init(argc, argv);
    rclcpp::Node::SharedPtr node = rclcpp::Node::make_shared("anymal_mrt");
    std::string urdfString = anymal::getUrdfString(urdfPath);

    auto anymalInterface = anymal::getAnymalInterface(
        urdfString, anymal::getConfigFolder(configName));
    const auto mpcSettings =
        ocs2::mpc::loadSettings(anymal::getTaskFilePath(configName));
    quadrupedDummyNode(node, *anymalInterface, &anymalInterface->getRollout(),
                       mpcSettings.mrtDesiredFrequency_,
                       mpcSettings.mpcDesiredFrequency_);

    return 0;
}
