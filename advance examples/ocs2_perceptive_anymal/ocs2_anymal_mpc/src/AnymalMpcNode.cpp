/*
 * AnymalMpcNode.cpp
 *
 *  Created on: Apr 15, 2018
 *      Author: farbod
 *
 * mpc_node —— 普通（无 loopshaping）MPC 求解进程。
 *
 * argv（去掉 ROS 参数后）：
 *   [1] URDF 文件路径    launch 里叫 description_name
 *   [2] 配置名           例如 c_series，对应 config/<name>/
 *
 * 按 task.info 的 model_settings.algorithm 选求解器：
 *   DDP → getDdpMpc，设置在同一份 task.info 的 ddp{} 段
 *   SQP → getSqpMpc，设置在 multiple_shooting.info
 *
 * 真正进 ROS 循环的是 quadrupedMpcNode：订阅观测，发布策略。
 * 本进程不仿真机器人；可视化 / 前向积分在 dummy_mrt。
 */

#include <ocs2_ddp/DDP_Settings.h>
#include <ocs2_mpc/MPC_Settings.h>
#include <ocs2_quadruped_interface/QuadrupedMpc.h>
#include <ocs2_quadruped_interface/QuadrupedMpcNode.h>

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
    rclcpp::Node::SharedPtr node = rclcpp::Node::make_shared("anymal_mpc");

    std::string urdfString = anymal::getUrdfString(urdfPath);
    auto anymalInterface = anymal::getAnymalInterface(
        urdfString, anymal::getConfigFolder(configName));
    const auto mpcSettings =
        ocs2::mpc::loadSettings(anymal::getTaskFilePath(configName));

    switch (anymalInterface->modelSettings().algorithm_)
    {
    case switched_model::Algorithm::DDP:
        {
            const auto ddpSettings =
                ocs2::ddp::loadSettings(anymal::getTaskFilePath(configName));
            auto mpcPtr = getDdpMpc(*anymalInterface, mpcSettings, ddpSettings);
            quadrupedMpcNode(node, *anymalInterface, std::move(mpcPtr));
            break;
        }
    case switched_model::Algorithm::SQP:
        {
            const auto sqpSettings = ocs2::sqp::loadSettings(
                anymal::getConfigFolder(configName) + "/multiple_shooting.info");
            auto mpcPtr = getSqpMpc(*anymalInterface, mpcSettings, sqpSettings);
            quadrupedMpcNode(node, *anymalInterface, std::move(mpcPtr));
            break;
        }
    }

    return 0;
}
