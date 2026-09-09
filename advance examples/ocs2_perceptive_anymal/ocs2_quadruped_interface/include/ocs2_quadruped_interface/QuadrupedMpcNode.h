//
// Created by rgrandia on 17.02.20.
//
// ROS MPC 节点：把已经构造好的 MPC 求解器接到话题上。
//
// 调用方（ocs2_anymal_mpc 的 AnymalMpcNode）负责：
//   1. getAnymalInterface(...)
//   2. getDdpMpc / getSqpMpc
//   3. 再把 mpcPtr 交给本函数
//
// 本函数会额外挂上：步态接收、地形接收、局部地形可视化、摆动规划可视化，
// 以及 RosReferenceManager（订阅目标轨迹）。最后 MPC_ROS_Interface
// 订阅 observation、发布策略。
//
// 话题前缀在实现里写死为 robotName = "anymal"。
//

#pragma once

#include "rclcpp/rclcpp.hpp"

#include <ocs2_mpc/MPC_BASE.h>

#include "QuadrupedInterface.h"

namespace switched_model {

/** 阻塞运行：挂同步模块后启动 MPC_ROS_Interface。 */
void quadrupedMpcNode(const rclcpp::Node::SharedPtr &node, const QuadrupedInterface& quadrupedInterface, std::unique_ptr<ocs2::MPC_BASE> mpcPtr);
}
