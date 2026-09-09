//
// Created by rgrandia on 17.02.20.
//
// 对应 QuadrupedMpcNode：同样挂步态/地形/摆动可视化，但模块加到
// LoopshapingSynchronizedModule 上，求解器看到的是增广系统。
//
// 由 ocs2_anymal_loopshaping_mpc 的可执行文件调用。
// robotName 同样写死 "anymal"。
//

#pragma once

#include "rclcpp/rclcpp.hpp"

#include <ocs2_mpc/MPC_BASE.h>

#include "QuadrupedLoopshapingInterface.h"

namespace switched_model_loopshaping {

/** 阻塞运行增广系统上的 MPC ROS 节点。 */
void quadrupedLoopshapingMpcNode(const rclcpp::Node::SharedPtr &node, const QuadrupedLoopshapingInterface& quadrupedInterface,
                                 std::unique_ptr<ocs2::MPC_BASE> mpcPtr);

}  // namespace switched_model_loopshaping
