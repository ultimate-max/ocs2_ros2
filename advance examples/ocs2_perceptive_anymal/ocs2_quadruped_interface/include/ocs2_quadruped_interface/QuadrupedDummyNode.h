//
// Created by rgrandia on 17.02.20.
//
// Dummy MRT（Model Reference Tracking）节点：不接真实硬件。
//
// 流程：
//   1. MRT_ROS_Interface 收 MPC 策略
//   2. 若给了 rolloutPtr，用动力学积分得到下一时刻状态；否则只跟踪策略
//   3. DummyObserver（可视化 + Logger）按观察更新 RViz / 写日志
//   4. 以 STANCE、初始状态、零输入启动 MRT_ROS_Dummy_Loop
//
// 由 ocs2_anymal_mpc 的 AnymalDummyMRT 调用。话题前缀写死 anymal。
//

#pragma once

#include "rclcpp/rclcpp.hpp"

#include "QuadrupedInterface.h"

namespace switched_model {

/**
 * 阻塞运行 dummy MRT 循环。
 * @param rolloutPtr 非空则用该动力学积分；可以为 nullptr
 * @param mrtDesiredFrequency dummy 循环频率
 * @param mpcDesiredFrequency 向 MPC 请求策略的频率
 */
void quadrupedDummyNode(const rclcpp::Node::SharedPtr &node, const QuadrupedInterface& quadrupedInterface, const ocs2::RolloutBase* rolloutPtr,
                        double mrtDesiredFrequency, double mpcDesiredFrequency);
}
