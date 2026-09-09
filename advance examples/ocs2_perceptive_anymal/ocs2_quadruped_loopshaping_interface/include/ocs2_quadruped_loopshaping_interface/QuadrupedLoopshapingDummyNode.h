//
// Created by rgrandia on 17.02.20.
//
// 对应 QuadrupedDummyNode 的 loopshaping 版 dummy MRT。
//
// 差别：
//   - 始终用增广 rollout 积分
//   - 观察是 48 维；Visualizer / Logger 只懂 24 维系统状态，
//     所以用 LoopshapingDummyObserver 先拆开再转发给它们
//   - 初始 observation.state 是增广状态；初始 TargetTrajectories
//     用的是底层四足的 24 维初始状态
//
// 不接真实硬件。日志写 /tmp/ocs2/QuadrupedLoopshapingDummyNodeLog.txt。
//

#pragma once

#include "rclcpp/rclcpp.hpp"

#include "QuadrupedLoopshapingInterface.h"

namespace switched_model_loopshaping {

/**
 * 阻塞运行增广 dummy MRT。始终使用 interface 的增广 rollout。
 * @param mrtDesiredFrequency dummy 循环频率
 * @param mpcDesiredFrequency 向 MPC 请求策略的频率
 */
void quadrupedLoopshapingDummyNode(const rclcpp::Node::SharedPtr &node, const QuadrupedLoopshapingInterface& quadrupedInterface,
                                   double mrtDesiredFrequency, double mpcDesiredFrequency);

}  // namespace switched_model_loopshaping
