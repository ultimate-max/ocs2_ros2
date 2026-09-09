//
// Created by rgrandia on 06.07.21.
//
// 对应非 loopshaping 的 QuadrupedMpc：用增广 interface 构造 DDP / SQP。
//
// 同步模块只挂 LoopshapingSynchronizedModule（内部再转给原来的模块）。
// 不启动 ROS；ROS 节点见 QuadrupedLoopshapingMpcNode。
//

#pragma once

#include <ocs2_ddp/DDP_Settings.h>
#include <ocs2_mpc/MPC_BASE.h>
#include <ocs2_mpc/MPC_Settings.h>
#include <ocs2_sqp/SqpSettings.h>

#include "ocs2_quadruped_loopshaping_interface/QuadrupedLoopshapingInterface.h"

namespace switched_model_loopshaping {

/** Constructs an DDP MPC object */
std::unique_ptr<ocs2::MPC_BASE> getDdpMpc(const QuadrupedLoopshapingInterface& quadrupedInterface, const ocs2::mpc::Settings& mpcSettings,
                                          const ocs2::ddp::Settings& ddpSettings);

/** Constructs an SQP MPC object */
std::unique_ptr<ocs2::MPC_BASE> getSqpMpc(const QuadrupedLoopshapingInterface& quadrupedInterface, const ocs2::mpc::Settings& mpcSettings,
                                          const ocs2::sqp::Settings& sqpSettings);

}  // namespace switched_model_loopshaping
