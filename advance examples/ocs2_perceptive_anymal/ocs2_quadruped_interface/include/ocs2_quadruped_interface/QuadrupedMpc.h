//
// Created by rgrandia on 06.07.21.
//
// 从 QuadrupedInterface 构造 MPC 求解器，不启动 ROS。
//
//   getDdpMpc  → GaussNewtonDDP_MPC（需要 rollout）
//   getSqpMpc  → SqpMpc
//
// 两者都会把 ReferenceManager 和 SolverSynchronizedModule 接到求解器上。
// 真正订阅 observation、发布策略的是 QuadrupedMpcNode。
// 算法选择在 ANYmal 的可执行文件里按 modelSettings.algorithm_ 分支。
//

#pragma once

#include <ocs2_ddp/DDP_Settings.h>
#include <ocs2_mpc/MPC_BASE.h>
#include <ocs2_mpc/MPC_Settings.h>
#include <ocs2_sqp/SqpSettings.h>

#include "ocs2_quadruped_interface/QuadrupedInterface.h"

namespace switched_model {

/** Constructs an DDP MPC object */
std::unique_ptr<ocs2::MPC_BASE> getDdpMpc(const QuadrupedInterface& quadrupedInterface, const ocs2::mpc::Settings& mpcSettings,
                                          const ocs2::ddp::Settings& ddpSettings);

/** Constructs an SQP MPC object */
std::unique_ptr<ocs2::MPC_BASE> getSqpMpc(const QuadrupedInterface& quadrupedInterface, const ocs2::mpc::Settings& mpcSettings,
                                          const ocs2::sqp::Settings& sqpSettings);

}  // namespace switched_model
