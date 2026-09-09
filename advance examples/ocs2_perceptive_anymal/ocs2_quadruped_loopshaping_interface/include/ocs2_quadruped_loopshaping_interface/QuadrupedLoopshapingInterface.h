//
// Created by rgrandia on 17.02.20.
//
// 在 QuadrupedInterface 外包一层 OCS2 loopshaping。
//
// 含义：给系统输入（接触力 + 关节速度）串线性滤波器，让求解器优化
// 「整形后」的输入，从而抑制高频力抖。机器人真实状态仍是 24 维；
// 求解器状态 = 24 维系统状态 + 24 维滤波器状态，见 LoopshapingDimensions.h。
//
// 本类继承 ocs2::LoopshapingRobotInterface：
//   - 内部仍持有原来的 QuadrupedInterface（点足 OCP）
//   - OCP / Initializer / ReferenceManager 被包成增广版本
//
// 构造时还会：
//   1. 用四足站立重力补偿力求滤波器平衡点，拼出 48 维 initialState_
//   2. 按增广动力学建 TimeTriggeredRollout
//   3. 用 LoopshapingSynchronizedModule 包一层原来的同步模块
//
// ANYmal 入口是 ocs2_anymal_loopshaping_mpc::getAnymalLoopshapingInterface()：
// 先 getAnymalInterface，再 load loopshaping.info，把名义代价 dfduu
// 填进滤波器代价矩阵，然后交给本类。
//

#pragma once

// Loopshaping
#include <ocs2_core/loopshaping/Loopshaping.h>
#include <ocs2_robotic_tools/common/LoopshapingRobotInterface.h>

#include <ocs2_quadruped_interface/QuadrupedInterface.h>

#include <ocs2_oc/rollout/TimeTriggeredRollout.h>
#include <ocs2_oc/synchronized_module/LoopshapingSynchronizedModule.h>

#include "ocs2_quadruped_loopshaping_interface/LoopshapingDimensions.h"

namespace switched_model_loopshaping {

class QuadrupedLoopshapingInterface : public ocs2::LoopshapingRobotInterface {
 public:
  using com_model_t = switched_model::ComModelBase<scalar_t>;
  using kinematic_model_t = switched_model::KinematicsModelBase<scalar_t>;

  using ad_com_model_t = switched_model::ComModelBase<ad_scalar_t>;
  using ad_kinematic_model_t = switched_model::KinematicsModelBase<ad_scalar_t>;

  /**
   * @param quadrupedPtr 已装配好的四足 interface（所有权转移）
   * @param loopshapingDefinition 滤波器定义（ANYmal 从 loopshaping.info 读）
   */
  QuadrupedLoopshapingInterface(std::unique_ptr<switched_model::QuadrupedInterface> quadrupedPtr,
                                std::shared_ptr<ocs2::LoopshapingDefinition> loopshapingDefinition);

  ~QuadrupedLoopshapingInterface() override = default;

  /** 底层未增广的四足 interface。 */
  const switched_model::QuadrupedInterface& getQuadrupedInterface() const { return this->get<switched_model::QuadrupedInterface>(); }

  std::shared_ptr<ocs2::LoopshapingSynchronizedModule> getLoopshapingSynchronizedModule() const { return loopshapingSynchronizedModule_; };

  /** Gets kinematic model */
  const kinematic_model_t& getKinematicModel() const { return getQuadrupedInterface().getKinematicModel(); }

  /** Gets center of mass model */
  const com_model_t& getComModel() const { return getQuadrupedInterface().getComModel(); }

  /** Gets the loaded initial state（48 维：系统状态 + 滤波器平衡状态） */
  const vector_t& getInitialState() const { return initialState_; }

  /** Access to model settings */
  const switched_model::ModelSettings& modelSettings() const { return getQuadrupedInterface().modelSettings(); };

  /** Access to model names */
  const std::vector<std::string>& getJointNames() const { return getQuadrupedInterface().getJointNames(); };
  const std::string& getBaseName() const { return getQuadrupedInterface().getBaseName(); };

  /** Gets the rollout class（在增广动力学上积分） */
  const ocs2::RolloutBase& getRollout() const { return *timeTriggeredRolloutPtr_; }

 private:
  std::unique_ptr<ocs2::RolloutBase> timeTriggeredRolloutPtr_;
  std::shared_ptr<ocs2::LoopshapingSynchronizedModule> loopshapingSynchronizedModule_;

  vector_t initialState_;
};

}  // namespace switched_model_loopshaping
