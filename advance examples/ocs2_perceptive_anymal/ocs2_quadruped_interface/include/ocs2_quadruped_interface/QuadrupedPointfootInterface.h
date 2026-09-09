//
// Created by rgrandia on 19.03.20.
//
// 点足四足的具体 OCP 装配。
//
// 基类 QuadrupedInterface 只提供零件工厂；本类在构造函数里把它们装进
// OptimalControlProblem：
//   动力学   ComKinoSystemDynamicsAd
//   代价     运动跟踪、落足、碰撞回避、关节限位、力矩限位、摩擦锥
//   每腿约束 零力（摆动）、足端法向/摆动轨迹、足端速度
//   终端代价 名义站立处连续时间 LQR 的 valueFunction × 10
//
// 另外准备：
//   ComKinoInitializer     求解器冷启动
//   TimeTriggeredRollout   按时间积分动力学（DDP / dummy 用）
//   nominalCostApproximation_  名义 (x,u) 处的二次代价，给 loopshaping 用
//
// 接触力按点足模型处理：每腿一个 3 维力，没有足端力矩。
//

#pragma once

#include <ocs2_oc/rollout/TimeTriggeredRollout.h>

#include <ocs2_switched_model_interface/initialization/ComKinoInitializer.h>

#include "ocs2_quadruped_interface/QuadrupedInterface.h"

namespace switched_model {

class QuadrupedPointfootInterface : public QuadrupedInterface {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  using QuadrupedInterface::synchronized_module_ptr_array_t;

  QuadrupedPointfootInterface(const kinematic_model_t& kinematicModel, const ad_kinematic_model_t& adKinematicModel,
                              const com_model_t& comModel, const ad_com_model_t& adComModel,
                              const InverseKinematicsModelBase* inverseKinematics, Settings settings, std::vector<std::string> jointNames,
                              std::string baseName);

  ~QuadrupedPointfootInterface() override = default;

  const ocs2::TimeTriggeredRollout& getRollout() const override { return *timeTriggeredRolloutPtr_; };

  const ComKinoInitializer& getInitializer() const override { return *initializerPtr_; }

  const ScalarFunctionQuadraticApproximation& nominalCostApproximation() const override { return nominalCostApproximation_; }

 private:
  std::unique_ptr<ComKinoInitializer> initializerPtr_;
  std::unique_ptr<ocs2::TimeTriggeredRollout> timeTriggeredRolloutPtr_;
  ScalarFunctionQuadraticApproximation nominalCostApproximation_;
};

}  // namespace switched_model
