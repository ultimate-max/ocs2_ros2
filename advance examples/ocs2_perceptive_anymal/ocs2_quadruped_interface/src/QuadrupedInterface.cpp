/*
 * QuadrupedInterface 实现：构造共享对象 + OCP 零件工厂 + 读 task.info。
 *
 * 构造时会 clone 运动学/质心模型，并建好：
 *   GaitSchedule(0, defaultGait)
 *   SwingTrajectoryPlanner
 *   PlanarTerrainModel(terrainPlane)   ← 默认一块平面，感知栈稍后可被 TerrainReceiver 换掉
 *   SwitchedModelModeScheduleManager
 *   DynamicsParametersSynchronizedModule
 *
 * create*() 只 new 对象，不往 problemPtr_ 里 add；装配在 PointfootInterface。
 */

#include "ocs2_quadruped_interface/QuadrupedInterface.h"

#include <ocs2_core/misc/Display.h>
#include <ocs2_core/misc/LoadData.h>
#include <ocs2_core/soft_constraint/StateInputSoftBoxConstraint.h>
#include <ocs2_switched_model_interface/constraint/EndEffectorVelocityConstraint.h>
#include <ocs2_switched_model_interface/constraint/FootNormalConstraint.h>
#include <ocs2_switched_model_interface/constraint/FrictionConeConstraint.h>
#include <ocs2_switched_model_interface/constraint/ZeroForceConstraint.h>
#include <ocs2_switched_model_interface/core/SwitchedModelPrecomputation.h>
#include <ocs2_switched_model_interface/cost/CollisionAvoidanceCost.h>
#include <ocs2_switched_model_interface/cost/FootPlacementCost.h>
#include <ocs2_switched_model_interface/cost/FrictionConeCost.h>
#include <ocs2_switched_model_interface/cost/MotionTrackingCost.h>
#include <ocs2_switched_model_interface/cost/MotionTrackingTerminalCost.h>
#include <ocs2_switched_model_interface/cost/TorqueLimitsSoftConstraint.h>
#include <ocs2_switched_model_interface/dynamics/ComKinoSystemDynamicsAd.h>
#include <ocs2_switched_model_interface/foot_planner/SwingTrajectoryPlanner.h>
#include <ocs2_switched_model_interface/initialization/ComKinoInitializer.h>
#include <ocs2_switched_model_interface/logic/ModeSequenceTemplate.h>
#include <ocs2_switched_model_interface/terrain/PlanarTerrainModel.h>

namespace switched_model {

QuadrupedInterface::QuadrupedInterface(const kinematic_model_t& kinematicModel, const ad_kinematic_model_t& adKinematicModel,
                                       const com_model_t& comModel, const ad_com_model_t& adComModel,
                                       const InverseKinematicsModelBase* inverseKinematics, Settings settings,
                                       std::vector<std::string> jointNames, std::string baseName)
    : settings_(std::move(settings)),
      jointNames_(std::move(jointNames)),
      baseName_(std::move(baseName)),
      inverseKinematicModelPtr_(nullptr),
      kinematicModelPtr_(kinematicModel.clone()),
      adKinematicModelPtr_(adKinematicModel.clone()),
      comModelPtr_(comModel.clone()),
      adComModelPtr_(adComModel.clone()),
      problemPtr_(new ocs2::OptimalControlProblem) {
  if (inverseKinematics != nullptr) {
    inverseKinematicModelPtr_.reset(inverseKinematics->clone());
  }

  // 从 t=0 开始按默认步态周期循环，直到 GaitReceiver 换表。
  std::unique_ptr<GaitSchedule> gaitSchedule(new GaitSchedule(0.0, settings_.defaultGait_));

  std::unique_ptr<SwingTrajectoryPlanner> swingTrajectoryPlanner(
      new SwingTrajectoryPlanner(settings_.swingTrajectoryPlannerSettings_, getKinematicModel(), getInverseKinematicModelPtr()));

  std::unique_ptr<TerrainModel> terrainModel(new PlanarTerrainModel(std::move(settings_.terrainPlane_)));

  // 步态表 + 摆动规划 + 地形，同时充当 ReferenceManager。
  // Mode schedule manager
  modeScheduleManagerPtr_ = std::make_shared<SwitchedModelModeScheduleManager>(std::move(gaitSchedule), std::move(swingTrajectoryPlanner),
                                                                               std::move(terrainModel));
  // Dynamics parameter module
  dynamicsParametersSynchronizedModulePtr_ = std::make_shared<DynamicsParametersSynchronizedModule>();
  appendToSynchronizedModules(dynamicsParametersSynchronizedModulePtr_);
}

std::unique_ptr<ocs2::PreComputation> QuadrupedInterface::createPrecomputation() const {
  return std::unique_ptr<ocs2::PreComputation>(
      new SwitchedModelPreComputation(getSwitchedModelModeScheduleManagerPtr()->getSwingTrajectoryPlanner(), getKinematicModel(),
                                      getKinematicModelAd(), getComModel(), getComModelAd(), modelSettings()));
}

std::unique_ptr<ocs2::StateInputCost> QuadrupedInterface::createMotionTrackingCost() const {
  return std::unique_ptr<ocs2::StateInputCost>(new MotionTrackingCost(costSettings(), getKinematicModelAd(), modelSettings()));
}

std::unique_ptr<ocs2::StateCost> QuadrupedInterface::createMotionTrackingTerminalCost(matrix_t Q) const {
  return std::unique_ptr<ocs2::StateCost>(new MotionTrackingTerminalCost(std::move(Q)));
}

std::unique_ptr<ocs2::StateCost> QuadrupedInterface::createFootPlacementCost() const {
  return std::unique_ptr<ocs2::StateCost>(
      new FootPlacementCost(ocs2::RelaxedBarrierPenalty::Config(modelSettings().muFootPlacement_, modelSettings().deltaFootPlacement_)));
}

std::unique_ptr<ocs2::StateCost> QuadrupedInterface::createCollisionAvoidanceCost() const {
  return std::unique_ptr<ocs2::StateCost>(
      new CollisionAvoidanceCost(ocs2::RelaxedBarrierPenalty::Config(modelSettings().muSdf_, modelSettings().deltaSdf_)));
}

std::unique_ptr<ocs2::StateInputCost> QuadrupedInterface::createJointLimitsSoftConstraint() const {
  // 关节位置在状态里：跳过 12 维机身（位姿+速度）后的 12 个 q。
  // Joint position constraints
  std::vector<ocs2::StateInputSoftBoxConstraint::BoxConstraint> stateConstraints;
  stateConstraints.reserve(JOINT_COORDINATE_SIZE);
  for (int j = 0; j < JOINT_COORDINATE_SIZE; ++j) {
    ocs2::StateInputSoftBoxConstraint::BoxConstraint jointPositionConstraint;
    jointPositionConstraint.index = 2 * BASE_COORDINATE_SIZE + j;
    jointPositionConstraint.penaltyPtr.reset(
        new ocs2::RelaxedBarrierPenalty({modelSettings().muJointsPosition_, modelSettings().deltaJointsPosition_}));
    jointPositionConstraint.lowerBound = modelSettings().lowerJointLimits_[j];
    jointPositionConstraint.upperBound = modelSettings().upperJointLimits_[j];
    stateConstraints.push_back(std::move(jointPositionConstraint));
  }

  // 关节速度在输入里：跳过 12 维接触力后的 12 个 q̇。
  // Joint velocity constraints
  std::vector<ocs2::StateInputSoftBoxConstraint::BoxConstraint> inputConstraints;
  inputConstraints.reserve(JOINT_COORDINATE_SIZE);
  for (int j = 0; j < JOINT_COORDINATE_SIZE; ++j) {
    ocs2::StateInputSoftBoxConstraint::BoxConstraint jointVelocityConstraint;
    jointVelocityConstraint.index = 3 * NUM_CONTACT_POINTS + j;
    jointVelocityConstraint.penaltyPtr.reset(
        new ocs2::RelaxedBarrierPenalty({modelSettings().muJointsVelocity_, modelSettings().deltaJointsVelocity_}));
    jointVelocityConstraint.lowerBound = -modelSettings().jointVelocityLimits[j];
    jointVelocityConstraint.upperBound = modelSettings().jointVelocityLimits[j];
    inputConstraints.push_back(std::move(jointVelocityConstraint));
  }

  std::unique_ptr<ocs2::StateInputSoftBoxConstraint> jointLimitSoftConstraintPtr(
      new ocs2::StateInputSoftBoxConstraint(std::move(stateConstraints), std::move(inputConstraints)));
  jointLimitSoftConstraintPtr->initializeOffset(0.0, getInitialState(), input_vector_t::Zero());
  return jointLimitSoftConstraintPtr;
}

std::unique_ptr<ocs2::StateInputCost> QuadrupedInterface::createTorqueLimitsSoftConstraint(const joint_coordinate_t& nominalTorques) const {
  return std::unique_ptr<ocs2::StateInputCost>(new TorqueLimitsSoftConstraint(
      modelSettings().jointTorqueLimits, {modelSettings().muJointsTorque_, modelSettings().deltaJointsTorque_}, nominalTorques));
}

std::unique_ptr<ocs2::SystemDynamicsBase> QuadrupedInterface::createDynamics() const {
  return std::unique_ptr<ocs2::SystemDynamicsBase>(
      new ComKinoSystemDynamicsAd(getKinematicModelAd(), getComModelAd(), *getDynamicsParametersSynchronizedModulePtr(), modelSettings()));
}

std::unique_ptr<ocs2::StateInputConstraint> QuadrupedInterface::createZeroForceConstraint(size_t leg) const {
  return std::unique_ptr<ocs2::StateInputConstraint>(new ZeroForceConstraint(leg, *getSwitchedModelModeScheduleManagerPtr()));
}

std::unique_ptr<ocs2::StateInputConstraint> QuadrupedInterface::createFootNormalConstraint(size_t leg) const {
  return std::unique_ptr<ocs2::StateInputConstraint>(new FootNormalConstraint(leg, settings_.swingTrajectoryPlannerSettings_.errorGain));
}

std::unique_ptr<ocs2::StateInputConstraint> QuadrupedInterface::createEndEffectorVelocityConstraint(size_t leg) const {
  return std::unique_ptr<ocs2::StateInputConstraint>(new EndEffectorVelocityConstraint(leg, *getSwitchedModelModeScheduleManagerPtr()));
}

std::unique_ptr<ocs2::StateInputCost> QuadrupedInterface::createFrictionConeCost() const {
  friction_cone::Config frictionConfig(modelSettings().frictionCoefficient_, modelSettings().coneRegularization_,
                                       modelSettings().gripperForce_);
  std::unique_ptr<ocs2::PenaltyBase> penalty(
      new ocs2::RelaxedBarrierPenalty({modelSettings().muFrictionCone_, modelSettings().deltaFrictionCone_}));
  return std::unique_ptr<ocs2::StateInputCost>(
      new FrictionConeCost(std::move(frictionConfig), *getSwitchedModelModeScheduleManagerPtr(), std::move(penalty)));
}

QuadrupedInterface::Settings loadQuadrupedSettings(const std::string& pathToConfigFile) {
  QuadrupedInterface::Settings settings;
  settings.rolloutSettings_ = ocs2::rollout::loadSettings(pathToConfigFile, "rollout");
  settings.modelSettings_ = loadModelSettings(pathToConfigFile);
  settings.trackingWeights_ = loadWeightsFromFile(pathToConfigFile, "tracking_cost_weights");

  // 24 维初始状态，字段名 initialRobotState。
  // initial state of the switched system
  ocs2::loadData::loadEigenMatrix(pathToConfigFile, "initialRobotState", settings.initialState_);

  // Gait Schedule：task.info 里的 defaultModeSequenceTemplate 转成周期 Gait。
  const auto defaultModeSequenceTemplate = loadModeSequenceTemplate(pathToConfigFile, "defaultModeSequenceTemplate", false);
  settings.defaultGait_ = toGait(defaultModeSequenceTemplate);

  // Swing trajectory planner
  settings.swingTrajectoryPlannerSettings_ = loadSwingTrajectorySettings(pathToConfigFile);

  // Terrain：默认一块平面，感知运行时可由 TerrainReceiver 整表替换。
  settings.terrainPlane_ = loadTerrainPlane(pathToConfigFile, true);

  return settings;
}

}  // namespace switched_model
