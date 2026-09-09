/*
 * QuadrupedInterface.h
 *
 *  Created on: Feb 14, 2018
 *      Author: farbod
 *
 * OCS2 RobotInterface 的四足实现：把运动学、质心模型、OCP 零件工厂、
 * ModeScheduleManager、默认步态和初始状态收在一起。
 *
 * 本类不绑定具体机器人名字（ANYmal / 其它四足都行）。构造时由调用方注入：
 *   - 运动学 / 质心模型（普通标量 + CppAD 两套）
 *   - 可选解析 IK
 *   - Settings（从 task.info 读）
 *   - 关节名、机身根坐标系名
 * ANYmal 走 ocs2_anymal_mpc::getAnymalInterface()，里面 new 的是派生类
 * QuadrupedPointfootInterface（点足 OCP 装配）。
 *
 * 这里只做“持有”和“工厂”：构造函数建 ModeScheduleManager 等，
 * createDynamics / createMotionTrackingCost / createZeroForceConstraint …
 * 留给派生类往 OptimalControlProblem 里填。problemPtr_ 在基类里 new 出来，
 * 但是空的，点足装配见 QuadrupedPointfootInterface。
 *
 * 状态 / 输入约定（与 ocs2_switched_model_interface 一致，各 24 维）：
 *
 *   state 24 = [eulerXYZ, p_world, ω_base, v_base, q_joint12]
 *   input 24 = [λ_base 4×3, q̇_joint12]
 *   腿序 LF, RF, LH, RH
 *
 * - eulerXYZ：机体系相对世界系的 XYZ 内旋
 * - ω_base / v_base / λ_base：都在机体系
 * - 每腿关节 HAA, HFE, KFE
 */

#pragma once

#include <ocs2_oc/rollout/RolloutBase.h>
#include <ocs2_oc/synchronized_module/SolverSynchronizedModule.h>

#include <ocs2_robotic_tools/common/RobotInterface.h>

#include <ocs2_switched_model_interface/core/ComModelBase.h>
#include <ocs2_switched_model_interface/core/InverseKinematicsModelBase.h>
#include <ocs2_switched_model_interface/core/KinematicsModelBase.h>
#include <ocs2_switched_model_interface/core/ModelSettings.h>
#include <ocs2_switched_model_interface/core/SwitchedModel.h>
#include <ocs2_switched_model_interface/cost/MotionTrackingCost.h>

#include <ocs2_switched_model_interface/logic/DynamicsParametersSynchronizedModule.h>
#include <ocs2_switched_model_interface/logic/SwitchedModelModeScheduleManager.h>

namespace switched_model {

/**
 * 四足 RobotInterface 基类。
 *
 * 对外给 MPC / dummy 用的主要是：
 *   getOptimalControlProblem()、getReferenceManagerPtr()、getRollout()、
 *   getSynchronizedModules()、getInitialState()
 * 运动学和质心模型也从这里取，可视化 / Logger 会用。
 */
class QuadrupedInterface : public ocs2::RobotInterface {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  using com_model_t = ComModelBase<scalar_t>;
  using kinematic_model_t = KinematicsModelBase<scalar_t>;

  using ad_com_model_t = ComModelBase<ad_scalar_t>;
  using ad_kinematic_model_t = KinematicsModelBase<ad_scalar_t>;

  using synchronized_module_t = ocs2::SolverSynchronizedModule;
  using synchronized_module_ptr_array_t = std::vector<std::shared_ptr<synchronized_module_t>>;

  /**
   * 从 task.info 读进来的通用设置。
   * loadQuadrupedSettings() 负责填充；构造函数会用 defaultGait_ 和
   * terrainPlane_ 去建 GaitSchedule / 默认平面地形。
   */
  struct Settings {
    ocs2::rollout::Settings rolloutSettings_;
    ModelSettings modelSettings_;
    MotionTrackingCost::Weights trackingWeights_;
    SwingTrajectoryPlannerSettings swingTrajectoryPlannerSettings_;
    TerrainPlane terrainPlane_;
    state_vector_t initialState_;
    Gait defaultGait_;
  };

  /**
   * Constructor
   * @param kinematicModel : Kinematics model
   * @param adKinematicModel : Kinematics model templated on the auto-differentiation scalar
   * @param comModel : Center of mass model
   * @param adComModel : Center of mass model templated on the auto-differentiation scalar
   * @param settings : settings
   * @param jointNames : names of the joints in the order of the state vector
   * @param baseName : names of the model root frame
   *
   * 模型对象会被 clone 进本类，调用方可以随后销毁传入的临时对象。
   * inverseKinematics 允许为空（没有解析 IK 时摆动规划走数值路径）。
   */
  QuadrupedInterface(const kinematic_model_t& kinematicModel, const ad_kinematic_model_t& adKinematicModel, const com_model_t& comModel,
                     const ad_com_model_t& adComModel, const InverseKinematicsModelBase* inverseKinematics, Settings settings,
                     std::vector<std::string> jointNames, std::string baseName);

  /** Destructor */
  ~QuadrupedInterface() override = default;

  /** Gets the switched-model mode schedule manager
   *  同时管步态表、摆动轨迹规划和地形模型。 */
  std::shared_ptr<SwitchedModelModeScheduleManager> getSwitchedModelModeScheduleManagerPtr() const { return modeScheduleManagerPtr_; }

  /** Gets the mode schedule manager
   *  RobotInterface 要求的 ReferenceManager：这里就是 ModeScheduleManager。 */
  std::shared_ptr<ocs2::ReferenceManagerInterface> getReferenceManagerPtr() const override { return modeScheduleManagerPtr_; }

  /** Gets the dynamics parameter module
   *  运行时可变的动力学参数（例如外力），作为 SolverSynchronizedModule 挂上。 */
  std::shared_ptr<DynamicsParametersSynchronizedModule> getDynamicsParametersSynchronizedModulePtr() const {
    return dynamicsParametersSynchronizedModulePtr_;
  }

  const ocs2::OptimalControlProblem& getOptimalControlProblem() const override { return *problemPtr_; }

  /** Gets inverse kinematic model。没有解析 IK 时返回 nullptr。 */
  const InverseKinematicsModelBase* getInverseKinematicModelPtr() const { return inverseKinematicModelPtr_.get(); }

  /** Gets kinematic model */
  const kinematic_model_t& getKinematicModel() const { return *kinematicModelPtr_; }
  const ad_kinematic_model_t& getKinematicModelAd() const { return *adKinematicModelPtr_; }

  /** Gets center of mass model */
  const com_model_t& getComModel() const { return *comModelPtr_; }
  const ad_com_model_t& getComModelAd() const { return *adComModelPtr_; }

  /** Gets the loaded initial state（task.info 的 initialRobotState） */
  state_vector_t& getInitialState() { return settings_.initialState_; }
  const state_vector_t& getInitialState() const { return settings_.initialState_; }

  /** Access to rollout settings */
  const ocs2::rollout::Settings& rolloutSettings() const { return settings_.rolloutSettings_; }

  /** Access to model settings */
  const ModelSettings& modelSettings() const { return settings_.modelSettings_; };

  /** Access to model names（关节顺序必须与 12 维 q_joint 一致） */
  const std::vector<std::string>& getJointNames() const { return jointNames_; };
  const std::string& getBaseName() const { return baseName_; };

  /** Access to cost settings */
  const MotionTrackingCost::Weights& costSettings() const { return settings_.trackingWeights_; };

  /** Gets the rollout class。派生类提供，DDP-MPC 会用。 */
  virtual const ocs2::RolloutBase& getRollout() const = 0;

  /** Gets the solver synchronized modules */
  const synchronized_module_ptr_array_t& getSynchronizedModules() const { return solverModules_; };

  /** Append solver sync module to solverModules_*/
  void appendToSynchronizedModules(std::shared_ptr<synchronized_module_t> synchronizedModule) {
    solverModules_.push_back(std::move(synchronizedModule));
  };

  /** Cost approximation at the nominal state and input
   *  名义站立处的二次代价近似。loopshaping 会拿 dfduu 当滤波器输入权重。 */
  virtual const ScalarFunctionQuadraticApproximation& nominalCostApproximation() const = 0;

 protected:
  std::unique_ptr<ocs2::OptimalControlProblem> problemPtr_;

  /** 运动学前计算：足端位置/速度、摆动参考等，约束和代价共享。 */
  std::unique_ptr<ocs2::PreComputation> createPrecomputation() const;
  /** 跟踪 TargetTrajectories 的中间代价。 */
  std::unique_ptr<ocs2::StateInputCost> createMotionTrackingCost() const;
  /** 终端二次代价，Q 通常来自名义 LQR。 */
  std::unique_ptr<ocs2::StateCost> createMotionTrackingTerminalCost(matrix_t Q) const;
  /** 落足点软约束（凸地形上的落足代价）。 */
  std::unique_ptr<ocs2::StateCost> createFootPlacementCost() const;
  /** 对地形 SDF 的碰撞回避软约束。 */
  std::unique_ptr<ocs2::StateCost> createCollisionAvoidanceCost() const;
  /** 关节位置（状态）和关节速度（输入）的软盒约束。 */
  std::unique_ptr<ocs2::StateInputCost> createJointLimitsSoftConstraint() const;
  /** 关节力矩软限制；nominalTorques 用来设惩罚偏移。 */
  std::unique_ptr<ocs2::StateInputCost> createTorqueLimitsSoftConstraint(const joint_coordinate_t& nominalTorques) const;
  /** ComKino 质心+运动学动力学，CppAD 求导。 */
  std::unique_ptr<ocs2::SystemDynamicsBase> createDynamics() const;
  /** 该腿摆动时接触力必须为 0。 */
  std::unique_ptr<ocs2::StateInputConstraint> createZeroForceConstraint(size_t leg) const;
  /** 足端沿地形法向的高度/摆动轨迹约束。 */
  std::unique_ptr<ocs2::StateInputConstraint> createFootNormalConstraint(size_t leg) const;
  /** 足端速度约束（着地时相对地面速度等）。 */
  std::unique_ptr<ocs2::StateInputConstraint> createEndEffectorVelocityConstraint(size_t leg) const;
  /** 摩擦锥软约束（着地腿）。 */
  std::unique_ptr<ocs2::StateInputCost> createFrictionConeCost() const;

 private:
  Settings settings_;
  std::vector<std::string> jointNames_;
  std::string baseName_;
  std::unique_ptr<InverseKinematicsModelBase> inverseKinematicModelPtr_;
  std::unique_ptr<kinematic_model_t> kinematicModelPtr_;
  std::unique_ptr<ad_kinematic_model_t> adKinematicModelPtr_;
  std::unique_ptr<com_model_t> comModelPtr_;
  std::unique_ptr<ad_com_model_t> adComModelPtr_;
  synchronized_module_ptr_array_t solverModules_;
  std::shared_ptr<SwitchedModelModeScheduleManager> modeScheduleManagerPtr_;
  std::shared_ptr<DynamicsParametersSynchronizedModule> dynamicsParametersSynchronizedModulePtr_;
};

/** Load the general quadruped settings from file.
 *  读 task.info：rollout、modelSettings、跟踪权重、初始状态、默认步态模板、
 *  摆动规划、默认地形平面。 */
QuadrupedInterface::Settings loadQuadrupedSettings(const std::string& pathToConfigFile);

}  // end of namespace switched_model
