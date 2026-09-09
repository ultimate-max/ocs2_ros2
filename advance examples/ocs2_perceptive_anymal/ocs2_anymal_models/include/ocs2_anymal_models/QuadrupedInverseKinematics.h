//
// 三自由度单腿解析 IK。
//
// 构造时在零位跑一次 Pinocchio 正运动学，量出髋 / 大腿 / 小腿 / 足端的连杆向量，
// 填进 LegInverseKinematicParameters。运行时不再迭代，只调用解析公式。
//
// 输入输出都在机体系：
//   positionBaseToFootInBaseFrame  →  该腿 3 个关节角 [HAA, HFE, KFE]
//
// 速度 IK 不是解析的：用足端平移 Jacobian（OCS2 6x3 的下三行）做阻尼最小二乘
//   v_foot = J_lin * dq  →  dq = (J^T J + damping I)^{-1} J^T v
//
// 每条腿必须正好 3 个关节，否则构造期抛异常。
//

#pragma once

#include <ocs2_switched_model_interface/core/InverseKinematicsModelBase.h>

#include <ocs2_switched_model_interface/analytical_inverse_kinematics/LegInverseKinematicParameters.h>

#include <ocs2_pinocchio_interface/PinocchioInterface.h>

#include "ocs2_anymal_models/QuadrupedPinocchioMapping.h"

namespace anymal {

class QuadrupedInverseKinematics final : public switched_model::InverseKinematicsModelBase {
 public:
  QuadrupedInverseKinematics(const FrameDeclaration& frameDeclaration, const ocs2::PinocchioInterface& pinocchioInterface);

  ~QuadrupedInverseKinematics() override = default;

  QuadrupedInverseKinematics* clone() const override;

  /** 输入 base->foot 位置，返回该腿三个关节角。 */
  switched_model::vector3_t getLimbJointPositionsFromPositionBaseToFootInBaseFrame(
      size_t footIndex, const switched_model::vector3_t& positionBaseToFootInBaseFrame) const override;

  /** 用阻尼最小二乘解 v_foot=J*dq，damping 用于接近奇异位形时正则化。 */
  switched_model::vector3_t getLimbVelocitiesFromFootVelocityRelativeToBaseInBaseFrame(
      size_t footIndex, const switched_model::vector3_t& footVelocityRelativeToBaseInBaseFrame,
      const joint_jacobian_block_t& jointJacobian, switched_model::scalar_t damping) const override;

 private:
  QuadrupedInverseKinematics(const QuadrupedInverseKinematics& other) = default;

  switched_model::feet_array_t<switched_model::analytical_inverse_kinematics::LegInverseKinematicParameters> parameters_;
};

};  // namespace anymal
