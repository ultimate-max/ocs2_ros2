/*
 * 解析 IK：零位量连杆，运行时调用 switched_model::analytical_inverse_kinematics。
 *
 * 速度 IK 用 OCS2 Jacobian 下三行（平移）做阻尼最小二乘，damping 加在 J^T J 对角线上。
 */
#include "ocs2_anymal_models/QuadrupedInverseKinematics.h"

// Pinocchio
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/kinematics.hpp>

#include <ocs2_switched_model_interface/analytical_inverse_kinematics/AnalyticalInverseKinematics.h>

namespace anymal {

QuadrupedInverseKinematics::QuadrupedInverseKinematics(const FrameDeclaration& frameDeclaration,
                                                       const ocs2::PinocchioInterface& pinocchioInterface) {
  auto data = pinocchioInterface.getData();
  const auto& model = pinocchioInterface.getModel();

  // 零位正运动学给出髋、thigh、shank、foot 的固定连杆向量。
  switched_model::joint_coordinate_t zeroConfiguration(switched_model::joint_coordinate_t::Zero());
  pinocchio::forwardKinematics(model, data, zeroConfiguration);
  pinocchio::updateFramePlacements(model, data);

  for (size_t leg = 0; leg < switched_model::NUM_CONTACT_POINTS; ++leg) {
    if (frameDeclaration.legs[leg].joints.size() != 3) {
      throw std::runtime_error("[QuadrupedInverseKinematics] analytical inverse kinematics only valid for 3 joints per leg");
    }

    const auto& hipTransform = data.oMf[QuadrupedPinocchioMapping::getBodyId(frameDeclaration.legs[leg].joints[0], pinocchioInterface)];
    const auto& thighTransform = data.oMf[QuadrupedPinocchioMapping::getBodyId(frameDeclaration.legs[leg].joints[1], pinocchioInterface)];
    const auto& shankTransform = data.oMf[QuadrupedPinocchioMapping::getBodyId(frameDeclaration.legs[leg].joints[2], pinocchioInterface)];
    const auto& footTransform = data.oMf[QuadrupedPinocchioMapping::getBodyId(frameDeclaration.legs[leg].tip, pinocchioInterface)];

    parameters_[leg] = switched_model::analytical_inverse_kinematics::LegInverseKinematicParameters(
        hipTransform.translation(), thighTransform.translation() - hipTransform.translation(),
        shankTransform.translation() - thighTransform.translation(), footTransform.translation() - shankTransform.translation());
  }
}

QuadrupedInverseKinematics* QuadrupedInverseKinematics::clone() const {
  return new QuadrupedInverseKinematics(*this);
}

switched_model::vector3_t QuadrupedInverseKinematics::getLimbJointPositionsFromPositionBaseToFootInBaseFrame(
    size_t footIndex, const switched_model::vector3_t& positionBaseToFootInBaseFrame) const {
  switched_model::vector3_t jointAngles{switched_model::vector3_t::Zero()};
  switched_model::analytical_inverse_kinematics::getLimbJointPositionsFromPositionBaseToFootInBaseFrame(
      jointAngles, positionBaseToFootInBaseFrame, parameters_[footIndex], footIndex);
  return jointAngles;
}

switched_model::vector3_t QuadrupedInverseKinematics::getLimbVelocitiesFromFootVelocityRelativeToBaseInBaseFrame(
    size_t footIndex, const switched_model::vector3_t& footVelocityRelativeToBaseInBaseFrame, const joint_jacobian_block_t& jointJacobian,
    switched_model::scalar_t damping) const {
  // OCS2 Jacobian 行序为 [angular; linear]，故底部三行是足端平移 Jacobian。
  switched_model::matrix3_t Jtranslational = jointJacobian.block<3, 3>(3, 0);
  switched_model::matrix3_t JTJ = Jtranslational.transpose() * Jtranslational;
  JTJ.diagonal().array() += damping;  // regularize

  return JTJ.ldlt().solve(Jtranslational.transpose() * footVelocityRelativeToBaseInBaseFrame);
}

}  // namespace anymal
