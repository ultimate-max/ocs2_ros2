//
// Pinocchio 浮基质心 / 动力学适配器。
//
// 实现 switched_model::ComModelBase。这里的 Pinocchio 模型带 free-flyer：
//   q_pin = [ p_world(3),  quat_xyzw(4),  q_joint(12) ]     nq = 19
//   v_pin = [ v_base(3),   ω_base(3),     q̇_joint(12) ]    nv = 18
// 注意速度前 6 维是 [线速度; 角速度]，而 OCS2 的 6 维量是 [角速度; 线速度]。
//
// 进出本类的 switched-model 量：
//   basePose            6 维 [eulerXYZ, p_world]
//   baseLocalVelocities 6 维 [ω_base, v_base]，都在机体系
//   jointPositions      12 维 OCS2 足序
//   forcesOnBase        6 维 [力矩; 力]，机体系
//
// calculateBaseLocalAccelerations 用 CRBA + 偏置力，消去关节加速度后求机身加速度。
//

#pragma once

#include <ocs2_switched_model_interface/core/ComModelBase.h>

#include <ocs2_pinocchio_interface/PinocchioInterface.h>

#include "ocs2_anymal_models/QuadrupedPinocchioMapping.h"

namespace anymal {
namespace tpl {

template <typename SCALAR_T>
class QuadrupedCom : public switched_model::ComModelBase<SCALAR_T> {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  QuadrupedCom(const FrameDeclaration& frameDeclaration, const ocs2::PinocchioInterface& pinocchioInterface);
  ~QuadrupedCom() = default;

  QuadrupedCom<SCALAR_T>* clone() const override;

  /** URDF 聚合得到的全机器人质量。 */
  SCALAR_T totalMass() const override { return totalMass_; }

  switched_model::vector3_s_t<SCALAR_T> centerOfMassInBaseFrame(const switched_model::joint_coordinate_s_t<SCALAR_T>& jointPositions) const;

  switched_model::vector3_s_t<SCALAR_T> centerOfMassInWorldFrame(const switched_model::base_coordinate_s_t<SCALAR_T>& basePose,
                                                     const switched_model::joint_coordinate_s_t<SCALAR_T>& jointPositions) const;

  /** 消去关节自由度后求 base 加速度；输入/输出 6 维量均为 [angular; linear]。 */
  switched_model::base_coordinate_s_t<SCALAR_T> calculateBaseLocalAccelerations(
      const switched_model::base_coordinate_s_t<SCALAR_T>& basePose,
      const switched_model::base_coordinate_s_t<SCALAR_T>& baseLocalVelocities,
      const switched_model::joint_coordinate_s_t<SCALAR_T>& jointPositions,
      const switched_model::joint_coordinate_s_t<SCALAR_T>& jointVelocities,
      const switched_model::joint_coordinate_s_t<SCALAR_T>& jointAccelerations,
      const switched_model::base_coordinate_s_t<SCALAR_T>& forcesOnBaseInBaseFrame) const override;

 private:
  QuadrupedCom(const QuadrupedCom& rhs);

  // 组装 Pinocchio [p_WB, quaternion_xyzw, q] 配置向量。
  Eigen::Matrix<SCALAR_T, Eigen::Dynamic, 1> getPinnochioConfiguration(
      const switched_model::base_coordinate_s_t<SCALAR_T>& basePose,
      const switched_model::joint_coordinate_s_t<SCALAR_T>& jointPositions) const;

  Eigen::Matrix<SCALAR_T, Eigen::Dynamic, 1> getPinnochioVelocity(
      const switched_model::base_coordinate_s_t<SCALAR_T>& baseLocalVelocities,
      const switched_model::joint_coordinate_s_t<SCALAR_T>& jointVelocities) const;

  using PinocchioInterface_s_t = ocs2::PinocchioInterfaceTpl<SCALAR_T>;

  template <typename T = SCALAR_T, typename std::enable_if<std::is_same<T, ocs2::ad_scalar_t>::value, bool>::type = true>
  PinocchioInterface_s_t castPinocchioInterface(const ocs2::PinocchioInterface& pinocchioInterface) {
    return pinocchioInterface.toCppAd();
  }

  template <typename T = SCALAR_T, typename std::enable_if<!std::is_same<T, ocs2::ad_scalar_t>::value, bool>::type = true>
  PinocchioInterface_s_t castPinocchioInterface(const ocs2::PinocchioInterface& pinocchioInterface) {
    return pinocchioInterface;
  }

  std::unique_ptr<PinocchioInterface_s_t> pinocchioInterfacePtr_;
  QuadrupedPinocchioMapping pinocchioMapping_;

  SCALAR_T totalMass_;
};

}  // namespace tpl

/** 从 URDF 字符串建带 free-flyer 的 Pinocchio 模型，给 COM / 浮基动力学用。 */
ocs2::PinocchioInterface createQuadrupedPinocchioInterfaceFromUrdfString(const std::string& urdfString);

using QuadrupedCom = tpl::QuadrupedCom<ocs2::scalar_t>;
using QuadrupedComAd = tpl::QuadrupedCom<ocs2::ad_scalar_t>;

}  // namespace anymal

/**
 *  Explicit instantiation, for instantiation additional types, include the implementation file instead of this one.
 */
extern template class anymal::tpl::QuadrupedCom<ocs2::scalar_t>;
extern template class anymal::tpl::QuadrupedCom<ocs2::ad_scalar_t>;
