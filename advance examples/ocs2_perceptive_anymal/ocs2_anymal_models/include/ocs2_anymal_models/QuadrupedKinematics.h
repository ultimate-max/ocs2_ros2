//
// 基于 Pinocchio 的四足正运动学。
//
// 实现 switched_model::KinematicsModelBase。Pinocchio 模型是固定基的：
// 浮基被钉在原点，所以「世界系」就是机体系，返回量全部相对 base 表达。
//
// 输入关节向量永远是 OCS2 12 维（LF,RF,LH,RH × HAA,HFE,KFE），内部会
// 经 QuadrupedPinocchioMapping 重排再送给 Pinocchio。
//
// 模板 SCALAR_T：scalar_t 给运行时，ad_scalar_t 给自动微分。
//

#pragma once

#include <array>
#include <string>
#include <vector>

#include <ocs2_switched_model_interface/core/KinematicsModelBase.h>

#include <ocs2_pinocchio_interface/PinocchioInterface.h>

#include "ocs2_anymal_models/QuadrupedPinocchioMapping.h"

namespace anymal {
namespace tpl {

template <typename SCALAR_T>
class QuadrupedKinematics final : public switched_model::KinematicsModelBase<SCALAR_T> {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  typedef switched_model::KinematicsModelBase<SCALAR_T> BASE;
  using typename BASE::CollisionSphere;
  using typename BASE::joint_jacobian_block_t;
  using typename BASE::joint_jacobian_t;

  QuadrupedKinematics(const FrameDeclaration& frameDeclaration, const ocs2::PinocchioInterface& pinocchioInterface);
  ~QuadrupedKinematics() = default;

  QuadrupedKinematics<SCALAR_T>* clone() const override;

  /** 零位下髋根相对 base 的位置。构造时算一次，之后当几何常量用。 */
  switched_model::vector3_s_t<SCALAR_T> baseToLegRootInBaseFrame(size_t footIndex) const override;

  /** 足端相对 base 的位置。footIndex 是 OCS2 足序 0=LF .. 3=RH。 */
  switched_model::vector3_s_t<SCALAR_T> positionBaseToFootInBaseFrame(
      size_t footIndex, const switched_model::joint_coordinate_s_t<SCALAR_T>& jointPositions) const override;

  /**
   * 返回 6x3 足端 Jacobian block，OCS2 行序为 [angular; linear]。
   * Pinocchio 给的是 [linear; angular]，实现里会交换两块。
   * 参考系：LOCAL_WORLD_ALIGNED（原点在足端、轴与世界/base 对齐）。
   */
  joint_jacobian_block_t baseToFootJacobianBlockInBaseFrame(
      size_t footIndex, const switched_model::joint_coordinate_s_t<SCALAR_T>& jointPositions) const override;

  switched_model::matrix3_s_t<SCALAR_T> footOrientationInBaseFrame(
      size_t footIndex, const switched_model::joint_coordinate_s_t<SCALAR_T>& jointPositions) const override;

  switched_model::vector3_s_t<SCALAR_T> footVelocityRelativeToBaseInBaseFrame(
      size_t footIndex, const switched_model::joint_coordinate_s_t<SCALAR_T>& jointPositions,
      const switched_model::joint_coordinate_s_t<SCALAR_T>& jointVelocities) const override;

  /** 按 declaration 的 link/offset/radius 计算碰撞球中心和半径。 */
  std::vector<CollisionSphere> collisionSpheresInBaseFrame(
      const switched_model::joint_coordinate_s_t<SCALAR_T>& jointPositions) const override;

 private:
  QuadrupedKinematics(const QuadrupedKinematics& rhs);

  using PinocchioInterface_s_t = ocs2::PinocchioInterfaceTpl<SCALAR_T>;

  template <typename T = SCALAR_T, typename std::enable_if<std::is_same<T, ocs2::ad_scalar_t>::value, bool>::type = true>
  PinocchioInterface_s_t castPinocchioInterface(const ocs2::PinocchioInterface& pinocchioInterface) {
    return pinocchioInterface.toCppAd();
  }

  template <typename T = SCALAR_T, typename std::enable_if<!std::is_same<T, ocs2::ad_scalar_t>::value, bool>::type = true>
  PinocchioInterface_s_t castPinocchioInterface(const ocs2::PinocchioInterface& pinocchioInterface) {
    return pinocchioInterface;
  }

  // 固定浮基于原点，仅用关节 q 更新指定 frame 的 base 相对位姿。
  switched_model::vector3_s_t<SCALAR_T> relativeTranslationInBaseFrame(const switched_model::joint_coordinate_s_t<SCALAR_T>& jointPositions,
                                                                       std::size_t frame) const;
  switched_model::matrix3_s_t<SCALAR_T> relativeOrientationInBaseFrame(const switched_model::joint_coordinate_s_t<SCALAR_T>& jointPositions,
                                                                       std::size_t frame) const;

  std::unique_ptr<PinocchioInterface_s_t> pinocchioInterfacePtr_;
  QuadrupedPinocchioMapping pinocchioMapping_;
  switched_model::feet_array_t<switched_model::vector3_s_t<SCALAR_T>> baseToLegRootInBaseFrame_;
};

}  // namespace tpl

using QuadrupedKinematics = tpl::QuadrupedKinematics<ocs2::scalar_t>;
using QuadrupedKinematicsAd = tpl::QuadrupedKinematics<ocs2::ad_scalar_t>;
}  // namespace anymal

/**
 *  Explicit instantiation, for instantiation additional types, include the implementation file instead of this one.
 */
extern template class anymal::tpl::QuadrupedKinematics<ocs2::scalar_t>;
extern template class anymal::tpl::QuadrupedKinematics<ocs2::ad_scalar_t>;
