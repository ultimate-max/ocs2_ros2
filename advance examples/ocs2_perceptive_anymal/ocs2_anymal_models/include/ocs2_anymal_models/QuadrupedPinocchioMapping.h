//
// Pinocchio 关节顺序 ↔ switched-model 12 维关节向量。
//
// OCS2 约定（永远如此）：
//   q_ocs2 = [ LF(HAA,HFE,KFE), RF(...), LH(...), RH(...) ]   共 12 维
// Pinocchio 约定：按 URDF 里 joint id 从小到大排。Camel URDF 实测是
//   LF, LH, RF, RH
// 所以 RF 和 LH 会对调。运动学 / COM / IK 在调用 Pinocchio 之前必须经过这里。
//
// 本类还缓存：
//   - 每条腿髋 / 足端的 Pinocchio frame id
//   - 碰撞球所在 link 的 frame id
//

#pragma once

#include <ocs2_pinocchio_interface/PinocchioInterface.h>

#include <ocs2_switched_model_interface/core/SwitchedModel.h>

#include <ocs2_anymal_models/FrameDeclaration.h>

namespace anymal {

/**
 * OCS2 与 Pinocchio 的名称、frame-id 和关节向量映射。OCS2 足序固定为
 * {LF, RF, LH, RH}，而 Pinocchio 关节/腿顺序由 URDF 决定，二者不可假定相同。
 */
class QuadrupedPinocchioMapping {
 public:
  QuadrupedPinocchioMapping(const FrameDeclaration& frameDeclaration, const ocs2::PinocchioInterface& pinocchioInterface);

  /** 将 OCS2 12 维关节向量重排为 Pinocchio 模型关节顺序。 */
  switched_model::joint_coordinate_t getPinocchioJointVector(const switched_model::joint_coordinate_t& jointPositions) const;

  switched_model::joint_coordinate_ad_t getPinocchioJointVector(const switched_model::joint_coordinate_ad_t& jointPositions) const;

  /** OCS2 足下标 → Pinocchio 里「第几条腿」（0..3）。Camel 上 RF=2、LH=1。 */
  size_t getPinocchioFootIndex(size_t ocs2FootIdx) const { return mapFeetOrderOcs2ToPinocchio_[ocs2FootIdx]; }

  size_t getFootFrameId(size_t ocs2FootIdx) const { return footFrameIds_[ocs2FootIdx]; }

  size_t getHipFrameId(size_t ocs2FootIdx) const { return hipFrameIds_[ocs2FootIdx]; }

  const std::vector<size_t>& getCollisionLinkFrameIds() const { return collisionLinkFrameIds_; }
  const std::vector<CollisionDeclaration>& getCollisionDeclaration() const { return collisionDeclaration_; }

  const std::vector<std::string>& getOcs2JointNames() const { return ocs2JointNames_; }

  const std::vector<std::string>& getPinocchioJointNames() const { return pinocchioJointNames_; }

  /**
   * 按名字查 Pinocchio frame id。先当 body 查，再当 joint frame 查，
   * 避免同名 body/joint 冲突。找不到就抛 runtime_error。
   */
  static size_t getBodyId(const std::string& bodyName, const ocs2::PinocchioInterface& pinocchioInterface);

 private:
  void extractPinocchioJointNames(const ocs2::PinocchioInterface& pinocchioInterface);
  void extractFeetOrdering(const ocs2::PinocchioInterface& pinocchioInterface);

  // Frame Ids
  switched_model::feet_array_t<size_t> hipFrameIds_;
  switched_model::feet_array_t<size_t> footFrameIds_;

  // Collisions
  std::vector<size_t> collisionLinkFrameIds_;
  std::vector<CollisionDeclaration> collisionDeclaration_;

  // Feet ordering
  switched_model::feet_array_t<size_t> mapFeetOrderOcs2ToPinocchio_;
  switched_model::feet_array_t<size_t> mapFeetOrderPinocchioToOcs2_;

  // Frame names
  std::vector<std::string> ocs2JointNames_;
  std::vector<std::string> pinocchioJointNames_;
};

}  // namespace anymal
