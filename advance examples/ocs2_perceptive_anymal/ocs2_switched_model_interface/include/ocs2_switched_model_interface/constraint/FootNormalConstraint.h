//
// Created by rgrandia on 29.04.20.
//
// 足端沿地形法向的位置/速度混合等式约束（始终激活）。
//
// 切向打滑由 EndEffectorVelocityConstraint 管；本约束只锁“离地高度”这一维：
//   n · v_foot + kp * n · p_foot - n · (v_ff + kp * p_des) = 0
// 即
//   n · (v_foot - v_ff) + kp * n · (p_foot - p_des) = 0
//
// 位置、速度、法向都在 origin/世界系（precomputation 里的 InOriginFrame）。
// p_des / v_ff 来自摆动规划器写进 MotionReference 的足端参考。
//
// 支撑相：p_des 在地形上、v_ff=0，kp>0 时足端会收敛到平面。
// 摆动相：跟踪规划高度；切向运动不受这里限制。
// isActive() 恒为 true，每条腿 1 个等式。
//

#pragma once

#include <ocs2_core/constraint/StateInputConstraint.h>

#include <ocs2_switched_model_interface/core/SwitchedModel.h>

namespace switched_model {

/**
 * 足端法向混合约束：支撑时贴地，摆动时跟高度参考。任务空间 1 维等式。
 *
 * Implements the swing motion equality constraint in the normal direction of the terrain.
 * Active both in contact (to stabilize the position w.r.t. terrain) and in swing (to follow the trajectory in normal direction)
 *
 * The constraint is a hybrid position-velocity constraint formulated in task space:
 * A_p * position + A_v * velocity + b = 0
 */
class FootNormalConstraint : public ocs2::StateInputConstraint {
 public:
  /** @param positionGain 位置反馈增益 kp。越大，越快把足端拉回参考高度。 */
  FootNormalConstraint(int legNumber, scalar_t positionGain);

  FootNormalConstraint* clone() const override;

  bool isActive(scalar_t time) const override { return true; }

  size_t getNumConstraints(scalar_t time) const override { return 1; }

  vector_t getValue(scalar_t time, const vector_t& state, const vector_t& input, const ocs2::PreComputation& preComp) const override;

  VectorFunctionLinearApproximation getLinearApproximation(scalar_t time, const vector_t& state, const vector_t& input,
                                                           const ocs2::PreComputation& preComp) const override;

 private:
  FootNormalConstraint(const FootNormalConstraint& rhs);

  const int legNumber_;
  const scalar_t positionGain_;
};

}  // namespace switched_model
