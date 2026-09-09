//
// 摆动腿零力硬约束。
//
// 接触力写在 input 前 12 维、机体系：每条腿 3 个数，顺序 LF, RF, LH, RH。
// 腿在空中时不允许“虚空发力”，所以把该腿的 3 维力等式约束成 0：
//   h(u) = input.segment(3 * leg, 3) = 0
//
// isActive() 看步态接触标志：该腿未着地才激活。支撑相由摩擦锥管力，
// 不会和这条约束同时生效。
//
// 与状态无关，线性近似里 dfdx=0，dfdu 只有对应 3×3 单位块。
//

#pragma once

#include <ocs2_core/constraint/StateInputConstraint.h>

#include <ocs2_switched_model_interface/core/SwitchedModel.h>
#include <ocs2_switched_model_interface/logic/SwitchedModelModeScheduleManager.h>

namespace switched_model {

/**
 * 摆动腿：该腿机体系接触力必须为 0。3 维等式，仅在未接触时激活。
 *
 * Implements the constraint that the contact forces of the foot must be zero for a foot in swing.
 */
class ZeroForceConstraint final : public ocs2::StateInputConstraint {
 public:
  explicit ZeroForceConstraint(int legNumber, const SwitchedModelModeScheduleManager& modeScheduleManager);

  ZeroForceConstraint* clone() const override;

  bool isActive(scalar_t time) const override;

  size_t getNumConstraints(scalar_t time) const override;

  vector_t getValue(scalar_t time, const vector_t& state, const vector_t& input, const ocs2::PreComputation& preComp) const override;

  VectorFunctionLinearApproximation getLinearApproximation(scalar_t time, const vector_t& state, const vector_t& input,
                                                           const ocs2::PreComputation& preComp) const override;

 private:
  ZeroForceConstraint(const ZeroForceConstraint& rhs) = default;

  const int legStartIdx_;
  const int legNumber_;
  const SwitchedModelModeScheduleManager* modeScheduleManager_;
};

}  // namespace switched_model
