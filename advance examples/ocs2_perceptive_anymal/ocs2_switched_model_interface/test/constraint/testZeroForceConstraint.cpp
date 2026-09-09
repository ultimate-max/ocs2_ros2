//
// testZeroForceConstraint.cpp
//
// 验证摆动腿零力硬约束：FLY 模式下对 0 号腿求线性近似。
// 不变量：h = 该腿 3 维机体系接触力；与状态无关（dfdx=0），
// dfdu 只有对应 3×3 单位块。本测试主要打印，没有 ASSERT。
//

#include <gtest/gtest.h>

#include "ocs2_switched_model_interface/constraint/ZeroForceConstraint.h"
#include "ocs2_switched_model_interface/logic/SwitchedModelModeScheduleManager.h"
#include "ocs2_switched_model_interface/core/SwitchedModelPrecomputation.h"
#include "ocs2_switched_model_interface/core/MotionPhaseDefinition.h"

using namespace switched_model;

TEST(TestZeroForceConstraint, evaluate) {
  // Mock the modeScheduleManager
  SwitchedModelModeScheduleManager modeScheduleManager(nullptr, nullptr, nullptr);
  modeScheduleManager.setModeSchedule({{},{ModeNumber::FLY}});

  // Mock the precomputation
  SwitchedModelPreComputationMockup preComp;

  using TestedConstraint = ZeroForceConstraint;
  TestedConstraint zeroForceConstraint(0, modeScheduleManager);

  // evaluation point
  double t = 0.0;
  input_vector_t u;
  state_vector_t x;
  u.setZero();
  x.setZero();

  auto linearApproximation = zeroForceConstraint.getLinearApproximation(t, x, u, preComp);
  std::cout << "h: " << linearApproximation.f.transpose() << std::endl;
  std::cout << "dhdx: \n" << linearApproximation.dfdx << std::endl;
  std::cout << "dhdu: \n" << linearApproximation.dfdu << std::endl;
}
