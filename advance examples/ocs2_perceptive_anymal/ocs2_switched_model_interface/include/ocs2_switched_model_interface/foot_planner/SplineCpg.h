/*
 * SplineCPG.h
 *
 *  Created on: Apr 30, 2017
 *      Author: farbod
 *
 * 中点式摆动 CPG：左右两段 CubicSpline 在 midTime 拼接。
 * 常见用法：离地 → 中间高度（速度 0）→ 着地。比五次样条更老、更简单。
 * 当前 SwingPhase 走的是 QuinticSwing / SwingSpline3d，这个类主要给旧接口或测试留着。
 */

#pragma once

#include "ocs2_switched_model_interface/foot_planner/CubicSpline.h"

namespace switched_model {

/** 两段三次样条组成的一维摆动（liftOff - mid - touchDown）。 */
class SplineCpg {
 public:
  SplineCpg(CubicSpline::Node liftOff, scalar_t midHeight, CubicSpline::Node touchDown);

  SplineCpg(CubicSpline::Node liftOff, CubicSpline::Node midNode, CubicSpline::Node touchDown);

  scalar_t position(scalar_t time) const;

  scalar_t velocity(scalar_t time) const;

  scalar_t acceleration(scalar_t time) const;

  scalar_t startTimeDerivative(scalar_t time) const;

  scalar_t finalTimeDerivative(scalar_t time) const;

 private:
  scalar_t midTime_;
  CubicSpline leftSpline_;
  CubicSpline rightSpline_;
};

}  // namespace switched_model
