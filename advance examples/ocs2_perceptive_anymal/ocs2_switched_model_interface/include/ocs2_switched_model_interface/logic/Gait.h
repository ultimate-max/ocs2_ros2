//
// Created by rgrandia on 15.03.20.
//
// 周期步态：用相位 phase ∈ [0, 1) 参数化一个接触模式循环。
//
// 三个字段：
//   duration      一个周期的时长，秒，必须 > 0
//   eventPhases   模式切换点，全部落在开区间 (0, 1)，升序。不含 0 和 1
//   modeSequence  接触模式序列，长度必须比 eventPhases 多 1
//
// 例子（对角小跑，两个支撑相）：
//   duration     = 0.7
//   eventPhases  = {0.5}
//   modeSequence = {LF_RH, RF_LH}     // 9, 6
//
// 相位约定：
//   合法相位是 [0.0, 1.0)，1.0 不算合法，wrapPhase 会把它折成 0.0
//   模式用左闭右开区间选取：phase ∈ [event_{i-1}, event_i)
//
// 这是 MPC 内部用的表示。给人看 / 给键盘用的绝对时刻版本是 ModeSequenceTemplate。
//

#pragma once

#include <ostream>
#include <vector>

#include "ocs2_switched_model_interface/core/SwitchedModel.h"

namespace switched_model {

/**
 * 周期步态：相位 ∈ [0,1) 上的接触模式循环。
 * A gait is a periodic mode schedule parameterized by a "phase" variable.
 *
 * The eventPhases only indicate switches of modes, i.e. phase = 0 and phase =
 * 1 are not part of the eventPhases. The number of modes is therefore number
 * of phases + 1
 *
 * The conversion to time is regulated by a duration
 */
struct Gait {
  /** 一个周期的时长 [s]，必须 > 0。time for one gait cycle */
  scalar_t duration;
  /** 开区间 (0, 1) 上的模式切换点，升序，长度 N-1。不含 0 和 1。
   * points in (0.0, 1.0) along the gait cycle where the contact mode changes, size N-1 */
  std::vector<scalar_t> eventPhases;
  /** 接触模式序列（0–15），长度 N = eventPhases.size() + 1。sequence of contact modes, size: N */
  std::vector<size_t> modeSequence;
};

/**
 * 检查：时长 > 0、eventPhases 全在 (0,1) 且有序、modeSequence.size() == eventPhases.size() + 1。
 * isValidGait checks the following properties
 * - positive duration
 * - eventPhases are all in (0.0, 1.0)
 * - eventPhases are sorted
 * - the size of the modeSequences is 1 more than the eventPhases.
 */
bool isValidGait(const Gait& gait);

/** 相位是否在 [0.0, 1.0)。注意 1.0 非法。 */
bool isValidPhase(scalar_t phase);

/** 把任意实数折到 [0.0, 1.0)。负数也会正确折回去。 */
scalar_t wrapPhase(scalar_t phase);

/** 当前相位对应 modeSequence 的下标。区间左闭右开。 */
int getModeIndexFromPhase(scalar_t phase, const Gait& gait);

/** 当前相位对应的接触模式（0–15） */
size_t getModeFromPhase(scalar_t phase, const Gait& gait);

/** 距离本周期结束还剩多少秒：(1 - phase) * duration */
scalar_t timeLeftInGait(scalar_t phase, const Gait& gait);

/** 距离下一次模式切换还剩多少秒。已是最后一个模式则等于 timeLeftInGait。 */
scalar_t timeLeftInMode(scalar_t phase, const Gait& gait);

/** Print gait */
std::ostream& operator<<(std::ostream& stream, const Gait& gait);

}  // namespace switched_model
