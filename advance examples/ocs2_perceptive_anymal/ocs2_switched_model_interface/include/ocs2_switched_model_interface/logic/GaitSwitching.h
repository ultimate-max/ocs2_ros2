//
// Created by rgrandia on 15.03.20.
//
// 在一段 Gait 序列上推进相位，以及把相位展开成 OCS2 的 ModeSchedule。
//
// 全部是头文件模板，没有 .cpp。
//
// nextGait     取下一个；已经是最后一个则原地重复（隐式循环）
// advancePhase 把相位向前走 dt 秒，必要时跨到后续 Gait；dt 必须 ≥ 0
// getModeSchedule 从当前相位展开 [t0, t0+horizon] 的绝对时刻切换表
//
// ModeSchedule 约定：eventTimes 比 modeSequence 少 1。
// 相邻模式相同时不插入切换点（避免空开关）。
//

#pragma once

#include <ocs2_core/reference/ModeSchedule.h>

#include "ocs2_switched_model_interface/core/SwitchedModel.h"
#include "ocs2_switched_model_interface/logic/Gait.h"

namespace switched_model {

/**
 * 取序列中的下一个步态。已经是最后一个则返回自身（重复末尾）。
 * Selects the next gait from iterators. Repeating the final gait when the final gait is reached.
 * @tparam GaitIt : Gait iterator
 * @param currentGait : iterator pointing to the current gait
 * @param pastTheEndGait : iterator pointing part the end of the last gait to be considered. (e.g. obtained from vector::end())
 * @return next gait in the sequence
 */
template <typename GaitIt>
GaitIt nextGait(GaitIt currentGait, GaitIt pastTheEndGait) {
  GaitIt nextGait = currentGait + 1;
  if (nextGait == pastTheEndGait) {
    return currentGait;
  } else {
    return nextGait;
  }
}

/**
 * 把相位向前推进 dt 秒。跨过周期末尾时从下一个 Gait 的 phase=0 继续。
 * Recursively progresses to the next gait in a sequence while keeping track of the phase variable.
 * When the final gait is reached, it is repeated as long as required by the specified dt.
 *
 * @tparam GaitIt : Gait iterator
 * @param phase : phase variable in the current gait.
 * @param dt : time to progress in the gait sequence
 * @param currentGait : iterator pointing to the current gait
 * @param pastTheEndGait : iterator pointing part the end of the last gait to be considered. (e.g. obtained from vector::end())
 * @return {phase in new gait, iterator to newly active gait.
 */
template <typename GaitIt>
std::pair<scalar_t, GaitIt> advancePhase(scalar_t phase, scalar_t dt, GaitIt currentGait, GaitIt pastTheEndGait) {
  assert(isValidPhase(phase));
  assert(dt >= 0);

  // Phase change within current gait
  scalar_t dphase = dt / currentGait->duration;

  if (phase + dphase < 1.0) {  // Advance within current gait
    phase += dphase;
    return {phase, currentGait};
  } else {  // Advance to next gait
    const scalar_t dtRemaining = std::max(dt - timeLeftInGait(phase, *currentGait), 0.0);
    const GaitIt nexGait = nextGait(currentGait, pastTheEndGait);
    // Recurse by setting the phase to the beginning of the next phase
    return advancePhase(0.0, dtRemaining, nexGait, pastTheEndGait);
  }
}

/** 从当前相位展开 [t0, t0+timeHorizon] 的 ModeSchedule。末尾步态不够长会循环。 */
template <typename GaitIt>
ocs2::ModeSchedule getModeSchedule(scalar_t phase, scalar_t t0, scalar_t timeHorizon, GaitIt currentGait, GaitIt pastTheEndGait) {
  assert(isValidPhase(phase));

  // Initialize with the current mode
  std::vector<scalar_t> evenTimes = {};
  std::vector<size_t> modeSchedule = {getModeFromPhase(phase, *currentGait)};

  const scalar_t tend = t0 + timeHorizon;
  scalar_t t = t0;
  while (t < tend) {
    scalar_t dt = timeLeftInMode(phase, *currentGait);
    t += dt;
    if (t < tend) {  // Next event is within horizon: Add the event time and advance the phase to that event
      std::tie(phase, currentGait) = advancePhase(phase, dt, currentGait, pastTheEndGait);
      size_t mode = getModeFromPhase(phase, *currentGait);
      if (mode != modeSchedule.back()) {  // Only add the mode if it is a switch w.r.t the last mode.
        evenTimes.push_back(t);
        modeSchedule.push_back(mode);
      }
    }
  }
  return {evenTimes, modeSchedule};
}

}  // namespace switched_model
