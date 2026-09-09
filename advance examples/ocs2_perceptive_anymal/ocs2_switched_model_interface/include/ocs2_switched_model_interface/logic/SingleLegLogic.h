//
// Created by rgrandia on 27.04.20.
//
// 把全身 ModeSchedule 拆成每条腿自己的着地时间段。
//
// ContactTiming.start / end：
//   有限值 = 触地 / 离地时刻
//   NaN    = 这段接触在区间边界外（一开始就着地，或一直着地到地平线外）
//
// 空的 timings 向量 = 整段都在摆动。
// eventTimes.size() + 1 == contactFlags.size()，与 OCS2 ModeSchedule 一致。
//

#pragma once

#include <ocs2_core/reference/ModeSchedule.h>

#include "ocs2_switched_model_interface/core/SwitchedModel.h"

namespace switched_model {

struct ContactTiming {
  scalar_t start;  ///< 触地时刻；NaN = 区间开始时已经着地
  scalar_t end;    ///< 离地时刻；NaN = 区间结束时仍着地
};

/** 用作“未知时刻”的哨兵 */
inline scalar_t timingNaN() {
  return std::numeric_limits<scalar_t>::quiet_NaN();
}

inline bool hasStartTime(const ContactTiming& timing) {
  return !std::isnan(timing.start);
}
inline bool hasEndTime(const ContactTiming& timing) {
  return !std::isnan(timing.end);
}
inline bool startsWithSwingPhase(const std::vector<ContactTiming>& timings) {
  return timings.empty() || hasStartTime(timings.front());
}
inline bool startsWithStancePhase(const std::vector<ContactTiming>& timings) {
  return !startsWithSwingPhase(timings);
}
inline bool endsWithSwingPhase(const std::vector<ContactTiming>& timings) {
  return timings.empty() || hasEndTime(timings.back());
}
inline bool endsWithStancePhase(const std::vector<ContactTiming>& timings) {
  return !endsWithSwingPhase(timings);
}

inline bool touchesDownAtLeastOnce(const std::vector<ContactTiming>& timings) {
  return std::any_of(timings.begin(), timings.end(), [](const ContactTiming& timing) { return hasStartTime(timing); });
}

inline bool liftsOffAtLeastOnce(const std::vector<ContactTiming>& timings) {
  return !timings.empty() && hasEndTime(timings.front());
}

/** 四条腿各自的接触时间段，顺序 LF, RF, LH, RH */
feet_array_t<std::vector<ContactTiming>> extractContactTimingsPerLeg(const ocs2::ModeSchedule& modeSchedule);

/** 当前时刻之后下一次离地。没有则返回 NaN */
scalar_t getTimeOfNextLiftOff(scalar_t currentTime, const std::vector<ContactTiming>& contactTimings);

/** 当前时刻之后下一次触地。没有则返回 NaN */
scalar_t getTimeOfNextTouchDown(scalar_t currentTime, const std::vector<ContactTiming>& contactTimings);

/**
 * 从 eventTimes + 每相位接触标志提取 {start, end}。相邻接触相会合并且只记一段。
 * 摆动相隐含在 end[i] < start[i+1] 的空隙里。
 * Get {startTime, endTime} for all contact phases. Swingphases are always implied in between: endTime[i] < startTime[i+1]
 * times are NaN if they cannot be identified at the boundaries
 * Vector is empty if there are no contact phases
 */
std::vector<ContactTiming> extractContactTimings(const std::vector<scalar_t>& eventTimes, const std::vector<bool>& contactFlags);

/**
 * 模式序列 → 每条腿一条 bool 序列。contactFlagStock[leg][phase]。
 * Extracts for each leg the contact sequence over the motion phase sequence.
 * @param modeSequence : Sequence of contact modes.
 * @return Sequence of contact flags per leg.
 */
feet_array_t<std::vector<bool>> extractContactFlags(const std::vector<size_t>& modeSequence);

}  // namespace switched_model
