//
// Created by rgrandia on 15.03.20.
//
// 运行时的步态队列：当前时间、当前相位、一串待执行的 Gait。
//
// 时间只能向前走（advanceToTime）。队列末尾的 Gait 会隐式循环，
// 直到被 setGait* 显式截断。
//
// 插入策略：
//   setNextGait / setGaitSequenceAfterCurrentGait
//       当前周期跑完再接新的
//   setGaitAtTime / setGaitSequenceAtTime
//       在指定时刻切开，当前 Gait 被缩短，之后的全部丢掉
//   setGaitAfterTime / setGaitSequenceAfterTime
//       等到指定时刻所在周期结束再接，不改周期时长
//
// adaptCurrentGait 给提前触地等在线修改用，保证队列里至少有 3 个 Gait，
// 以免改到“名义步态”那一份。
//

#pragma once

#include <deque>
#include <vector>

#include <ocs2_core/reference/ModeSchedule.h>

#include "ocs2_switched_model_interface/core/SwitchedModel.h"
#include "ocs2_switched_model_interface/logic/Gait.h"

namespace switched_model {

class GaitSchedule {
 public:
  using GaitSequence = std::vector<Gait>;
  /** @param time 调度器起始时刻，通常等于 MPC 启动时间 */
  GaitSchedule(scalar_t time, Gait gait);

  /** 把调度推到指定时刻。time 必须 ≥ 上次调用，否则直接返回。 */
  void advanceToTime(scalar_t time);

  /** 当前周期结束后接一个新步态，丢掉队列里更后面的。 */
  void setNextGait(const Gait& gait);

  /** Adds sequence of gaits after completing the current gait */
  void setGaitSequenceAfterCurrentGait(const GaitSequence& gaitSequence);

  /**
   * 在指定时刻插入步态：当时激活的 Gait 被缩短到该时刻结束，其后全部删除。
   * Adds a gait at a specified time. The gait originally active at that time is shrunk in duration to make the new gait fit. Gaits after
   * that time are removed
   */
  void setGaitAtTime(const Gait& gait, scalar_t time);

  /** Adds schedule of gaits at a specified time. The gait originally active at that time is shrunk in duration to make the new gait fit.
   * Gaits after that time are removed */
  void setGaitSequenceAtTime(const GaitSequence& gaitSequence, scalar_t time);

  /** 等到指定时刻之后的第一个周期边界再插入，不改已有周期时长。 */
  void setGaitAfterTime(const Gait& gait, scalar_t time);

  /** Adds a gait sequence  at the first opportunity after the specified time. Does not adapt gait cycle durations */
  void setGaitSequenceAfterTime(const GaitSequence& gaitSequence, scalar_t time);

  /**
   * 用回调改当前相位 / 当前 Gait / 下一个 Gait。队列不足 3 个时先复制末尾。
   * Applies the provided function to the current gait. The function can adapt the current phase and gait. If the current gait is the last
   * scheduled gait, it is repeated before adaptation
   */
  void adaptCurrentGait(
      const std::function<void(scalar_t& currentPhase, Gait& currentGait, scalar_t currTime, Gait& nextGait)>& gaitAdaptor);

  /** 从当前时刻起、长度为 timeHorizon 的 ModeSchedule（绝对时间） */
  ocs2::ModeSchedule getModeSchedule(scalar_t timeHorizon) const;

  /** Gets the currently active gait */
  const Gait& getCurrentGait() const { return gaitSchedule_.front(); }

  /** 当前 Gait 内的相位，[0, 1) */
  scalar_t getCurrentPhase() const { return phase_; }

  /** 调度器内部时钟，与 MPC 时间对齐 */
  scalar_t getCurrentTime() const { return time_; }

  /** 当前相位对应的接触模式 0–15 */
  size_t getCurrentMode() const { return getModeFromPhase(getCurrentPhase(), getCurrentGait()); }

  /** Returns time until current gait ends a cycle */
  scalar_t timeLeftInCurrentGait() const { return timeLeftInGait(getCurrentPhase(), getCurrentGait()); }

 private:
  /** Makes the implicit looping of the last gait explicit until the specified time */
  void rolloutGaitScheduleTillTime(scalar_t time);

  scalar_t time_;
  scalar_t phase_;
  std::deque<Gait> gaitSchedule_;
};

/** 地平线内所有模式都是 STANCE（15） */
bool isStandingDuringTimeHorizon(scalar_t timeHorizon, const GaitSchedule& gaitSchedule);

/** 当前 Gait 的所有模式都是 STANCE（15） */
bool isStanding(const GaitSchedule& gaitSchedule);

}  // namespace switched_model
