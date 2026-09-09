//
// ModeSequenceTemplate.h
//
// 给人看的周期模板：绝对切换时刻（秒）+ 模式序列。
// switchingTimes 长度比 modeSequence 多 1；toGait() 把中间时刻归一化到 (0,1)。
//

#pragma once

#include <ocs2_core/reference/ModeSchedule.h>

#include <iostream>
#include <ocs2_msgs/msg/mode_schedule.hpp>
#include <vector>

#include "ocs2_switched_model_interface/core/MotionPhaseDefinition.h"
#include "ocs2_switched_model_interface/core/SwitchedModel.h"
#include "ocs2_switched_model_interface/logic/Gait.h"

namespace switched_model {

/**
 * 给人看、给键盘 / gait.info 用的周期模板：绝对切换时刻 + 模式序列。
 *
 * switchingTimes 长度 N+1：第一个必须是 0，最后一个是周期时长 T（秒）。
 * modeSequence  长度 N：sys_i 在 [t_i, t_{i+1}) 内激活。
 *
 * 与 Gait 的差别：Gait 用归一化相位 (0,1)，本结构用秒。
 * toGait() 会丢掉两端的 0 和 T，把中间时刻除以 T 变成 eventPhases。
 *
 * ModeSequenceTemplate describes a periodic sequence of modes. It is defined by
 * - switching times (size N+1), where the first time is 0, and the last time
 * denotes the period of the cycle
 * - modeSequence (size N), indicating the mode between the switching times.
 */
struct ModeSequenceTemplate {
  /**
   * 构造时要求 N > 0，且 switchingTimes.size() == modeSequence.size() + 1。
   * Constructor for a ModeSequenceTemplate. The number of modes must be greater
   * than zero (N > 0)
   * @param [in] switchingTimesInput : switching times of size N + 1
   * @param [in] modeSequenceInput : mode sequence of size N
   */
  ModeSequenceTemplate(std::vector<scalar_t> switchingTimesInput,
                       std::vector<size_t> modeSequenceInput)
      : switchingTimes(std::move(switchingTimesInput)),
        modeSequence(std::move(modeSequenceInput)) {
    assert(!modeSequence.empty());
    assert(switchingTimes.size() == modeSequence.size() + 1);
  }

  /**
   * 绝对时刻 [t_0=0, t_1, .., t_n, t_(n+1)=T]，T 是周期时长。
   * Defined as [t_0=0, t_1, .., t_n, t_(n+1)=T], where T is the overall
   * duration of the template logic. t_1 to t_n are the event moments.
   */
  std::vector<scalar_t> switchingTimes;

  /**
   * 模式 [sys_0, ..., sys_{N-1}]，sys_i 在 [t_i, t_{i+1}) 激活。值为 0–15。
   * Defined as [sys_0, sys_n], are the switching systems IDs. Here sys_i is
   * active in period [t_i, t_(i+1)]
   */
  std::vector<size_t> modeSequence;
};

/** Swap two modeSequence templates */
inline void swap(ModeSequenceTemplate& lh, ModeSequenceTemplate& rh) {
  lh.switchingTimes.swap(rh.switchingTimes);
  lh.modeSequence.swap(rh.modeSequence);
}

/** Print the modeSequence template */
std::ostream& operator<<(std::ostream& stream,
                         const ModeSequenceTemplate& ModeSequenceTemplate);

/** 模板 → ROS ModeSchedule 消息（event_times = switchingTimes） */
ocs2_msgs::msg::ModeSchedule createModeSequenceTemplateMsg(
    const ModeSequenceTemplate& ModeSequenceTemplate);

/** ROS 消息 → 模板。消息的 event_times 被当成 switchingTimes。 */
ModeSequenceTemplate readModeSequenceTemplateMsg(
    const ocs2_msgs::msg::ModeSchedule& modeScheduleMsg);

/** 模板 → Gait：T = 末时刻 − 首时刻，中间时刻归一化到 (0,1) */
Gait toGait(const ModeSequenceTemplate& ModeSequenceTemplate);

/**
 * 从 Boost INFO 读一个命名模板。modeSequence 写的是名字（"STANCE"），会转成 0–15。
 * Load a modeSequence template from file.  The template needs to be declared
 * as:
 *
 * topicName
 * {
 *   modeSequence
 *   {
 *     [0]     mode0
 *     [1]     mode1
 *   }
 *   switchingTimes
 *   {
 *     [0]     0.0
 *     [1]     t1
 *     [2]     T
 *   }
 * }
 */
ModeSequenceTemplate loadModeSequenceTemplate(const std::string& filename,
                                              const std::string& topicName,
                                              bool verbose = true);

/**
 * 从文件读一段非周期 ModeSchedule（eventTimes + modeSequence），不是模板。
 * Load a mode schedule template from file.  The schedule needs to be declared
 * as:
 *
 * topicName
 * {
 *   modeSequence
 *   {
 *     [0]     mode0
 *     [1]     mode1
 *     [2]     mode2
 *   }
 *   eventTimes
 *   {
 *     [0]     t0
 *     [1]     t1
 *   }
 * }
 */
ocs2::ModeSchedule loadModeSchedule(const std::string& filename,
                                    const std::string& topicName, bool verbose);

}  // namespace switched_model
