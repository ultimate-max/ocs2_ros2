/*
 * RosMsgConversions.h
 *
 *  Created on: Jul 7, 2020
 *      Author: Oliver Harley, Marko Bjelonic, Ruben Grandia
 *
 * Gait / GaitSequence ↔ ROS 2 消息。字段一一对应：
 *   duration, event_phases ∈ (0,1), mode_sequence（0–15 整数）
 *
 * fromMessage 会 assert(isValidGait)，非法步态在 Debug 下直接中断。
 * ScheduledGaitSequence 额外带一个绝对 start_time。
 */

#pragma once

#include <ocs2_core/reference/TargetTrajectories.h>
#include <ocs2_mpc/SystemObservation.h>
#include <ocs2_ros_interfaces/common/RosMsgConversions.h>

#include <ocs2_switched_model_msgs/msg/gait.hpp>
#include <ocs2_switched_model_msgs/msg/gait_sequence.hpp>
#include <ocs2_switched_model_msgs/msg/scheduled_gait_sequence.hpp>
#include <ocs2_switched_model_msgs/srv/trajectory_request.hpp>

#include "ocs2_switched_model_interface/logic/Gait.h"
#include "ocs2_switched_model_interface/logic/GaitSchedule.h"

namespace switched_model {
namespace ros_msg_conversions {

ocs2_switched_model_msgs::msg::Gait toMessage(const Gait& gait);
/** 消息 → Gait。Debug 下会检查 isValidGait。 */
Gait fromMessage(const ocs2_switched_model_msgs::msg::Gait& msg);

ocs2_switched_model_msgs::msg::GaitSequence toMessage(
    const GaitSchedule::GaitSequence& gaitSequence);
GaitSchedule::GaitSequence fromMessage(
    const ocs2_switched_model_msgs::msg::GaitSequence& msg);

/** 绝对开始时刻 + 步态序列 → ScheduledGaitSequence */
ocs2_switched_model_msgs::msg::ScheduledGaitSequence toMessage(
    scalar_t startTime, const GaitSchedule::GaitSequence& gaitSequence);
std::pair<scalar_t, GaitSchedule::GaitSequence> fromMessage(
    const ocs2_switched_model_msgs::msg::ScheduledGaitSequence& msg);

}  // namespace ros_msg_conversions
}  // namespace switched_model
