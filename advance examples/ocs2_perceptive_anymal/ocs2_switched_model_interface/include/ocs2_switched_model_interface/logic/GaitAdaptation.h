/*
 * GaitAdaptation.h
 *
 *  Created on: Jun 4, 2020
 *      Author: Marko Bjelonic
 *
 * 在线步态适配。目前真正启用的策略只有提前触地（EarlyContact）：
 * 某腿计划还在摆动、但测量已经着地，并且距离计划触地不到 earlyTouchDownTimeWindow，
 * 就把从现在到下一次计划着地之间的模式都改成该腿着地。
 *
 * 其它三种“计划 vs 测量”组合目前返回 None，占位给未来的延迟离地等策略。
 * hasLiftedSinceLastContact_ 防止还没离地就把下一次触地提前。
 */

#pragma once

#include <ocs2_switched_model_interface/logic/Gait.h>
#include <ocs2_switched_model_interface/logic/GaitSchedule.h>

namespace switched_model {
    struct GaitAdaptationSettings {
        scalar_t earlyTouchDownTimeWindow = 0.1;  ///< 距计划触地少于此秒数才允许提前着地
    };

    /** 在线步态适配。目前只实现提前触地。 */
    class GaitAdaptation {
    public:
        /** @param measuredContactFlags 构造时传入即可，真正用的是每次 advance() 的测量值 */
        GaitAdaptation(const GaitAdaptationSettings &settings, const contact_flag_t &measuredContactFlags);

        /** 根据测量接触更新 GaitSchedule（目前只有提前触地） */
        void advance(GaitSchedule &gaitSchedule, const contact_flag_t &measuredContactFlags, scalar_t dt);

    private:
        /// Update measured liftoff information
        void advanceLiftoffTracking(const contact_flag_t &desiredContactFlags,
                                    const contact_flag_t &measuredContactFlags);

        /// Update next touchdown and liftoff information
        void advanceSwingEvents(const GaitSchedule &gaitSchedule);

        enum class ScheduledAdaptation { None, EarlyContact };

        static bool isEarlyContact(ScheduledAdaptation adaptation) {
            return adaptation == ScheduledAdaptation::EarlyContact;
        }

        /**
         * 每条腿看“计划着地 vs 测量着地”决定策略。
         * Determines the gait adaptation strategy per leg.
         * @param desiredContactFlags : true = this leg was planned to be in contact, false = this was planned to be in swing.
         * @param measuredContactFlags : true = this leg is measured to be in contact, false = this leg is measured to be in swing.
         * @return Scheduled adaptation enum per leg.
         */
        feet_array_t<ScheduledAdaptation> advanceLegStrategies(const contact_flag_t &desiredContactFlags,
                                                               const contact_flag_t &measuredContactFlags);

        ScheduledAdaptation desiredContactMeasuredContact();

        ScheduledAdaptation desiredContactMeasuredMotion();

        ScheduledAdaptation desiredMotionMeasuredContact(size_t leg);

        ScheduledAdaptation desiredMotionMeasuredMotion();

        void applyAdaptation(GaitSchedule &gaitSchedule, const feet_array_t<ScheduledAdaptation> &scheduledAdaptations);

        /// Planned event timing relative to the current time (before applying the gait adaptation).
        feet_array_t<scalar_t> timeUntilNextTouchDownPerLeg_;
        feet_array_t<scalar_t> timeUntilNextLiftOffPerLeg_;

        feet_array_t<bool> hasLiftedSinceLastContact_;

        GaitAdaptationSettings settings_;
    };

    /**
     * 把 earlyTouchDown 为 true 的腿，从当前模式起到下一次计划着地之间全部改成着地。
     * 可能改当前 Gait，也可能跨到 nextGait。
     * Removes the first swing phase for all legs flagged with earlyTouchdown
     */
    std::function<void(scalar_t &currentPhase, Gait &currentGait, scalar_t currTime, Gait &nextGait)>
    earlyTouchDownAdaptation(const feet_array_t<bool> &earlyTouchDownPerLeg);

    /** 从 startModeIdx 起，该腿下一次达到指定着地状态的模式下标；找不到则返回 modeSequence.size() */
    int getModeIndexOfNextContactStateOfLeg(bool contact, int startModeIdx, size_t leg, const Gait &gait);

    /** 把 [startModeIdx, lastModeIdx] 闭区间内该腿的着地标志改成 contact，并写回 mode 号 */
    void setContactStateOfLegBetweenModes(bool contact, int startModeIdx, int lastModeIdx, size_t leg, Gait &gait);
} // namespace switched_model
