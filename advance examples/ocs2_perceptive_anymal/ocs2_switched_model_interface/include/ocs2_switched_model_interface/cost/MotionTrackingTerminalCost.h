//
// Created by rgrandia on 10.03.22.
//
// 终端代价：在 24 维 switched-model 状态上做二次型
//   Φ = ½ (x - x_ref)ᵀ Q (x - x_ref)
//
// 注意：这不是 MotionTrackingCost 那组 72 维 CostElements。
// x_ref 来自 precomputation.getStateReference()（摆动规划改过关节角之后的状态）。
// 只依赖状态，不看 input。
//

#pragma once

#include <ocs2_core/cost/StateCost.h>

#include "ocs2_switched_model_interface/foot_planner/SwingTrajectoryPlanner.h"

namespace switched_model {
    /**
     * 地平线末端的状态二次跟踪。状态是 [euler, p_world, ω_base, v_base, q]，不是足端笛卡尔量。
     */
    class MotionTrackingTerminalCost final : public ocs2::StateCost {
    public:
        /** @param Q 24×24 状态权重。通常只给机身/关节对角项。 */
        explicit MotionTrackingTerminalCost(matrix_t Q);

        ~MotionTrackingTerminalCost() override = default;

        MotionTrackingTerminalCost *clone() const override;

        /** Get cost term value */
        scalar_t getValue(scalar_t time, const vector_t &state, const ocs2::TargetTrajectories &targetTrajectories,
                          const ocs2::PreComputation &preComputation) const;

        /** Get cost term quadratic approximation */
        ScalarFunctionQuadraticApproximation getQuadraticApproximation(scalar_t time, const vector_t &state,
                                                                       const ocs2::TargetTrajectories &
                                                                       targetTrajectories,
                                                                       const ocs2::PreComputation &preComputation)
        const;

    private:
        MotionTrackingTerminalCost(const MotionTrackingTerminalCost &other);

        vector_t getStateDeviation(const vector_t &state, const ocs2::PreComputation &preComputation) const;

        matrix_t Q_;  ///< 终端状态二次权重
    };
} // namespace switched_model
