/*
 * 终端状态二次跟踪：½ (x - x_ref)ᵀ Q (x - x_ref)。
 * x_ref 是 24 维 switched-model 状态，不是 CostElements。
 */

#include "ocs2_switched_model_interface/cost/MotionTrackingTerminalCost.h"

#include "ocs2_switched_model_interface/core/SwitchedModelPrecomputation.h"

namespace switched_model {
    MotionTrackingTerminalCost::MotionTrackingTerminalCost(matrix_t Q) : Q_(std::move(Q)) {
    }

    MotionTrackingTerminalCost *MotionTrackingTerminalCost::clone() const {
        return new MotionTrackingTerminalCost(*this);
    }

    MotionTrackingTerminalCost::MotionTrackingTerminalCost(const MotionTrackingTerminalCost &other) : Q_(other.Q_) {
    }

    scalar_t MotionTrackingTerminalCost::getValue(scalar_t time, const vector_t &state,
                                                  const ocs2::TargetTrajectories &targetTrajectories,
                                                  const ocs2::PreComputation &preComputation) const {
        const vector_t xDeviation = getStateDeviation(state, preComputation);
        return 0.5 * xDeviation.dot(Q_ * xDeviation);
    }

    ScalarFunctionQuadraticApproximation MotionTrackingTerminalCost::getQuadraticApproximation(
        scalar_t time, const vector_t &state, const ocs2::TargetTrajectories &targetTrajectories,
        const ocs2::PreComputation &preComputation) const {
        const vector_t xDeviation = getStateDeviation(state, preComputation);

        ScalarFunctionQuadraticApproximation Phi;
        Phi.dfdxx = Q_;
        Phi.dfdx.noalias() = Q_ * xDeviation;
        Phi.f = 0.5 * xDeviation.dot(Phi.dfdx);
        return Phi;
    }

    vector_t MotionTrackingTerminalCost::getStateDeviation(const vector_t &state,
                                                           const ocs2::PreComputation &preComputation) const {
        const auto &switchedModelPreComp = ocs2::cast<SwitchedModelPreComputation>(preComputation);
        // 参考由摆动规划写进 precomputation，可能已经用 IK 改过关节。
        return state - switchedModelPreComp.getStateReference();
    }
} // namespace switched_model
