//
// Created by rgrandia on 26.06.20.
//
// 落足软约束：把足端留在凸地形多边形内部。
//
// 硬不等式是世界系里的
//   A * p_foot_origin + b >= 0
// A、b 由 StancePhase 从 ConvexTerrain 边界生成（可带 terrainMargin 内缩）。
// 摆动腿 precomp 里没有这块矩阵，本代价对该腿为 0。
//
// 用 RelaxedBarrierPenalty 把 h>=0 变成代价（软约束，不是硬约束）。
// Hessian 走 Gauss-Newton：只用 dh/dx，丢掉足端运动学的二阶项，保证半正定。
//

#pragma once

#include <ocs2_core/cost/StateCost.h>
#include <ocs2_core/penalties/Penalties.h>

#include "ocs2_switched_model_interface/core/SwitchedModel.h"

namespace switched_model {
    /**
     * 凸落足域软约束。足端位置在 origin/世界系；barrier 惩罚多边形外面。
     *
     * Implements footplacement penalty function for a provided polygon.
     * Uses a Gauss-Newton approximation to generate a positive semi-definite cost Hessian w.r.t. state.
     */
    class FootPlacementCost final : public ocs2::StateCost {
    public:
        /** @param settings RelaxedBarrier 的 μ、δ。 */
        FootPlacementCost(ocs2::RelaxedBarrierPenalty::Config settings);

        FootPlacementCost *clone() const override;

        scalar_t getValue(scalar_t time, const vector_t &state, const ocs2::TargetTrajectories &targetTrajectories,
                          const ocs2::PreComputation &preComp) const override;

        ScalarFunctionQuadraticApproximation getQuadraticApproximation(scalar_t time, const vector_t &state,
                                                                       const ocs2::TargetTrajectories &
                                                                       targetTrajectories,
                                                                       const ocs2::PreComputation &preComp)
        const override;

    private:
        FootPlacementCost(const FootPlacementCost &rhs);

        std::unique_ptr<ocs2::RelaxedBarrierPenalty> polygonPenalty_;
    };
} // namespace switched_model
