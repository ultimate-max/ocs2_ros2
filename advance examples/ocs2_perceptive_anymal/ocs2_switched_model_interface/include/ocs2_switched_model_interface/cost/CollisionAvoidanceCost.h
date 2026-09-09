//
// Created by rgrandia on 26.06.20.
//
// 碰撞回避软约束：碰撞球相对 SDF 的间隙。
//
// 对每个激活的碰撞球（origin 系球心 + 半径）：
//   h = sdf(p) - radius  >= 0
// sdf>0 表示在障碍/地面外侧。RelaxedBarrier 惩罚 h 变负。
//
// 没有 SDF（getSignedDistanceField()==nullptr）时代价为 0。
// 二次近似里 A = ∇sdfᵀ，Gauss-Newton 同样丢掉 SDF 二阶导。
// 这是 StateCost，不直接看 input。
//

#pragma once

#include <ocs2_core/cost/StateCost.h>
#include <ocs2_core/penalties/Penalties.h>

#include "ocs2_switched_model_interface/core/SwitchedModel.h"

namespace switched_model {
    /**
     * SDF 碰撞回避软约束。球心在 origin 系；h = sdf - r。
     *
     * Implements the collision avoidance penalty function for all collision spheres given by the precomputation.
     * Uses a Gauss-Newton approximation to generate a positive semi-definite cost Hessian w.r.t. state.
     */
    class CollisionAvoidanceCost final : public ocs2::StateCost {
    public:
        CollisionAvoidanceCost(ocs2::RelaxedBarrierPenalty::Config settings);

        CollisionAvoidanceCost *clone() const override;

        scalar_t getValue(scalar_t time, const vector_t &state, const ocs2::TargetTrajectories &targetTrajectories,
                          const ocs2::PreComputation &preComp) const override;

        ScalarFunctionQuadraticApproximation getQuadraticApproximation(scalar_t time, const vector_t &state,
                                                                       const ocs2::TargetTrajectories &
                                                                       targetTrajectories,
                                                                       const ocs2::PreComputation &preComp)
        const override;

    private:
        CollisionAvoidanceCost(const CollisionAvoidanceCost &rhs);

        std::unique_ptr<ocs2::RelaxedBarrierPenalty> penalty_;
    };
} // namespace switched_model
