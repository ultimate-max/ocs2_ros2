//
// Created by rgrandia on 26.07.21.
//
// 关节力矩限幅软约束。
//
// 力矩 τ 不是决策变量，由 precomputation 从接触力 + 关节角近似出来。
// 双边不等式：
//   -τ_lim(j) < τ(j) < τ_lim(j)
// 即两个松弛屏障：h_upper = τ_lim - τ，h_lower = τ_lim + τ。
// 某关节不想限幅时把 τ_lim 设成很大的数（例如 1e30）。
//
// offset_ 把名义力矩处的代价值补到接近 0，避免“限幅极宽时代价是一个大负数”。
// Hessian 利用稀疏性：每条腿只填对应 3 个关节和 3 个接触力。
//

#pragma once

#include <ocs2_core/cost/StateInputCost.h>
#include <ocs2_core/penalties/Penalties.h>

#include "ocs2_switched_model_interface/core/SwitchedModel.h"

namespace switched_model {
    /**
     * 关节力矩双边软限幅。τ 来自 precomputation，不是 input 里的关节速度。
     *
     * Implements the a penalty cost to keep the joints within upper and lower bounds. Unbounded joints are specified through a high numeric
     * value e.g. +-1e30:
     *
     * -torqueLimits(j) < torque(j) < torqueLimits(j), for all joints j
     *
     * Implementing this penalty directly as a cost allows us to take advantage of the sparsity of these constraints that target
     * individual entries of the state with a double sided penalty.
     */
    class TorqueLimitsSoftConstraint final : public ocs2::StateInputCost {
    public:
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW

        /**
         * @param torqueLimits 每关节力矩上限（对称限幅）
         * @param settings RelaxedBarrier 参数
         * @param nominalTorques 用来算 offset_ 的名义力矩（通常是站立重力补偿）
         */
        TorqueLimitsSoftConstraint(const joint_coordinate_t &torqueLimits, ocs2::RelaxedBarrierPenalty::Config settings,
                                   const joint_coordinate_t &nominalTorques);

        TorqueLimitsSoftConstraint *clone() const override { return new TorqueLimitsSoftConstraint(*this); }

        scalar_t getValue(scalar_t time, const vector_t &state, const vector_t &input,
                          const ocs2::TargetTrajectories &targetTrajectories,
                          const ocs2::PreComputation &preComp) const override;

        ScalarFunctionQuadraticApproximation getQuadraticApproximation(scalar_t time, const vector_t &state,
                                                                       const vector_t &input,
                                                                       const ocs2::TargetTrajectories &
                                                                       targetTrajectories,
                                                                       const ocs2::PreComputation &preComp)
        const override;

        /** 直接对 τ 求代价，测试或内部用。 */
        scalar_t getValue(const joint_coordinate_t &jointTorques) const;

        /** 已知 dτ/dx、dτ/du 时的二次近似。 */
        ScalarFunctionQuadraticApproximation getQuadraticApproximation(
            const VectorFunctionLinearApproximation &jointTorquesDerivative) const;

    private:
        TorqueLimitsSoftConstraint(const TorqueLimitsSoftConstraint &rhs);

        std::unique_ptr<ocs2::RelaxedBarrierPenalty> jointTorquePenalty_;
        joint_coordinate_t torqueLimits_;
        scalar_t offset_;
    };
} // namespace switched_model
