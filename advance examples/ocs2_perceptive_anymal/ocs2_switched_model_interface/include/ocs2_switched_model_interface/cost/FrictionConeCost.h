//
// Created by rgrandia on 22.09.21.
//
// 摩擦锥软约束：把 friction_cone::h(F_terrain)>=0 变成惩罚代价。
//
// 只对当前接触的腿累加。力从机体系转到地形系后再代入锥公式。
// 这不是硬约束：求解器可以短暂越出锥，由 PenaltyBase（通常 RelaxedBarrier）拉回来。
//
// 专门实现而不是套通用 SoftConstraint，是为了利用稀疏性：
// 每条腿只影响姿态 3 维和该腿 3 维力，Hessian 按腿填块。
// isActive()：只要有一只支撑腿就为 true。
//

#pragma once

#include <ocs2_core/cost/StateInputCost.h>
#include <ocs2_core/penalties/penalties/PenaltyBase.h>

#include "ocs2_switched_model_interface/constraint/FrictionConeConstraint.h"
#include "ocs2_switched_model_interface/core/SwitchedModel.h"

namespace switched_model {
    /**
     * 支撑腿摩擦锥的软化代价。锥本身在地形系，input 力在机体系。
     *
     * Implements the conversion of the friction cone constraint of all legs into a penalty cost.
     * This is a specialization of the soft-constraint wrapping in ocs2. Here we can exploit the sparsity of the particular constraint.
     */
    class FrictionConeCost final : public ocs2::StateInputCost {
    public:
        /**
         * @param config 摩擦锥 μ / 正则化等，见 friction_cone::Config
         * @param modeScheduleManager 用来判断有没有支撑腿
         * @param penaltyFunction 作用在 h 上的惩罚，所有权转移
         */
        FrictionConeCost(friction_cone::Config config, const SwitchedModelModeScheduleManager &modeScheduleManager,
                         std::unique_ptr<ocs2::PenaltyBase> penaltyFunction);

        FrictionConeCost *clone() const override;

        bool isActive(scalar_t time) const override;

        scalar_t getValue(scalar_t time, const vector_t &state, const vector_t &input,
                          const ocs2::TargetTrajectories &targetTrajectories,
                          const ocs2::PreComputation &preComp) const override;

        ScalarFunctionQuadraticApproximation getQuadraticApproximation(scalar_t time, const vector_t &state,
                                                                       const vector_t &input,
                                                                       const ocs2::TargetTrajectories &
                                                                       targetTrajectories,
                                                                       const ocs2::PreComputation &preComp)
        const override;

    private:
        FrictionConeCost(const FrictionConeCost &rhs);

        friction_cone::Config config_;
        const SwitchedModelModeScheduleManager *modeScheduleManager_;
        std::unique_ptr<ocs2::PenaltyBase> penalty_;
    };
} // namespace switched_model
