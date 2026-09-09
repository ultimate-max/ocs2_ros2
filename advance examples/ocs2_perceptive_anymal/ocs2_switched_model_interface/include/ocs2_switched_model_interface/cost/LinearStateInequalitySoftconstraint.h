//
// Created by rgrandia on 26.07.21.
//
// 任务空间线性不等式的软约束工具：h = A * f(x) + b >= 0。
//
// f(x) 通常是 3 维笛卡尔量（足端位置、碰撞球心）。A 每行是一个半空间法向。
// 调用方往往已经把 h = A f + b 算好放进结构体；getValue() 只对 h 做惩罚，
// 二次近似才用 A 和 df/dx 组 Gauss-Newton Hessian：
//   dcost/dx ≈ (df/dx)ᵀ Aᵀ p'(h)
//   d²cost   ≈ (df/dx)ᵀ Aᵀ diag(p''(h)) A (df/dx)
// 丢掉了 d²f，所以 Hessian 半正定。
//
// FootPlacementCost / CollisionAvoidanceCost 都走这里。
//

#pragma once

#include <ocs2_switched_model_interface/core/SwitchedModel.h>

#include <ocs2_core/penalties/penalties/PenaltyBase.h>

namespace switched_model {
    /**
     * 多条半空间：A 是 N×3，h 是已经算好的 N 维残差（通常 = A f + b）。
     *
     * Linear inequality constraint in task space: A * f(x) + b >= 0
     * h(x) = A * f(x) + b
     * together with the penalty function to apply to this constraint
     */
    struct LinearStateInequalitySoftConstraint {
        Eigen::Matrix<scalar_t, -1, 3> A;  ///< 对 f 的线性映射，N×3
        vector_t h;                        ///< 约束残差，h>=0 为满足
        const ocs2::PenaltyBase *penalty;
    };

    /// 单条不等式。碰撞回避只用 SDF 一条：A = ∇sdfᵀ，h = sdf - r。
    struct SingleLinearStateInequalitySoftConstraint {
        Eigen::Matrix<scalar_t, 1, 3> A;
        scalar_t h;
        const ocs2::PenaltyBase *penalty;
    };

    scalar_t getValue(const LinearStateInequalitySoftConstraint &constraints, const vector_t &f);

    scalar_t getValue(const SingleLinearStateInequalitySoftConstraint &constraints, const vector_t &f);

    /** Gauss-Newton 二次近似。dfdx 是 f 对状态的雅可比（3×n 或 n 列）。 */
    ScalarFunctionQuadraticApproximation getQuadraticApproximation(
        const LinearStateInequalitySoftConstraint &constraints, const vector_t &f,
        const matrix_t &dfdx);

    ScalarFunctionQuadraticApproximation getQuadraticApproximation(
        const SingleLinearStateInequalitySoftConstraint &constraint,
        const vector_t &f, const matrix_t &dfdx);
} // namespace switched_model
