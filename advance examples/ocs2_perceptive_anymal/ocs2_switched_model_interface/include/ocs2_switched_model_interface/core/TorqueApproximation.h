//
// Created by rgrandia on 08.12.21.
//
// 关节力矩的静力学近似：τ = −J_v^T λ，忽略腿惯性。
//
// J_v 是单腿雅可比下 3 行（机体系线速度部分），λ 是该腿机体系接触力。
// 输出 12 维，每腿 3 个关节力矩，顺序 LF-RF-LH-RH × [HAA, HFE, KFE]。
// 摆动腿若 λ=0 则对应力矩也为 0。
//

#pragma once

#include "ocs2_switched_model_interface/core/KinematicsModelBase.h"
#include "ocs2_switched_model_interface/core/SwitchedModel.h"

namespace switched_model {
    /**
     * 忽略腿动力学，用 τ = −J(q)^T F 近似关节力矩。F 在机体系。
     * Approximate joint torques with J(q)^T F, i.e. neglecting leg dynamics.
     */
    template<typename SCALAR_T>
    joint_coordinate_s_t<SCALAR_T> torqueApproximation(const joint_coordinate_s_t<SCALAR_T> &jointPositions,
                                                       const feet_array_t<vector3_s_t<SCALAR_T> > &contactForcesInBase,
                                                       const KinematicsModelBase<SCALAR_T> &kinematics);

    // Explicit instantiations
    extern template joint_coordinate_s_t<scalar_t> torqueApproximation<scalar_t>(
        const joint_coordinate_s_t<scalar_t> &jointPositions,
        const feet_array_t<vector3_s_t<scalar_t> > &contactForcesInBase,
        const KinematicsModelBase<scalar_t> &kinematics);

    extern template joint_coordinate_s_t<ad_scalar_t> torqueApproximation<ad_scalar_t>(
        const joint_coordinate_s_t<ad_scalar_t> &jointPositions,
        const feet_array_t<vector3_s_t<ad_scalar_t> > &contactForcesInBase,
        const KinematicsModelBase<ad_scalar_t> &kinematics);
} // namespace switched_model
