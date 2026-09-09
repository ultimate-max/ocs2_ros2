//
// Created by rgrandia on 04.06.21.
//
// 动力学里可在线改、但在一个 MPC 地平线内视为常数的参数：外力 + 外力矩。
//
// 6 维扁平向量布局（CppAD 参数通道）：
//   [0:3]  externalForceInOrigin   作用在机身上的外力，世界系
//   [3:6]  externalTorqueInBase    作用在机身上的外力矩，机体系
//
// getNumParameters() 必须在模型代码生成前固定，之后不能改维数。
//

#pragma once

#include "ocs2_switched_model_interface/core/SwitchedModel.h"

namespace switched_model {
    /**
     * 地平线内视为常数的动力学参数。
     * Parameters of the system dynamics (constant over the MPC horizon)
     */
    template<typename SCALAR_T>
    struct ComKinoSystemDynamicsParameters {
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW
        //! External forces on the base, expressed in the origin frame
        vector3_s_t<SCALAR_T> externalForceInOrigin = vector3_s_t<SCALAR_T>::Zero();
        //! External torques on the base, expressed in the base frame
        vector3_s_t<SCALAR_T> externalTorqueInBase = vector3_s_t<SCALAR_T>::Zero();

        /**
         * 扁平向量维数，固定为 6。模型生成后不可改。
         * Provides the number of parameters in this struct. Needs to be fixed before model generation and stay constant afterwards.
         */
        static size_t getNumParameters() { return 6; };

        /** Construct with default values */
        ComKinoSystemDynamicsParameters() = default;

        /** 从 6 维向量构造：[力_world(3), 力矩_base(3)] */
        explicit ComKinoSystemDynamicsParameters(const Eigen::Matrix<SCALAR_T, Eigen::Dynamic, 1> &parameterVector);

        /** 压成 6 维向量，顺序同上 */
        Eigen::Matrix<SCALAR_T, Eigen::Dynamic, 1> asVector() const;
    };

    //! Explicit instantiations
    extern template class ComKinoSystemDynamicsParameters<scalar_t>;
    extern template class ComKinoSystemDynamicsParameters<ad_scalar_t>;
} // namespace switched_model
