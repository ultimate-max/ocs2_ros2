//
// ComKinoSystemDynamicsAd.h
//
// 质心 + 运动学动力学（CppAD）：24 维状态对时间的导数。
// 关节当积分器（q̇ 直接来自输入）；机身加速度假设关节加速度为 0。
//

#pragma once

#include <ocs2_core/dynamics/SystemDynamicsBaseAD.h>

#include "ocs2_switched_model_interface/core/ComModelBase.h"
#include "ocs2_switched_model_interface/core/KinematicsModelBase.h"
#include "ocs2_switched_model_interface/core/ModelSettings.h"
#include "ocs2_switched_model_interface/core/SwitchedModel.h"
#include "ocs2_switched_model_interface/dynamics/ComKinoDynamicsParameters.h"
#include "ocs2_switched_model_interface/logic/DynamicsParametersSynchronizedModule.h"
#include "ocs2_switched_model_interface/logic/SwitchedModelModeScheduleManager.h"

namespace switched_model {
    /**
     * 质心 + 运动学动力学，用 CppAD 生成 ẋ = f(x, u, p)。
     *
     * 状态 24 维、输入 24 维，与 SwitchedModel 一致。
     * 流映射：
     *   ėuler     = M(euler) * ω_base
     *   ṗ_world   = o_R_b * v_base
     *   [ω̇, v̇]   = 刚体动力学（假设关节加速度 = 0）
     *   q̇_joint   = 输入里的关节速度（积分器）
     *
     * 接触力通过 r × λ 和 λ 折算成作用在机身上的力和力矩（机体系）。
     * 参数 p 是 6 维外力/外力矩，见 ComKinoDynamicsParameters。
     */
    class ComKinoSystemDynamicsAd : public ocs2::SystemDynamicsBaseAD {
    public:
        using Base = SystemDynamicsBaseAD;

        using ad_com_model_t = ComModelBase<ad_scalar_t>;
        using ad_kinematic_model_t = KinematicsModelBase<ad_scalar_t>;
        using parameters_t = ComKinoSystemDynamicsParameters<scalar_t>;
        using ad_parameters_t = ComKinoSystemDynamicsParameters<ad_scalar_t>;

        explicit ComKinoSystemDynamicsAd(const ad_kinematic_model_t &adKinematicModel, const ad_com_model_t &adComModel,
                                         const DynamicsParametersSynchronizedModule &dynamicsParametersModule,
                                         ModelSettings settings);

        ComKinoSystemDynamicsAd(const ComKinoSystemDynamicsAd &rhs);

        ~ComKinoSystemDynamicsAd() override = default;

        ComKinoSystemDynamicsAd *clone() const override;

        /** CppAD 流映射。parameters 为 6 维 [F_world, τ_base] */
        [[nodiscard]] ad_vector_t systemFlowMap(ad_scalar_t time, const ad_vector_t &state,
                                                const ad_vector_t &input,
                                                const ad_vector_t &parameters) const override;

        [[nodiscard]] vector_t
        getFlowMapParameters(scalar_t time, const ocs2::PreComputation & /* preComputation */) const override {
            return dynamicsParametersModulePtr_->getActiveDynamicsParameters().asVector();
        }

        size_t getNumFlowMapParameters() const override { return parameters_t::getNumParameters(); }

        /**
         * 只算质心 12 维导数 [ėuler, ṗ, ω̇, v̇]，不含关节。
         * 关节加速度强制为 0。接触力和外力都先变到机体系再进刚体方程。
         */
        template<typename SCALAR_T>
        static com_state_s_t<SCALAR_T> computeComStateDerivative(
            const ComModelBase<SCALAR_T> &comModel, const KinematicsModelBase<SCALAR_T> &kinematicsModel,
            const comkino_state_s_t<SCALAR_T> &comKinoState, const comkino_input_s_t<SCALAR_T> &comKinoInput,
            const ComKinoSystemDynamicsParameters<SCALAR_T> &parameters = ComKinoSystemDynamicsParameters<SCALAR_T>());

    private:
        std::unique_ptr<ad_kinematic_model_t> adKinematicModelPtr_;
        std::unique_ptr<ad_com_model_t> adComModelPtr_;
        const DynamicsParametersSynchronizedModule *dynamicsParametersModulePtr_;
        ModelSettings settings_;
    };

    //! Explicit instantiations of computeComStateDerivative
    extern template com_state_t ComKinoSystemDynamicsAd::computeComStateDerivative(
        const ComModelBase<scalar_t> &comModel,
        const KinematicsModelBase<scalar_t> &kinematicsModel,
        const comkino_state_t &comKinoState,
        const comkino_input_t &comKinoInput,
        const parameters_t &parameters);

    extern template com_state_ad_t ComKinoSystemDynamicsAd::computeComStateDerivative(
        const ComModelBase<ad_scalar_t> &comModel,
        const KinematicsModelBase<ad_scalar_t> &kinematicsModel,
        const comkino_state_ad_t &comKinoState,
        const comkino_input_ad_t &comKinoInput,
        const ad_parameters_t &parameters);
} // namespace switched_model
