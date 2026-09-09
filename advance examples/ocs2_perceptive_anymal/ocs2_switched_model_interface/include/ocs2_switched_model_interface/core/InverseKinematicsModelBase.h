//
// Created by rgrandia on 02.08.22.
//
// 逆运动学接口：足端位置 / 速度 → 该腿 3 个关节角 / 关节速度。
//
// 输入都在机体系：
//   positionBaseToFootInBaseFrame          机身原点到足端，3 维
//   footVelocityRelativeToBaseInBaseFrame  足端相对机身的速度（不含刚体速度）
// 输出是该腿 [HAA, HFE, KFE]，不是 12 维全身关节。
//
// 解析实现见 analytical_inverse_kinematics/；本基类只规定签名。
//

#pragma once

#include "ocs2_switched_model_interface/core/SwitchedModel.h"

namespace switched_model {
    /** 足端笛卡尔量 → 单腿关节。解析实现见 analytical_inverse_kinematics。 */
    class InverseKinematicsModelBase {
    public:
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW

        using joint_jacobian_block_t = Eigen::Matrix<scalar_t, 6, 3>;

        virtual ~InverseKinematicsModelBase() = default;

        /** 足端位置（机体系）→ 该腿 [HAA, HFE, KFE]。footIndex: 0=LF … 3=RH */
        virtual vector3_t getLimbJointPositionsFromPositionBaseToFootInBaseFrame(size_t footIndex,
            const vector3_t &positionBaseToFootInBaseFrame) const = 0;

        /**
         * 足端相对速度（机体系）→ 该腿关节速度。
         * 用阻尼最小二乘解 J_v * q̇ = v，damping 越大越偏向 0 解。
         */
        virtual vector3_t getLimbVelocitiesFromFootVelocityRelativeToBaseInBaseFrame(size_t footIndex,
            const vector3_t &footVelocityRelativeToBaseInBaseFrame,
            const joint_jacobian_block_t &jointJacobian,
            scalar_t damping) const = 0;

        virtual InverseKinematicsModelBase *clone() const = 0;
    };
}; // namespace switched_model
