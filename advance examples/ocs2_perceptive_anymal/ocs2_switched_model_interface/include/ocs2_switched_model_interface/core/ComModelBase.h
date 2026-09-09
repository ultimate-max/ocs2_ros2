//
// ComModelBase.h
//
// 质心 / 刚体动力学接口。本包只定义抽象基类，具体惯性来自机器人模型包。
//
// SCALAR_T 可以是 scalar_t 或 ad_scalar_t，后者给 CppAD 生成 ∂f/∂x、∂f/∂u。
//
// calculateBaseLocalAccelerations 解的是刚体动力学前 6 行：给定关节运动和外力，
// 求机体系的角加速度 + 线加速度。接触力要通过 J^T F 折算进 forcesOnBaseInBaseFrame。
//

#pragma once

#include <ocs2_switched_model_interface/core/SwitchedModel.h>

namespace switched_model {
    /**
     * 质心模型基类。
     * CoM Model Base Class
     */
    template<typename SCALAR_T>
    class ComModelBase {
    public:
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW

        ComModelBase() = default;

        virtual ~ComModelBase() = default;

        /**
         * Clone ComModelBase class.
         */
        virtual ComModelBase *clone() const = 0;

        /**
         * 机器人总质量 [kg]，含腿。
         * Total mass of robot
         * @return mass in kg
         */
        virtual SCALAR_T totalMass() const = 0;

        /**
         * 由刚体动力学前 6 行求机体系加速度。
         * Computes the base acceleration based on the top 6 rows of the full rigid body dynamics of the system.
         *
         * @param basePose : {EulerXYZ (3x1), base position in Origin frame (3x1)}
         * @param baseLocalVelocities : {base angular velocity in Base Frame (3x1), base linear velocity in Base Frame (3x1)}
         * @param jointPositions : Joint positions (12x1)
         * @param jointVelocities : Joint velocities (12x1)
         * @param jointAccelerations : Joint accelerations (12x1)
         * @param forcesOnBaseInBaseFrame : { torque on base in Base Frame (3x1), linear forces on the base in Base Frame (3x1) }.
         * Forces on the base due to contact forces, i.e. J^T * F should also be included here.
         * @return baseLocalAccelerations : {base angular acceleration in Base Frame (3x1), base linear acceleration in Base Frame (3x1)}
         */
        virtual base_coordinate_s_t<SCALAR_T> calculateBaseLocalAccelerations(
            const base_coordinate_s_t<SCALAR_T> &basePose, const base_coordinate_s_t<SCALAR_T> &baseLocalVelocities,
            const joint_coordinate_s_t<SCALAR_T> &jointPositions, const joint_coordinate_s_t<SCALAR_T> &jointVelocities,
            const joint_coordinate_s_t<SCALAR_T> &jointAccelerations,
            const switched_model::base_coordinate_s_t<SCALAR_T> &forcesOnBaseInBaseFrame) const = 0;
    };

    extern template class ComModelBase<scalar_t>;
    extern template class ComModelBase<ad_scalar_t>;

    /**
     * 把重力均分给所有着地腿，得到一个 24 维输入初值。
     * 接触力在机体系；摆动腿力为 0；关节速度为 0。
     * 无着地腿时返回全零（腾空没法“补偿重量”）。
     *
     * Distribute the weight equally among all stance feet.
     *
     * @return model inputs with {Forces in base, joint velocies}
     */
    comkino_input_t weightCompensatingInputs(const ComModelBase<scalar_t> &comModel, const contact_flag_t &contactFlags,
                                             const vector3_t &baseOrientation);

    comkino_input_t weightCompensatingInputs(scalar_t mass, const contact_flag_t &contactFlags,
                                             const vector3_t &baseOrientation);
} // end of namespace switched_model
