//
// SwitchedModel.h
//
// 四足 switched-model 的状态 / 输入布局，以及从 24 维向量里切片的 getter。
//
// 本文件不依赖 URDF：腿数、腿序、维数、坐标系约定全在这里写死。
// 下游的动力学、代价、约束、IK、ROS 消息都按这个布局读写向量。
//
// 坐标系：
//   Origin / World：惯性系（重力沿 -z）
//   Base：机体系，原点是质心模型定义的基座原点
//
// 腿序固定为 LF, RF, LH, RH（左前、右前、左后、右后），索引 0, 1, 2, 3。
// 每条腿 3 个关节：HAA（髋外展）、HFE（髋屈伸）、KFE（膝关节）。
//
// 状态 STATE_DIM = 24：
//   [ eulerXYZ(3),  p_world(3),  ω_base(3),  v_base(3),  q_joint(12) ]
//   - eulerXYZ：机体系相对世界系的 XYZ 内旋欧拉角
//     （先绕世界 X 滚转，再绕新 Y 俯仰，再绕新 Z 偏航）
//   - p_world：机身原点在世界系的位置
//   - ω_base / v_base：机身角速度、线速度，都在机体系
//   - q_joint：四条腿各 [HAA, HFE, KFE]，按 LF-RF-LH-RH 拼接成 12 维
//
// 输入 INPUT_DIM = 24：
//   [ λ_base(4×3),  q̇_joint(12) ]
//   - λ：足端接触力，在机体系，每腿 3 维，同样按 LF-RF-LH-RH
//   - q̇_joint：关节速度，布局与 q_joint 相同
//
// contact_flag_t：四条腿的着地标志，true = 着地，false = 摆动。
// 它和 0–15 的 mode 整数互转见 MotionPhaseDefinition.h。
//

#pragma once

#include <array>

#include <ocs2_core/Types.h>
#include <ocs2_core/automatic_differentiation/CppAdInterface.h>
#include <ocs2_core/automatic_differentiation/Types.h>

namespace switched_model {
    /**
     * Switched model definition:
     *
     * state = [theta, p, w, v, q (4x)]
     * theta: EulerXYZ (3x1)
     * p: Base position in Origin frame (3x1)
     * w: Base angular velocity in Base Frame (3x1)
     * v: Base linear velocity in Base Frame (3x1)
     * q: Joint angles per leg [HAA, HFE, KFE] (3x1) [4x]
     *
     * input = [lambda (4x), qj (4x)]
     * lambda: Force at the EE [LF, RF, LH, RH] in Base Frame (3x1)
     * qj: Joint velocities per leg [HAA, HFE, KFE] (3x1)
     */

    constexpr size_t NUM_CONTACT_POINTS = 4;       ///< 四条腿
    constexpr size_t BASE_COORDINATE_SIZE = 6;     ///< 姿态 3 + 位置 3，或角速度 3 + 线速度 3
    constexpr size_t JOINT_COORDINATE_SIZE = 12;   ///< 4 腿 × 3 关节
    constexpr size_t STATE_DIM = 2 * BASE_COORDINATE_SIZE + JOINT_COORDINATE_SIZE; // 24 = 位姿 6 + 速度 6 + 关节 12
    constexpr size_t INPUT_DIM = 3 * NUM_CONTACT_POINTS + JOINT_COORDINATE_SIZE; // 24 = 接触力 12 + 关节速度 12

    /* Import ocs2 types into the switched_model namespace */
    using ocs2::ad_matrix_t;
    using ocs2::ad_scalar_t;
    using ocs2::ad_vector_t;
    using ocs2::matrix_array_t;
    using ocs2::matrix_t;
    using ocs2::scalar_array_t;
    using ocs2::scalar_t;
    using ocs2::size_array_t;
    using ocs2::vector_array_t;
    using ocs2::vector_t;

    using ocs2::ScalarFunctionQuadraticApproximation;
    using ocs2::VectorFunctionLinearApproximation;
    using ocs2::VectorFunctionQuadraticApproximation;

    /* Define fixed-size types */
    using state_vector_t = Eigen::Matrix<scalar_t, STATE_DIM, 1>;
    using input_vector_t = Eigen::Matrix<scalar_t, INPUT_DIM, 1>;

    /* Feet related declarations */
    enum class FeetEnum { LF, RF, LH, RH };  ///< 0=左前, 1=右前, 2=左后, 3=右后

    template<typename T>
    using feet_array_t = std::array<T, NUM_CONTACT_POINTS>; // Fixed size container per foot
    const feet_array_t<std::string> feetNames{"LF", "RF", "LH", "RH"};
    using contact_flag_t = feet_array_t<bool>; // Contact state per foot, true = in contact, false = not in contact

    template<typename SCALAR_T>
    using vector2_s_t = Eigen::Matrix<SCALAR_T, 2, 1>;
    using vector2_t = vector2_s_t<scalar_t>;
    using vector2_ad_t = vector2_s_t<ad_scalar_t>;

    template<typename SCALAR_T>
    using vector3_s_t = Eigen::Matrix<SCALAR_T, 3, 1>;
    using vector3_t = vector3_s_t<scalar_t>;
    using vector3_ad_t = vector3_s_t<ad_scalar_t>;

    template<typename SCALAR_T>
    using matrix3_s_t = Eigen::Matrix<SCALAR_T, 3, 3>;
    using matrix3_t = matrix3_s_t<scalar_t>;
    using matrix3_ad_t = matrix3_s_t<ad_scalar_t>;

    template<typename SCALAR_T>
    using vector6_s_t = Eigen::Matrix<SCALAR_T, 6, 1>;
    using vector6_t = vector6_s_t<scalar_t>;
    using vector6_ad_t = vector6_s_t<ad_scalar_t>;

    template<typename SCALAR_T>
    using matrix6_s_t = Eigen::Matrix<SCALAR_T, 6, 6>;
    using matrix6_t = matrix6_s_t<scalar_t>;
    using matrix6_ad_t = matrix6_s_t<ad_scalar_t>;

    /** 6 维：[eulerXYZ(3), p_world(3)] 或 [ω_base(3), v_base(3)]，视调用处而定 */
    template<typename SCALAR_T>
    using base_coordinate_s_t = Eigen::Matrix<SCALAR_T, BASE_COORDINATE_SIZE, 1>;
    using base_coordinate_t = base_coordinate_s_t<scalar_t>;
    using base_coordinate_ad_t = base_coordinate_s_t<ad_scalar_t>;

    /** 12 维关节向量，按 LF-RF-LH-RH 各 [HAA, HFE, KFE] */
    template<typename SCALAR_T>
    using joint_coordinate_s_t = Eigen::Matrix<SCALAR_T, JOINT_COORDINATE_SIZE, 1>;
    using joint_coordinate_t = joint_coordinate_s_t<scalar_t>;
    using joint_coordinate_ad_t = joint_coordinate_s_t<ad_scalar_t>;

    /** 12 维质心状态：[eulerXYZ, p_world, ω_base, v_base]，不含关节 */
    template<typename SCALAR_T>
    using com_state_s_t = Eigen::Matrix<SCALAR_T, 2 * BASE_COORDINATE_SIZE, 1>;
    using com_state_t = com_state_s_t<scalar_t>;
    using com_state_ad_t = com_state_s_t<ad_scalar_t>;

    /** 24 维完整状态（质心 + 运动学关节），即 STATE_DIM */
    template<typename SCALAR_T>
    using comkino_state_s_t = Eigen::Matrix<SCALAR_T, STATE_DIM, 1>;
    using comkino_state_t = comkino_state_s_t<scalar_t>;
    using comkino_state_ad_t = comkino_state_s_t<ad_scalar_t>;

    /** 24 维输入：接触力 + 关节速度，即 INPUT_DIM */
    template<typename SCALAR_T>
    using comkino_input_s_t = Eigen::Matrix<SCALAR_T, INPUT_DIM, 1>;
    using comkino_input_t = comkino_input_s_t<scalar_t>;
    using comkino_input_ad_t = comkino_input_s_t<ad_scalar_t>;

    /** 取状态前 6 维：eulerXYZ + p_world */
    template<typename SCALAR_T>
    base_coordinate_s_t<SCALAR_T> getBasePose(const Eigen::Matrix<SCALAR_T, -1, 1> &comkinoState) {
        return comkinoState.template head<BASE_COORDINATE_SIZE>();
    }

    template<typename SCALAR_T>
    base_coordinate_s_t<SCALAR_T> getBasePose(const comkino_state_s_t<SCALAR_T> &comkinoState) {
        return comkinoState.template head<BASE_COORDINATE_SIZE>();
    }

    /** 从 6 维位姿取 eulerXYZ（XYZ 内旋，单位 rad） */
    template<typename SCALAR_T>
    vector3_s_t<SCALAR_T> getOrientation(const base_coordinate_s_t<SCALAR_T> &baseCoordinate) {
        return baseCoordinate.template head<3>();
    }

    /** 从 6 维位姿取机身原点在世界系的位置 */
    template<typename SCALAR_T>
    vector3_s_t<SCALAR_T> getPositionInOrigin(const base_coordinate_s_t<SCALAR_T> &baseCoordinate) {
        return baseCoordinate.template tail<3>();
    }

    /** 取状态 [6:12]：机体系 [ω, v] */
    template<typename SCALAR_T>
    base_coordinate_s_t<SCALAR_T> getBaseLocalVelocities(const Eigen::Matrix<SCALAR_T, -1, 1> &comkinoState) {
        return comkinoState.template segment<BASE_COORDINATE_SIZE>(BASE_COORDINATE_SIZE);
    }

    template<typename SCALAR_T>
    base_coordinate_s_t<SCALAR_T> getBaseLocalVelocities(const comkino_state_s_t<SCALAR_T> &comkinoState) {
        return comkinoState.template segment<BASE_COORDINATE_SIZE>(BASE_COORDINATE_SIZE);
    }

    /** 从 6 维 twist 取机体系角速度 ω */
    template<typename SCALAR_T>
    vector3_s_t<SCALAR_T> getAngularVelocity(const base_coordinate_s_t<SCALAR_T> &baseTwist) {
        return baseTwist.template head<3>();
    }

    /** 从 6 维加速度取机体系角加速度 */
    template<typename SCALAR_T>
    vector3_s_t<SCALAR_T> getAngularAcceleration(const base_coordinate_s_t<SCALAR_T> &baseAcceleration) {
        return baseAcceleration.template head<3>();
    }

    /** 从 6 维 twist 取机体系线速度 v */
    template<typename SCALAR_T>
    vector3_s_t<SCALAR_T> getLinearVelocity(const base_coordinate_s_t<SCALAR_T> &baseTwist) {
        return baseTwist.template tail<3>();
    }

    /** 从 6 维加速度取机体系线加速度 */
    template<typename SCALAR_T>
    vector3_s_t<SCALAR_T> getLinearAcceleration(const base_coordinate_s_t<SCALAR_T> &baseAcceleration) {
        return baseAcceleration.template tail<3>();
    }

    /** 取状态末 12 维：关节角 q，布局 LF-RF-LH-RH × [HAA, HFE, KFE] */
    template<typename SCALAR_T>
    joint_coordinate_s_t<SCALAR_T> getJointPositions(const Eigen::Matrix<SCALAR_T, -1, 1> &comkinoState) {
        return comkinoState.template segment<JOINT_COORDINATE_SIZE>(2 * BASE_COORDINATE_SIZE);
    }

    template<typename SCALAR_T>
    joint_coordinate_s_t<SCALAR_T> getJointPositions(const comkino_state_s_t<SCALAR_T> &comkinoState) {
        return comkinoState.template segment<JOINT_COORDINATE_SIZE>(2 * BASE_COORDINATE_SIZE);
    }

    /** 取输入末 12 维：关节速度 q̇（前 12 维是四条腿的机体系接触力） */
    template<typename SCALAR_T>
    joint_coordinate_s_t<SCALAR_T> getJointVelocities(const Eigen::Matrix<SCALAR_T, -1, 1> &comkinoInput) {
        return comkinoInput.template segment<JOINT_COORDINATE_SIZE>(NUM_CONTACT_POINTS * 3);
    }

    template<typename SCALAR_T>
    joint_coordinate_s_t<SCALAR_T> getJointVelocities(const comkino_input_s_t<SCALAR_T> &comkinoInput) {
        return comkinoInput.template segment<JOINT_COORDINATE_SIZE>(NUM_CONTACT_POINTS * 3);
    }

    /** 把 12 维向量拆成 4 个 3 维，顺序 LF, RF, LH, RH */
    template<typename SCALAR_T>
    feet_array_t<vector3_s_t<SCALAR_T> > toArray(const joint_coordinate_s_t<SCALAR_T> &valuesAsVector) {
        return {
            valuesAsVector.template segment<3>(0), valuesAsVector.template segment<3>(3),
            valuesAsVector.template segment<3>(6),
            valuesAsVector.template segment<3>(9)
        };
    }

    /** 把 4 个 3 维拼回 12 维，顺序 LF, RF, LH, RH */
    template<typename SCALAR_T>
    joint_coordinate_s_t<SCALAR_T> fromArray(const feet_array_t<vector3_s_t<SCALAR_T> > &valuesAsArray) {
        joint_coordinate_s_t<SCALAR_T> valuesAsVector;
        valuesAsVector << valuesAsArray[0], valuesAsArray[1], valuesAsArray[2], valuesAsArray[3];
        return valuesAsVector;
    }

    /**
     * 对四条腿分别调用 f，参数都按 feet_array 传入。
     *
     * Applies the function f to each leg individually. The inputs of f are to be passed per leg using feet_array<T>.
     *
     * Example usage:
     *  feet_array_t<scalar_t> numbers = {0.0, 1.0, 2.0, 3.0};
     *  feet_array_t<bool> flags = {true, false, true, false};
     *
     *  auto negativeIfTrue = [](scalar_t val, bool flag) { return flag ? val : -val; };
     *  const auto result = applyPerLeg(negativeIfTrue, numbers, flags); // = {-0.0, 1.0, -2.0, 3.0}
     */
    template<typename Func, typename... T>
    auto applyPerLeg(Func f, const feet_array_t<T> &... inputs) -> feet_array_t<decltype(f(inputs[0]...))> {
        return {f(inputs[0]...), f(inputs[1]...), f(inputs[2]...), f(inputs[3]...)};
    }

    /** 四条腿填同一个常量，例如 constantFeetArray(true) 表示全着地 */
    template<typename T>
    feet_array_t<T> constantFeetArray(const T &val) {
        return {val, val, val, val};
    }

    /** 着地腿的数量（contactFlags[i] == true 的个数） */
    inline int numberOfClosedContacts(const contact_flag_t &contactFlags) {
        size_t numStanceLegs = 0;
        for (auto legInContact: contactFlags) {
            if (legInContact) {
                ++numStanceLegs;
            }
        }
        return numStanceLegs;
    }

    /** 摆动腿的数量 = 4 - 着地腿数 */
    inline int numberOfOpenContacts(const contact_flag_t &contactFlags) {
        return NUM_CONTACT_POINTS - numberOfClosedContacts(contactFlags);
    }
} // end of namespace switched_model
