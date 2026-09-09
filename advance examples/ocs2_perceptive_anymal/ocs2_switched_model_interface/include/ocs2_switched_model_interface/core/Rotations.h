//
// Created by rgrandia on 22.10.19.
//
// 机体系 ↔ 世界系（Origin）的旋转工具。
//
// 欧拉角约定与 SwitchedModel 一致：XYZ 内旋，单位 rad。
//   o_R_b = Rx(roll) * Ry(pitch) * Rz(yaw)
// 即先绕机体系 Z（偏航），再绕新 Y（俯仰），再绕新 X（滚转）。
// 这和“先绕世界 X、再绕新 Y、再绕新 Z”的外旋写法是同一组角。
//
// 命名：
//   BaseToOrigin：把机体系里的向量旋到世界系（左乘 o_R_b）
//   OriginToBase：反过来（左乘 o_R_b^T）
//
// 直接旋向量比先组矩阵再乘更便宜（约 12 次乘法）。同一姿态要旋很多向量时，
// 才值得先构造 rotationMatrixBaseToOrigin。
//
// 俯仰接近 ±90° 时，角速度 → 欧拉角导数的映射奇异（万向节锁），不要在那附近用。
//

#pragma once

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <cmath>

#include <ocs2_robotic_tools/common/RotationTransforms.h>

namespace switched_model {
    /**
     * 机体系到世界系的旋转矩阵 o_R_b（3×3）。
     * Base to origin rotation matrix
     * @tparam SCALAR_T
     * @param [in] eulerAnglesXYZ  XYZ 内旋，rad
     * @return o_R_b，使得 v_world = o_R_b * v_base
     */
    template<typename SCALAR_T>
    Eigen::Matrix<SCALAR_T, 3, 3> rotationMatrixBaseToOrigin(const Eigen::Matrix<SCALAR_T, 3, 1> &eulerAnglesXYZ) {
        // Generated code for:
        //  // inputs are the intrinsic rotation angles in RADIANTS
        //  SCALAR_T sinAlpha = sin(eulerAngles(0));
        //  SCALAR_T cosAlpha = cos(eulerAngles(0));
        //  SCALAR_T sinBeta = sin(eulerAngles(1));
        //  SCALAR_T cosBeta = cos(eulerAngles(1));
        //  SCALAR_T sinGamma = sin(eulerAngles(2));
        //  SCALAR_T cosGamma = cos(eulerAngles(2));
        //
        //  Eigen::Matrix<SCALAR_T, 3, 3> Rx, Ry, Rz;
        //  Rx << SCALAR_T(1), SCALAR_T(0), SCALAR_T(0), SCALAR_T(0), cosAlpha, -sinAlpha, SCALAR_T(0), sinAlpha, cosAlpha;
        //  Ry << cosBeta, SCALAR_T(0), sinBeta, SCALAR_T(0), SCALAR_T(1), SCALAR_T(0), -sinBeta, SCALAR_T(0), cosBeta;
        //  Rz << cosGamma, -sinGamma, SCALAR_T(0), sinGamma, cosGamma, SCALAR_T(0), SCALAR_T(0), SCALAR_T(0), SCALAR_T(1);
        //
        //  return Rx * Ry * Rz;
        Eigen::Matrix<SCALAR_T, 3, 3> o_R_b;

        // auxiliary variables
        std::array<SCALAR_T, 8> v{};

        v[0] = cos(eulerAnglesXYZ[1]);
        v[1] = cos(eulerAnglesXYZ[2]);
        o_R_b(0) = v[0] * v[1];
        v[2] = sin(eulerAnglesXYZ[0]);
        v[3] = -v[2];
        o_R_b(6) = sin(eulerAnglesXYZ[1]);
        v[4] = -o_R_b(6);
        v[5] = v[3] * v[4];
        v[6] = cos(eulerAnglesXYZ[0]);
        v[7] = sin(eulerAnglesXYZ[2]);
        o_R_b(1) = v[5] * v[1] + v[6] * v[7];
        v[4] = v[6] * v[4];
        o_R_b(2) = v[4] * v[1] + v[2] * v[7];
        v[7] = -v[7];
        o_R_b(3) = v[0] * v[7];
        o_R_b(4) = v[5] * v[7] + v[6] * v[1];
        o_R_b(5) = v[4] * v[7] + v[2] * v[1];
        o_R_b(7) = v[3] * v[0];
        o_R_b(8) = v[6] * v[0];
        return o_R_b;
    }

    /** 世界系到机体系：o_R_b 的转置，v_base = b_R_o * v_world */
    template<typename SCALAR_T>
    Eigen::Matrix<SCALAR_T, 3, 3> rotationMatrixOriginToBase(const Eigen::Matrix<SCALAR_T, 3, 1> &eulerAngles) {
        return rotationMatrixBaseToOrigin<SCALAR_T>(eulerAngles).transpose();
    }

    /** 平面内绕原点逆时针旋转 v，就地修改 */
    template<typename SCALAR_T>
    void rotateInPlace2d(Eigen::Matrix<SCALAR_T, 2, 1> &v, SCALAR_T angle) {
        const SCALAR_T c = cos(angle);
        const SCALAR_T s = sin(angle);
        const SCALAR_T vx = v.x();
        const SCALAR_T vy = v.y();
        v.x() = c * vx - s * vy;
        v.y() = s * vx + c * vy;
    }

    /** rotateInPlace2d 的逆（绕 -angle），单独实现以便 CppAD 合并 sin/cos */
    template<typename SCALAR_T>
    void invRotateInPlace2d(Eigen::Matrix<SCALAR_T, 2, 1> &v, SCALAR_T angle) {
        const SCALAR_T c = cos(angle);
        const SCALAR_T s = sin(angle);
        const SCALAR_T vx = v.x();
        const SCALAR_T vy = v.y();
        v.x() = c * vx + s * vy;
        v.y() = -s * vx + c * vy;
    }

    /** 绕 Z 轴旋转（内旋第三步：偏航），就地修改 */
    template<typename SCALAR_T>
    void rotateInPlaceZ(Eigen::Matrix<SCALAR_T, 3, 1> &v, SCALAR_T angle) {
        const SCALAR_T c = cos(angle);
        const SCALAR_T s = sin(angle);
        const SCALAR_T vx = v.x();
        const SCALAR_T vy = v.y();
        v.x() = c * vx - s * vy;
        v.y() = s * vx + c * vy;
    }

    /** rotateInPlaceZ 的逆 */
    template<typename SCALAR_T>
    void invRotateInPlaceZ(Eigen::Matrix<SCALAR_T, 3, 1> &v, SCALAR_T angle) {
        const SCALAR_T c = cos(angle);
        const SCALAR_T s = sin(angle);
        const SCALAR_T vx = v.x();
        const SCALAR_T vy = v.y();
        v.x() = c * vx + s * vy;
        v.y() = -s * vx + c * vy;
    }

    /** 绕 Y 轴旋转（内旋第二步：俯仰），就地修改 */
    template<typename SCALAR_T>
    void rotateInPlaceY(Eigen::Matrix<SCALAR_T, 3, 1> &v, SCALAR_T angle) {
        const SCALAR_T c = cos(angle);
        const SCALAR_T s = sin(angle);
        const SCALAR_T vx = v.x();
        const SCALAR_T vz = v.z();
        v.x() = c * vx + s * vz;
        v.z() = -s * vx + c * vz;
    }

    /** rotateInPlaceY 的逆 */
    template<typename SCALAR_T>
    void invRotateInPlaceY(Eigen::Matrix<SCALAR_T, 3, 1> &v, SCALAR_T angle) {
        const SCALAR_T c = cos(angle);
        const SCALAR_T s = sin(angle);
        const SCALAR_T vx = v.x();
        const SCALAR_T vz = v.z();
        v.x() = c * vx - s * vz;
        v.z() = s * vx + c * vz;
    }

    /** 绕 X 轴旋转（内旋第一步：滚转），就地修改 */
    template<typename SCALAR_T>
    void rotateInPlaceX(Eigen::Matrix<SCALAR_T, 3, 1> &v, SCALAR_T angle) {
        const SCALAR_T c = cos(angle);
        const SCALAR_T s = sin(angle);
        const SCALAR_T vy = v.y();
        const SCALAR_T vz = v.z();
        v.y() = c * vy - s * vz;
        v.z() = s * vy + c * vz;
    }

    /** rotateInPlaceX 的逆 */
    template<typename SCALAR_T>
    void invRotateInPlaceX(Eigen::Matrix<SCALAR_T, 3, 1> &v, SCALAR_T angle) {
        const SCALAR_T c = cos(angle);
        const SCALAR_T s = sin(angle);
        const SCALAR_T vy = v.y();
        const SCALAR_T vz = v.z();
        v.y() = c * vy + s * vz;
        v.z() = -s * vy + c * vz;
    }

    /**
     * 把机体系向量旋到世界系，不显式组矩阵。
     * Directly rotates a vector from base to origin.
     *
     * Uses 12 (3*4) multiplications, and 6 (3*2) additions.
     *
     * Constructing just the rotation matrix already takes 14 multiplication, and 4 additions. Without having rotated the vector.
     * Multiplication with the rotation matrix takes 9 multiplications and 6 additions.
     * Constructing the rotation matrix could be cheaper when doing >5 rotations with the same matrix
     */
    template<typename SCALAR_T>
    Eigen::Matrix<SCALAR_T, 3, 1> rotateVectorBaseToOrigin(const Eigen::Matrix<SCALAR_T, 3, 1> &v,
                                                           const Eigen::Matrix<SCALAR_T, 3, 1> &eulerAnglesXYZ) {
        Eigen::Matrix<SCALAR_T, 3, 1> rotatedVector = v;
        rotateInPlaceZ(rotatedVector, eulerAnglesXYZ[2]);
        rotateInPlaceY(rotatedVector, eulerAnglesXYZ[1]);
        rotateInPlaceX(rotatedVector, eulerAnglesXYZ[0]);
        return rotatedVector;
    }

    /**
     * 把世界系向量旋到机体系。rotateVectorBaseToOrigin 的逆。
     * inverse of rotateVectorBaseToOrigin, use here the invRotate helpers instead of rotate(-angle),
     * otherwise the sin/cos(angle) and sin/cos(-angle) cannot be merged by CppAd
     */
    template<typename SCALAR_T>
    Eigen::Matrix<SCALAR_T, 3, 1> rotateVectorOriginToBase(const Eigen::Matrix<SCALAR_T, 3, 1> &v,
                                                           const Eigen::Matrix<SCALAR_T, 3, 1> &eulerAnglesXYZ) {
        Eigen::Matrix<SCALAR_T, 3, 1> rotatedVector = v;
        invRotateInPlaceX(rotatedVector, eulerAnglesXYZ[0]);
        invRotateInPlaceY(rotatedVector, eulerAnglesXYZ[1]);
        invRotateInPlaceZ(rotatedVector, eulerAnglesXYZ[2]);
        return rotatedVector;
    }

    /** XYZ 欧拉角 → 机体系到世界系的四元数 */
    template<typename SCALAR_T>
    Eigen::Quaternion<SCALAR_T> quaternionBaseToOrigin(const Eigen::Matrix<SCALAR_T, 3, 1> &eulerAngles) {
        return Eigen::Quaternion<SCALAR_T>(
            Eigen::AngleAxis<SCALAR_T>(eulerAngles(0), Eigen::Matrix<SCALAR_T, 3, 1>::UnitX()) *
            Eigen::AngleAxis<SCALAR_T>(eulerAngles(1), Eigen::Matrix<SCALAR_T, 3, 1>::UnitY()) *
            Eigen::AngleAxis<SCALAR_T>(eulerAngles(2), Eigen::Matrix<SCALAR_T, 3, 1>::UnitZ()));
    }

    /** 机体系到世界系的四元数 → XYZ 欧拉角。Eigen 的 eulerAngles 可能有多解。 */
    template<typename SCALAR_T>
    Eigen::Matrix<SCALAR_T, 3, 1> eulerAnglesFromQuaternionBaseToOrigin(
        const Eigen::Quaternion<SCALAR_T> &q_origin_base) {
        return q_origin_base.toRotationMatrix().eulerAngles(0, 1, 2);
    }

    /**
     * 叉积对应的 3×3 斜对称矩阵：[a]× b = a × b。
     * Calculates the skew matrix for vector cross product
     * @tparam Derived
     * @param [in] in  3×1 向量
     * @return 3×3 斜对称矩阵
     */
    template<typename SCALAR_T, typename Derived>
    Eigen::Matrix<SCALAR_T, 3, 3> crossProductMatrix(const Eigen::DenseBase<Derived> &in) {
        if (in.innerSize() != 3 || in.outerSize() != 1) {
            throw std::runtime_error("Input argument should be a 3-by-1 vector.");
        }

        Eigen::Matrix<SCALAR_T, 3, 3> out;
        out << SCALAR_T(0.0), -in(2), +in(1), +in(2), SCALAR_T(0.0), -in(0), -in(1), +in(0), SCALAR_T(0.0);
        return out;
    }

    /**
     * 机体系角速度 → XYZ 欧拉角对时间的导数：ėuler = M(euler) * ω_base。
     * 俯仰接近 ±90° 时 M 奇异。
     * Computes the matrix which transforms derivatives of angular velocities in the body frame to euler angles derivatives
     * WARNING: matrix is singular when rotation around y axis is +/- 90 degrees
     * @param[in] eulerAngles: euler angles in xyz convention
     * @return M: matrix that does the transformation
     */
    template<typename SCALAR_T>
    Eigen::Matrix<SCALAR_T, 3, 3> angularVelocitiesToEulerAngleDerivativesMatrix(
        const Eigen::Matrix<SCALAR_T, 3, 1> &eulerAngles) {
        Eigen::Matrix<SCALAR_T, 3, 3> M;
        SCALAR_T sinPsi = sin(eulerAngles(2));
        SCALAR_T cosPsi = cos(eulerAngles(2));
        SCALAR_T sinTheta = sin(eulerAngles(1));
        SCALAR_T cosTheta = cos(eulerAngles(1));

        M << cosPsi / cosTheta, -sinPsi / cosTheta, SCALAR_T(0), sinPsi, cosPsi, SCALAR_T(0), -cosPsi * sinTheta /
                cosTheta,
                sinTheta * sinPsi / cosTheta, SCALAR_T(1);

        return M;
    }

    /** 直接算 ėuler，避免显式组 M。输入 ω 在机体系。 */
    template<typename SCALAR_T>
    Eigen::Matrix<SCALAR_T, 3, 1> angularVelocitiesToEulerAngleDerivatives(
        const Eigen::Matrix<SCALAR_T, 3, 1> &angularVelocitiesInBase,
        const Eigen::Matrix<SCALAR_T, 3, 1> &eulerAngles) {
        const SCALAR_T sinPsi = sin(eulerAngles(2));
        const SCALAR_T cosPsi = cos(eulerAngles(2));
        const SCALAR_T sinTheta = sin(eulerAngles(1));
        const SCALAR_T cosTheta = cos(eulerAngles(1));

        const SCALAR_T dRoll = (cosPsi * angularVelocitiesInBase(0) - sinPsi * angularVelocitiesInBase(1)) / cosTheta;
        const SCALAR_T dPitch = sinPsi * angularVelocitiesInBase(0) + cosPsi * angularVelocitiesInBase(1);
        const SCALAR_T dYaw = angularVelocitiesInBase(2) - sinTheta * dRoll;

        return {dRoll, dPitch, dYaw};
    }

    /**
     * 把机体系向量旋到世界系，再对欧拉角求导：d/d(euler) (o_R_b(euler) * v_base)，结果 3×3。
     * Computes the derivative w.r.t eulerXYZ of rotating a vector from base to origin : d/d(euler) (o_R_b(euler) * v_base)
     *
     * @param[in] eulerAnglesXYZ: euler angles in xyz convention.
     * @param[in] vectorInBase: the vector in base that is rotated.
     * @return d/d(euler) (o_R_b(euler) * v_base)
     */
    template<typename SCALAR_T>
    Eigen::Matrix<SCALAR_T, 3, 3> rotationBaseToOriginJacobian(const Eigen::Matrix<SCALAR_T, 3, 1> &eulerAnglesXYZ,
                                                               const Eigen::Matrix<SCALAR_T, 3, 1> &vectorInBase) {
        // dependent variables
        Eigen::Matrix<SCALAR_T, 3, 3> jac;

        // auxiliary variables
        std::array<SCALAR_T, 12> v{};

        jac(0) = SCALAR_T(0.0);
        v[0] = -sin(eulerAnglesXYZ[1]);
        v[1] = cos(eulerAnglesXYZ[2]);
        v[2] = sin(eulerAnglesXYZ[2]);
        v[3] = v[1] * vectorInBase[0] - v[2] * vectorInBase[1];
        v[4] = cos(eulerAnglesXYZ[1]);
        jac(3) = v[0] * v[3] + v[4] * vectorInBase[2];
        v[5] = v[4];
        v[6] = -v[2];
        v[7] = v[1];
        v[8] = v[6] * vectorInBase[0] - v[7] * vectorInBase[1];
        jac(6) = v[5] * v[8];
        v[9] = -sin(eulerAnglesXYZ[0]);
        v[2] = v[2] * vectorInBase[0] + v[1] * vectorInBase[1];
        v[1] = cos(eulerAnglesXYZ[0]);
        v[10] = v[0];
        v[5] = v[10] * v[3] + v[5] * vectorInBase[2];
        jac(1) = v[9] * v[2] - v[1] * v[5];
        v[11] = -v[9];
        v[4] = (-v[4]) * v[3] + v[0] * vectorInBase[2];
        jac(4) = -v[11] * v[4];
        v[3] = v[1];
        v[7] = v[7] * vectorInBase[0] + v[6] * vectorInBase[1];
        v[10] = v[10] * v[8];
        jac(7) = v[3] * v[7] - v[11] * v[10];
        jac(2) = v[1] * v[2] + v[9] * v[5];
        jac(5) = v[3] * v[4];
        jac(8) = v[11] * v[7] + v[3] * v[10];
        return jac;
    }

    /** 当前姿态相对参考姿态的旋转误差，表达在世界系。欧拉角都是 XYZ。 */
    template<typename SCALAR_T>
    Eigen::Matrix<SCALAR_T, 3, 1> rotationErrorInWorldEulerXYZ(const Eigen::Matrix<SCALAR_T, 3, 1> &eulerXYZcurrent,
                                                               const Eigen::Matrix<SCALAR_T, 3, 1> &eulerXYZreference) {
        return ocs2::rotationErrorInWorld(rotationMatrixBaseToOrigin(eulerXYZcurrent),
                                          rotationMatrixBaseToOrigin(eulerXYZreference));
    }

    /** 当前姿态相对参考姿态的旋转误差，表达在机体系。欧拉角都是 XYZ。 */
    template<typename SCALAR_T>
    Eigen::Matrix<SCALAR_T, 3, 1> rotationErrorInLocalEulerXYZ(const Eigen::Matrix<SCALAR_T, 3, 1> &eulerXYZcurrent,
                                                               const Eigen::Matrix<SCALAR_T, 3, 1> &eulerXYZreference) {
        return ocs2::rotationErrorInLocal(rotationMatrixBaseToOrigin(eulerXYZcurrent),
                                          rotationMatrixBaseToOrigin(eulerXYZreference));
    }
} // namespace switched_model
