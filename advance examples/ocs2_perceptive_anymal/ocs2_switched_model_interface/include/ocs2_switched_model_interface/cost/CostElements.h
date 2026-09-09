//
// Created by rgrandia on 19.07.22.
//
// 运动跟踪目标的打包结构。MotionTrackingCost 的误差向量就是 asVector()。
//
// 布局（总长 Size() = 12 + 4×15 = 72）：
//   [ eulerXYZ(3), comPosition(3), comAngularVelocity(3), comLinearVelocity(3),
//     对每条腿: jointPos(3), footPos(3), jointVel(3), footVel(3), contactForce(3) ]
//
// 坐标系约定（与 computeMotionTargets 一致）：
//   comPosition / footPosition / footVelocity / 机身速度 → origin/世界系
//   jointPosition / jointVelocity → 关节空间
//   contactForce → 机体系（input 里的 λ）
//

#pragma once

namespace switched_model {
    /** 一份可自动微分的跟踪目标。SCALAR_T 可以是 double 或 CppAD 类型。 */
    template<typename SCALAR_T>
    struct CostElements {
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW
        vector3_s_t<SCALAR_T> eulerXYZ{vector3_s_t<SCALAR_T>::Zero()};
        vector3_s_t<SCALAR_T> comPosition{vector3_s_t<SCALAR_T>::Zero()};
        vector3_s_t<SCALAR_T> comAngularVelocity{vector3_s_t<SCALAR_T>::Zero()};
        vector3_s_t<SCALAR_T> comLinearVelocity{vector3_s_t<SCALAR_T>::Zero()};
        feet_array_t<vector3_s_t<SCALAR_T> > jointPosition{
            constantFeetArray<vector3_s_t<SCALAR_T> >(vector3_s_t<SCALAR_T>::Zero())
        };
        feet_array_t<vector3_s_t<SCALAR_T> > footPosition{
            constantFeetArray<vector3_s_t<SCALAR_T> >(vector3_s_t<SCALAR_T>::Zero())
        };
        feet_array_t<vector3_s_t<SCALAR_T> > jointVelocity{
            constantFeetArray<vector3_s_t<SCALAR_T> >(vector3_s_t<SCALAR_T>::Zero())
        };
        feet_array_t<vector3_s_t<SCALAR_T> > footVelocity{
            constantFeetArray<vector3_s_t<SCALAR_T> >(vector3_s_t<SCALAR_T>::Zero())
        };
        feet_array_t<vector3_s_t<SCALAR_T> > contactForce{
            constantFeetArray<vector3_s_t<SCALAR_T> >(vector3_s_t<SCALAR_T>::Zero())
        };

        static size_t Size() {
            constexpr size_t baseTargets = 12;
            constexpr size_t legTargets = 15;
            return baseTargets + NUM_CONTACT_POINTS * legTargets;
        }

        /** 按固定顺序拼成列向量，权重向量必须用同一顺序。 */
        Eigen::Matrix<SCALAR_T, -1, 1> asVector() const {
            constexpr size_t baseTargets = 12;
            constexpr size_t legTargets = 15;
            constexpr size_t costVectorLength = baseTargets + NUM_CONTACT_POINTS * legTargets;

            Eigen::Matrix<SCALAR_T, -1, 1> v(costVectorLength);

            // Base
            v.head(baseTargets) << eulerXYZ, comPosition, comAngularVelocity, comLinearVelocity;

            // Legs
            for (int leg = 0; leg < NUM_CONTACT_POINTS; ++leg) {
                v.segment(baseTargets + leg * legTargets, legTargets) << jointPosition[leg], footPosition[leg],
                        jointVelocity[leg], footVelocity[leg],
                        contactForce[leg];
            }
            return v;
        }
    };
} // namespace switched_model
