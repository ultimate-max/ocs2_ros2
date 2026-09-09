/*
 * KinematicsModelBase.h
 *
 *  Created on: Aug 2, 2017
 *      Author: Farbod
 *
 * 四足正运动学接口。本包提供“机体系 ↔ 世界系”的通用组合；
 * 依赖机器人几何的部分（腿根位置、足端位置、雅可比、足端姿态）是纯虚函数。
 *
 * 命名约定：
 *   InBaseFrame   向量在机体系
 *   InOriginFrame 向量在世界系
 *   footIndex     0=LF, 1=RF, 2=LH, 3=RH
 *
 * 雅可比 joint_jacobian_t 是 6×12：上 3 行角速度、下 3 行线速度，对全部 12 关节。
 * 单腿块 joint_jacobian_block_t 是 6×3，只含该腿的 HAA-HFE-KFE。
 *
 * SCALAR_T 可以是 scalar_t 或 ad_scalar_t。
 */

#pragma once

#include <array>

#include "ocs2_switched_model_interface/core/SwitchedModel.h"

namespace switched_model {
    /**
     * 正运动学基类。纯虚函数由具体机器人模型实现。
     * ModelKinematics Base Class
     * @tparam SCALAR_T
     */
    template<typename SCALAR_T>
    class KinematicsModelBase {
    public:
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW

        using joint_jacobian_t = Eigen::Matrix<SCALAR_T, 6, JOINT_COORDINATE_SIZE>;  ///< 6×12，对全部关节
        using joint_jacobian_block_t = Eigen::Matrix<SCALAR_T, 6, 3>;                 ///< 6×3，单腿 HAA-HFE-KFE

        KinematicsModelBase() = default;

        virtual ~KinematicsModelBase() = default;

        virtual KinematicsModelBase<SCALAR_T> *clone() const = 0;

        /** 机身原点到该腿髋关节（leg root）的向量，机体系。与关节角无关。 */
        virtual vector3_s_t<SCALAR_T> baseToLegRootInBaseFrame(size_t footIndex) const = 0;

        /** 该腿髋关节在世界系的位置 */
        vector3_s_t<SCALAR_T> legRootInOriginFrame(size_t footIndex,
                                                   const base_coordinate_s_t<SCALAR_T> &basePose) const;

        /** 腿根坐标系相对世界系的姿态。右侧腿（RF=1, RH=3）会绕 z 转 180°，让 x 朝后、y 朝外。 */
        matrix3_s_t<SCALAR_T> orientationLegRootToOriginFrame(size_t footIndex,
                                                              const base_coordinate_s_t<SCALAR_T> &basePose) const;

        /** 髋关节速度，机体系：v + ω × r_hip */
        vector3_s_t<SCALAR_T> legRootVelocityInBaseFrame(size_t footIndex,
                                                         const base_coordinate_s_t<SCALAR_T> &baseTwistInBaseFrame)
        const;

        /** 髋关节速度，世界系 */
        vector3_s_t<SCALAR_T> legRootVelocityInOriginFrame(size_t footIndex,
                                                           const base_coordinate_s_t<SCALAR_T> &basePoseInOriginFrame,
                                                           const base_coordinate_s_t<SCALAR_T> &baseTwistInBaseFrame)
        const;

        /** 机身原点到足端的向量，机体系。依赖 12 维关节角。 */
        virtual vector3_s_t<SCALAR_T> positionBaseToFootInBaseFrame(size_t footIndex,
                                                                    const joint_coordinate_s_t<SCALAR_T> &
                                                                    jointPositions) const = 0;

        feet_array_t<vector3_s_t<SCALAR_T> > positionBaseToFeetInBaseFrame(
            const joint_coordinate_s_t<SCALAR_T> &jointPositions) const;

        /** 足端在世界系的位置 = p_world + o_R_b * r_base_to_foot */
        vector3_s_t<SCALAR_T> footPositionInOriginFrame(size_t footIndex,
                                                        const base_coordinate_s_t<SCALAR_T> &basePoseInOriginFrame,
                                                        const joint_coordinate_s_t<SCALAR_T> &jointPositions) const;

        feet_array_t<vector3_s_t<SCALAR_T> > feetPositionsInOriginFrame(const base_coordinate_s_t<SCALAR_T> &basePose,
                                                                        const joint_coordinate_s_t<SCALAR_T> &
                                                                        jointPositions) const;

        /** 6×12 雅可比：只在该腿对应的 3 列填非零，其余列为 0 */
        joint_jacobian_t baseToFootJacobianInBaseFrame(size_t footIndex,
                                                       const joint_coordinate_s_t<SCALAR_T> &jointPositions) const;

        /** 该腿 6×3 雅可比块，机体系。上 3 行角速度、下 3 行线速度。 */
        virtual joint_jacobian_block_t baseToFootJacobianBlockInBaseFrame(size_t footIndex,
                                                                          const joint_coordinate_s_t<SCALAR_T> &
                                                                          jointPositions) const = 0;

        /** 足端坐标系相对机体系的姿态 */
        virtual matrix3_s_t<SCALAR_T> footOrientationInBaseFrame(size_t footIndex,
                                                                 const joint_coordinate_s_t<SCALAR_T> &jointPositions)
        const = 0;

        /** 足端坐标系相对世界系的姿态 */
        matrix3_s_t<SCALAR_T> footOrientationInOriginFrame(size_t footIndex,
                                                           const base_coordinate_s_t<SCALAR_T> &basePose,
                                                           const joint_coordinate_s_t<SCALAR_T> &jointPositions) const;

        /** 足端相对机身的速度（不含机身刚体速度），机体系。用雅可比下 3 行 × 该腿 3 个关节速度。 */
        virtual vector3_s_t<SCALAR_T> footVelocityRelativeToBaseInBaseFrame(size_t footIndex,
                                                                            const joint_coordinate_s_t<SCALAR_T> &
                                                                            jointPositions,
                                                                            const joint_coordinate_s_t<SCALAR_T> &
                                                                            jointVelocities) const;

        /** 足端绝对速度，机体系：相对速度 + v + ω × r */
        vector3_s_t<SCALAR_T> footVelocityInBaseFrame(size_t footIndex,
                                                      const base_coordinate_s_t<SCALAR_T> &baseTwistInBaseFrame,
                                                      const joint_coordinate_s_t<SCALAR_T> &jointPositions,
                                                      const joint_coordinate_s_t<SCALAR_T> &jointVelocities) const;

        /** 足端绝对速度，世界系 */
        vector3_s_t<SCALAR_T> footVelocityInOriginFrame(size_t footIndex,
                                                        const base_coordinate_s_t<SCALAR_T> &basePoseInOriginFrame,
                                                        const base_coordinate_s_t<SCALAR_T> &baseTwistInBaseFrame,
                                                        const joint_coordinate_s_t<SCALAR_T> &jointPositions,
                                                        const joint_coordinate_s_t<SCALAR_T> &jointVelocities) const;

        /** 足端绝对速度，表达在足端坐标系 */
        vector3_s_t<SCALAR_T> footVelocityInFootFrame(size_t footIndex,
                                                      const base_coordinate_s_t<SCALAR_T> &baseTwistInBaseFrame,
                                                      const joint_coordinate_s_t<SCALAR_T> &jointPositions,
                                                      const joint_coordinate_s_t<SCALAR_T> &jointVelocities) const;

        feet_array_t<vector3_s_t<SCALAR_T> > feetVelocitiesInOriginFrame(
            const base_coordinate_s_t<SCALAR_T> &basePoseInOriginFrame,
            const base_coordinate_s_t<SCALAR_T> &baseTwistInBaseFrame,
            const joint_coordinate_s_t<SCALAR_T> &jointPositions,
            const joint_coordinate_s_t<SCALAR_T> &jointVelocities) const;

        struct CollisionSphere {
            vector3_s_t<SCALAR_T> position;  ///< 球心，坐标系由调用的函数决定
            SCALAR_T radius;
        };

        /** 碰撞球在世界系。默认实现：把基类 collisionSpheresInBaseFrame 旋过去。 */
        std::vector<CollisionSphere> collisionSpheresInOriginFrame(
            const base_coordinate_s_t<SCALAR_T> &basePoseInOriginFrame,
            const joint_coordinate_s_t<SCALAR_T> &jointPositions) const;

        /** 碰撞球在机体系。默认返回空；机器人模型可覆盖。不含足端本身。 */
        virtual std::vector<CollisionSphere> collisionSpheresInBaseFrame(
            const joint_coordinate_s_t<SCALAR_T> &jointPositions) const;
    };

    extern template class KinematicsModelBase<scalar_t>;
    extern template class KinematicsModelBase<ad_scalar_t>;
} // end of namespace switched_model
