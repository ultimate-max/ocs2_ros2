//
// Created by rgrandia on 17.02.22.
//
// 选落足点时的近似运动学惩罚（不是 MPC 运行代价）。
//
// 两项平方和，再乘 kinematicPenaltyWeight：
//   1. 腿过伸：||p_foot_in_hip|| > maxLegExtension 的超出部分
//   2. 内收：足端在髋系里沿 “重力 × 髋 x轴” 方向落到身体内侧的距离
//      （防止脚踩到肚子底下）
//
// 髋系约定：绕髋 x 轴正向转动应让腿向外张。重力在世界系是 (0,0,-1)。
// SwingTrajectoryPlanner::selectNominalFootholdTerrain 把它当作 TerrainModel
// 的 penaltyFunction，在着地和离地两个髋位姿上各评一次。
//

#pragma once

#include "ocs2_switched_model_interface/core/SwitchedModel.h"

namespace switched_model {
    /**
     * 过伸 + 内收的二次惩罚配置。
     *
     * Configuration for the kinematic penalty taking into account:
     *  - maximum leg extension
     *  - the hip not rotation inwards w.r.t gravity. Prevents placing the foot too far below the body.
     */
    struct ApproximateKinematicsConfig {
        scalar_t maxLegExtension;
        scalar_t kinematicPenaltyWeight;
    };

    /**
     * 髋系版本。footPositionInHip、gravityNormalInHip 都在髋坐标系。
     *
     * Compute the kinematic foot placement penalty.
     *
     * @param footPositionInHip : relative foot position in the hip frame
     * @param gravityNormalInHip : gravity vector expressed in the hip frame
     * @param config : settings
     * @return positive kinematic penalty value.
     */
    scalar_t computeKinematicPenalty(const vector3_t &footPositionInHip, const vector3_t &gravityNormalInHip,
                                     const ApproximateKinematicsConfig &config);

    /**
     * 世界系版本：先把足端变到髋系，重力 (0,0,-1) 也旋到髋系。
     *
     * Compute the kinematic foot placement penalty.
     *
     * @param footPositionInWorld : foot position in the world frame
     * @param hipPositionInWorld : hip position in the world frame
     * @param rotationHipToWorld : rotation hip to world. Rotation around the positive x-axis of the hip frame should make the leg rotate
     * outwards.
     * @param config : settings
     * @return positive kinematic penalty value.
     */
    scalar_t computeKinematicPenalty(const vector3_t &footPositionInWorld, const vector3_t &hipPositionInWorld,
                                     const matrix3_t &rotationHipToWorld, const ApproximateKinematicsConfig &config);
} // namespace switched_model
