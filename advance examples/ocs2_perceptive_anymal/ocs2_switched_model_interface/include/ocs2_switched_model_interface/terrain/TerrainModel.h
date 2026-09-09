//
// Created by rgrandia on 21.04.20.
//
// 地形模型抽象接口。感知 MPC 用它问三件事：
//   1. 局部切平面（沿重力把查询点投到地面）
//   2. 凸落足域 ConvexTerrain（平面 + 2D 边界）
//   3. 可选 SDF（碰撞回避 / 摆动间隙）
//
// 查询点是世界系。penaltyFunction 必须 >=0，给实现用来在几个候选平面里打分
// （例如运动学过伸惩罚）。默认实现的凸地形就是“局部平面 + 空边界”。
// 无限平面实现见 PlanarTerrainModel。
//

#pragma once

#include "ocs2_switched_model_interface/core/SwitchedModel.h"
#include "ocs2_switched_model_interface/terrain/ConvexTerrain.h"
#include "ocs2_switched_model_interface/terrain/SignedDistanceField.h"
#include "ocs2_switched_model_interface/terrain/TerrainPlane.h"

namespace switched_model
{
    /**
     * 局部地形查询接口。平面、凸落足域、SDF 都可以问。
     *
     * This abstract class defines the interface for terrain models.
     */
    class TerrainModel
    {
    public:
        TerrainModel() = default;
        virtual ~TerrainModel() = default;
        TerrainModel(const TerrainModel&) = delete;
        TerrainModel& operator=(const TerrainModel&) = delete;

        /** 沿重力把查询点投到地面，返回该处切平面。无惩罚时用零函数。 */
        TerrainPlane getLocalTerrainAtPositionInWorldAlongGravity(const vector3_t& positionInWorld) const
        {
            return getLocalTerrainAtPositionInWorldAlongGravity(positionInWorld, [](const vector3_t&) { return 0.0; });
        }

        /// Penalty function needs to return values >= 0
        /** 带打分函数的切平面查询。实现可用它在邻域里选更好的落足平面。 */
        virtual TerrainPlane getLocalTerrainAtPositionInWorldAlongGravity(const vector3_t& positionInWorld,
                                                                          std::function<scalar_t(const vector3_t&)>
                                                                          penaltyFunction) const = 0;

        /** 查询点附近的凸落足域。默认：局部平面 + 空边界（无多边形约束）。 */
        ConvexTerrain getConvexTerrainAtPositionInWorld(const vector3_t& positionInWorld) const
        {
            return getConvexTerrainAtPositionInWorld(positionInWorld, [](const vector3_t&) { return 0.0; });
        }

        /// Penalty function needs to return values >= 0
        /** 带打分的凸落足域。默认实现：切平面 + 空边界。 */
        virtual ConvexTerrain getConvexTerrainAtPositionInWorld(const vector3_t& positionInWorld,
                                                                std::function<scalar_t(const vector3_t&)>
                                                                penaltyFunction) const
        {
            return {getLocalTerrainAtPositionInWorldAlongGravity(positionInWorld, std::move(penaltyFunction)), {}};
        }

        /** 若该地形有 SDF 则返回指针，否则 nullptr。 */
        virtual const SignedDistanceField* getSignedDistanceField() const { return nullptr; }

        /** 线段在地面上的最高点（世界系）。平面地形就是两端投影里 z 更大的那个。 */
        virtual vector3_t getHighestObstacleAlongLine(const vector3_t& position1InWorld,
                                                      const vector3_t& position2InWorld) const = 0;

        /**
         * 沿线高度剖面。每个点是 {alpha, height}：alpha∈[0,1] 是从 p1 到 p2 的进度，
         * height 是世界系绝对高度。摆动规划用它检测中间障碍。
         *
         * Returns the height profiles between two points in world frame. Provided as a set of points {alpha, height}, where alpha in [0, 1] is
         * the progress along the line. position1InWorld -> alpha = 0, position2InWorld -> alpha = 1.
         * Height is the absolute height in world frame.
         */
        virtual std::vector<vector2_t> getHeightProfileAlongLine(const vector3_t& position1InWorld,
                                                                 const vector3_t& position2InWorld) const = 0;
    };
} // namespace switched_model
