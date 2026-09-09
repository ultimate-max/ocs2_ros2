/*
 * TerrainModel 的感知实现。头文件 SegmentedPlanesTerrainModel.h 有坐标系说明。
 *
 * 本文件只做查询，不跑分割：
 *   1. 在 planarRegions 里选一块平面（沿重力投影 + penalty）
 *   2. 需要落足域时，在边界内长凸包并平移到投影点
 *   3. 需要 SDF 时，裁高程子图再交给 SegmentedPlanesSignedDistanceField
 * 高程层名字固定为 "elevation"，与平面分割节点的约定一致。
 */

#include "segmented_planes_terrain_model/SegmentedPlanesTerrainModel.h"

#include <algorithm>

#include <convex_plane_decomposition/ConvexRegionGrowing.h>
#include <convex_plane_decomposition/SegmentedPlaneProjection.h>

#include <grid_map_filters_rsl/lookup.hpp>

namespace switched_model
{
    namespace
    {
        const std::string elevationLayerName = "elevation";
    } // namespace

    SegmentedPlanesTerrainModel::SegmentedPlanesTerrainModel(convex_plane_decomposition::PlanarTerrain planarTerrain)
        : planarTerrain_(std::move(planarTerrain)),
          signedDistanceField_(nullptr),
          elevationData_(&planarTerrain_.gridMap.get(elevationLayerName))
    {
    }

    TerrainPlane SegmentedPlanesTerrainModel::getLocalTerrainAtPositionInWorldAlongGravity(
        const vector3_t& positionInWorld, std::function<scalar_t(const vector3_t&)> penaltyFunction) const
    {
        // 选一块平面：投影点在世界系，姿态取平面→世界旋转的转置（= world→terrain）。
        const auto projection = getBestPlanarRegionAtPositionInWorld(positionInWorld, planarTerrain_.planarRegions,
                                                                     std::move(penaltyFunction));
        if (projection.regionPtr == nullptr)
        {
            throw std::runtime_error("[SegmentedPlanesTerrainModel] no region found");
        }

        return TerrainPlane{
            projection.positionInWorld, projection.regionPtr->transformPlaneToWorld.linear().transpose()
        };
    }

    ConvexTerrain SegmentedPlanesTerrainModel::getConvexTerrainAtPositionInWorld(
        const vector3_t& positionInWorld, std::function<scalar_t(const vector3_t&)> penaltyFunction) const
    {
        const auto projection = getBestPlanarRegionAtPositionInWorld(positionInWorld, planarTerrain_.planarRegions,
                                                                     std::move(penaltyFunction));
        if (projection.regionPtr == nullptr)
        {
            throw std::runtime_error("[SegmentedPlanesTerrainModel] no region found");
        }

        // Convert boundary and projection to terrain frame
        // 16 顶点、1.05 扩张：在可能非凸的平面块里长一个较小的凸多边形，给落足约束用。
        const int numberOfVertices = 16; // Multiple of 4 is nice for symmetry.
        const double growthFactor = 1.05;
        const auto convexRegion = convex_plane_decomposition::growConvexPolygonInsideShape(
            projection.regionPtr->boundaryWithInset.boundary, projection.positionInTerrainFrame, numberOfVertices,
            growthFactor);

        // Return convex region with origin at the projection
        ConvexTerrain convexTerrain;
        convexTerrain.plane = {
            projection.positionInWorld,
            projection.regionPtr->transformPlaneToWorld.linear().transpose()
        }; // Origin is at the projection
        convexTerrain.boundary.reserve(convexRegion.size());
        for (const auto& point : convexRegion)
        {
            convexTerrain.boundary.emplace_back(point.x() - projection.positionInTerrainFrame.x(),
                                                point.y() - projection.positionInTerrainFrame.y());
            // Shift points to new origin
        }
        return convexTerrain;
    }

    void SegmentedPlanesTerrainModel::createSignedDistanceBetween(const Eigen::Vector3d& minCoordinates,
                                                                  const Eigen::Vector3d& maxCoordinates)
    {
        // Compute coordinates of submap
        // XY 先投到地图内再裁子图；Z 直接传给 SDF 作为高度区间。
        const auto minXY =
            grid_map::lookup::projectToMapWithMargin(planarTerrain_.gridMap,
                                                     grid_map::Position(minCoordinates.x(), minCoordinates.y()));
        const auto maxXY =
            grid_map::lookup::projectToMapWithMargin(planarTerrain_.gridMap,
                                                     grid_map::Position(maxCoordinates.x(), maxCoordinates.y()));
        const auto centerXY = 0.5 * (minXY + maxXY);
        const auto lengths = maxXY - minXY;

        bool success = true;
        grid_map::GridMap subMap = planarTerrain_.gridMap.getSubmap(centerXY, lengths, success);
        if (success)
        {
            signedDistanceField_ =
                std::make_unique<SegmentedPlanesSignedDistanceField>(subMap, elevationLayerName, minCoordinates.z(),
                                                                     maxCoordinates.z());
        }
        else
        {
            std::cerr << "[SegmentedPlanesTerrainModel] Failed to get subMap" << std::endl;
        }
    }

    vector3_t SegmentedPlanesTerrainModel::getHighestObstacleAlongLine(const vector3_t& position1InWorld,
                                                                       const vector3_t& position2InWorld) const
    {
        // 只看 XY 线段上的 elevation 最大值，给摆动腿判断“中间鼓起来多高”。
        const auto result = grid_map::lookup::maxValueBetweenLocations(
            {position1InWorld.x(), position1InWorld.y()}, {position2InWorld.x(), position2InWorld.y()},
            planarTerrain_.gridMap, *elevationData_);
        if (result.isValid)
        {
            return {result.position.x(), result.position.y(), result.value};
        }
        else
        {
            // return highest query point if the map didn't work.
            // 查图失败时退回两端较高者，避免当成“中间没有障碍”。
            if (position1InWorld.z() > position2InWorld.z())
            {
                return position1InWorld;
            }
            else
            {
                return position2InWorld;
            }
        }
    }

    std::vector<vector2_t> SegmentedPlanesTerrainModel::getHeightProfileAlongLine(const vector3_t& position1InWorld,
        const vector3_t& position2InWorld) const
    {
        const vector2_t diff2d = position2InWorld.head<2>() - position1InWorld.head<2>();
        const scalar_t diffSquareNorm = diff2d.squaredNorm();
        const auto resolution = planarTerrain_.gridMap.getResolution();

        if (diffSquareNorm > (resolution * resolution))
        {
            // norm(p2-p1)_XY > resolution
            const auto pointsOnLine =
                grid_map::lookup::valuesBetweenLocations({position1InWorld.x(), position1InWorld.y()},
                                                         {position2InWorld.x(), position2InWorld.y()},
                                                         planarTerrain_.gridMap, *elevationData_);

            std::vector<vector2_t> heightProfile;
            heightProfile.reserve(pointsOnLine.size());

            for (const auto& point : pointsOnLine)
            {
                const vector2_t pointDiff = point.head<2>() - position1InWorld.head<2>();
                const scalar_t lineProgress = pointDiff.dot(diff2d) / diffSquareNorm;
                if (lineProgress >= 0.0 && lineProgress <= 1.0)
                {
                    heightProfile.push_back({lineProgress, point.z()});
                }
            }

            return heightProfile;
        }
        else
        {
            // 水平距离小于一格：剖面退化成两端同一高度。
            grid_map::Index index;
            planarTerrain_.gridMap.getIndex({position1InWorld.x(), position1InWorld.y()}, index);
            scalar_t heightData = (*elevationData_)(index(0), index(1));
            return {{0.0, heightData}, {1.0, heightData}};
        }
    }
} // namespace switched_model
