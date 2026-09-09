/*
 * ConvexTerrain → RViz MarkerArray。边界先从地形系变回世界系，再闭合多边形。
 */

#include "segmented_planes_terrain_model/SegmentedPlanesTerrainVisualization.h"

#include <ocs2_ros_interfaces/visualization/VisualizationHelpers.h>

namespace switched_model
{
    visualization_msgs::msg::MarkerArray getConvexTerrainMarkers(const ConvexTerrain& convexTerrain, ocs2::Color color,
                                                                 double linewidth,
                                                                 double normalLength)
    {
        visualization_msgs::msg::MarkerArray markerArray;
        markerArray.markers.reserve(2);

        // Mark the surface normal
        // 法向是地形系 z 轴在世界系的方向，画在投影点上。
        const vector3_t surfaceNormal = normalLength * surfaceNormalInWorld(convexTerrain.plane);
        markerArray.markers.emplace_back(
            ocs2::getArrowAtPointMsg(surfaceNormal, convexTerrain.plane.positionInWorld, color));

        // Polygon message
        if (!convexTerrain.boundary.empty())
        {
            std::vector<geometry_msgs::msg::Point> boundary;
            boundary.reserve(convexTerrain.boundary.size() + 1);
            for (const auto& point : convexTerrain.boundary)
            {
                const auto& pointInWorldFrame = positionInWorldFrameFromPositionInTerrain(
                    {point.x(), point.y(), 0.0}, convexTerrain.plane);
                boundary.emplace_back(ocs2::getPointMsg(pointInWorldFrame));
            }
            // Close the polygon
            const auto& pointInWorldFrame = positionInWorldFrameFromPositionInTerrain(
                {convexTerrain.boundary.front().x(), convexTerrain.boundary.front().y(), 0.0}, convexTerrain.plane);
            boundary.emplace_back(ocs2::getPointMsg(pointInWorldFrame));

            markerArray.markers.emplace_back(ocs2::getLineMsg(std::move(boundary), color, linewidth));
        }

        return markerArray;
    }
} // namespace switched_model
