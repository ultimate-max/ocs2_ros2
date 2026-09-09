//
// Created by rgrandia on 24.06.20.
//
// 把 ConvexTerrain 画成 RViz Marker：一条表面法向箭头 + 一圈闭合多边形。
//
// ConvexTerrain.boundary 存在地形系 x-y、原点是投影点，这里要先变回世界系
// 才能发给 RViz。多边形会把第一个点再追加一次以闭合。
//
// 本文件只生成 Marker，不创建 publisher。谁需要显示（例如 dummy 可视化）
// 自己把返回值发出去。
//

#pragma once

#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <ocs2_ros_interfaces/visualization/VisualizationColors.h>
#include <ocs2_switched_model_interface/terrain/ConvexTerrain.h>

namespace switched_model {

/**
 * 生成两条 Marker：法向箭头 + 世界系闭合折线。
 * @param linewidth     多边形线宽（米）
 * @param normalLength  法向箭头长度（米）
 */
visualization_msgs::msg::MarkerArray getConvexTerrainMarkers(const ConvexTerrain& convexTerrain, ocs2::Color color, double linewidth,
                                                        double normalLength);

}  // namespace switched_model
