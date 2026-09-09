//
// Created by rgrandia on 23.06.20.
//
// TerrainModel 的感知实现：凸平面分割结果 → 落足点附近的局部平面 / 凸地形 / SDF。
//
// 普通 MPC 默认用一块水平面（PlanarTerrainModel）。感知 / loopshaping demo
// （ocs2_anymal_loopshaping_mpc）改用本类，这样摆动规划、落足约束、碰撞回避
// 都能看见台阶和缝隙，而不是假装地面永远是平的。
//
// 输入 PlanarTerrain 来自 convex_plane_decomposition：
//   - planarRegions：若干平面块（边界 + 平面→世界的位姿）
//   - gridMap：带 "elevation" 层的高程图
//
// 查询约定：
//   - 查询点在世界系。沿重力（世界 -z）投到平面上，不是沿平面法向。
//   - TerrainPlane.orientationWorldToTerrain 是 world→terrain，法向是地形系 z。
//   - ConvexTerrain.boundary 在地形系 x-y，原点是本次投影点（不是平面块原点），
//     这样落足约束可以写成“待在局部凸多边形里”。
//   - SDF 构造时不会自动生成，要再调 createSignedDistanceBetween()。
//     CollisionAvoidanceCost 和摆动规划通过 getSignedDistanceField() 取它。
//
// 在线路径：SegmentedPlanesTerrainModelRos 订阅分割话题，TerrainReceiver
// 在每次 MPC 求解前把最新模型 reset 进去。离线 demo 则直接用图像生成 PlanarTerrain。
//

#pragma once

#include <ocs2_switched_model_interface/terrain/TerrainModel.h>

#include <convex_plane_decomposition/PlanarRegion.h>

#include "segmented_planes_terrain_model/SegmentedPlanesSignedDistanceField.h"

namespace switched_model {

class SegmentedPlanesTerrainModel : public switched_model::TerrainModel {
 public:
  /** 拿走一份分割结果。内部只存引用到 elevation 层，不再改 grid map。 */
  SegmentedPlanesTerrainModel(convex_plane_decomposition::PlanarTerrain planarTerrain);

  /**
   * 查询点沿重力投到最近/最优平面块，返回该处的局部切平面。
   * penaltyFunction 必须 ≥ 0，用来在若干候选平面之间加权（例如惩罚离上次落足太远）。
   * 找不到任何平面时抛 std::runtime_error。
   */
  TerrainPlane getLocalTerrainAtPositionInWorldAlongGravity(const vector3_t& positionInWorld,
                                                            std::function<scalar_t(const vector3_t&)> penaltyFunction) const override;

  using switched_model::TerrainModel::getConvexTerrainAtPositionInWorld;
  /**
   * 同上选平面，再在平面块边界内长出一个凸多边形，作为落足可行域。
   * 多边形原点移到投影点：boundary 是相对投影点的地形系 x-y。
   */
  ConvexTerrain getConvexTerrainAtPositionInWorld(const vector3_t& positionInWorld,
                                                  std::function<scalar_t(const vector3_t&)> penaltyFunction) const override;

  /**
   * 在 [min, max] 包围盒上建 SDF。XY 会先裁到高程图范围，Z 是距离场高度区间。
   * 裁子图失败时只打日志，signedDistanceField_ 保持为空。
   */
  void createSignedDistanceBetween(const Eigen::Vector3d& minCoordinates, const Eigen::Vector3d& maxCoordinates);

  /** 尚未调用 createSignedDistanceBetween() 时返回 nullptr。 */
  const SegmentedPlanesSignedDistanceField* getSignedDistanceField() const override { return signedDistanceField_.get(); }

  /** 线段 XY 投影上的最高高程点。查图失败则退回两端里 z 更大的那个查询点。 */
  vector3_t getHighestObstacleAlongLine(const vector3_t& position1InWorld, const vector3_t& position2InWorld) const override;

  /**
   * 沿线高程剖面：点是 {alpha, height}，alpha∈[0,1] 从 position1 到 position2，
   * height 是世界系绝对高度。XY 间距小于地图分辨率时只返回两端同一高度。
   */
  std::vector<vector2_t> getHeightProfileAlongLine(const vector3_t& position1InWorld, const vector3_t& position2InWorld) const override;

  const convex_plane_decomposition::PlanarTerrain& planarTerrain() const { return planarTerrain_; }

 private:
  const convex_plane_decomposition::PlanarTerrain planarTerrain_;
  std::unique_ptr<SegmentedPlanesSignedDistanceField> signedDistanceField_;
  const grid_map::Matrix* const elevationData_;
};

}  // namespace switched_model
