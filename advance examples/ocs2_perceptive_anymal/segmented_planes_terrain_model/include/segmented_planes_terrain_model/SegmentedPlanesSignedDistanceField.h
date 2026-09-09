//
// Created by rgrandia on 17.03.22.
//
// 高程图 SDF 的薄封装，实现 switched_model::SignedDistanceField。
//
// 真正算场的是 grid_map::SignedDistanceField：对 elevation 层做 3D 有符号距离。
// 值为正表示在障碍/地面之外，负表示在内部；梯度指向距离增加的方向。
//
// 谁用：
//   CollisionAvoidanceCost   机身/大腿不要钻进地形
//   FootPhase / 摆动规划      抬腿高度要越过沿线障碍
//
// 本类本身不订阅 ROS。SegmentedPlanesTerrainModel::createSignedDistanceBetween()
// 会先裁一块子图再构造它，避免整张大地图都进距离场。
//

#pragma once

#include <ocs2_switched_model_interface/terrain/SignedDistanceField.h>

#include <grid_map_sdf/SignedDistanceField.hpp>

namespace switched_model {

/**
 * Simple wrapper class to implement the switched_model::SignedDistanceField
 * interface. See the forwarded function for documentation.
 *
 * 把 grid_map SDF 接到 TerrainModel 的虚接口上，查询点一律世界系。
 */
class SegmentedPlanesSignedDistanceField : public SignedDistanceField {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  /**
   * @param gridMap         已含高程层的地图（通常是裁过的 submap）
   * @param elevationLayer  层名，感知栈里固定为 "elevation"
   * @param minHeight       留给接口的下界；当前 grid_map API 建场只用 maxHeight
   * @param maxHeight       距离场在高程之上延伸到的高度
   */
  SegmentedPlanesSignedDistanceField(const grid_map::GridMap& gridMap,
                                     const std::string& elevationLayer,
                                     double minHeight, double maxHeight)
      : gridMap_(gridMap) {
    sdf_.calculateSignedDistanceField(gridMap_, elevationLayer, maxHeight);
  }

  ~SegmentedPlanesSignedDistanceField() override = default;
  SegmentedPlanesSignedDistanceField* clone() const override {
    return new SegmentedPlanesSignedDistanceField(*this);
  };

  /** 查询点到地形表面的有符号距离（米）。 */
  switched_model::scalar_t value(
      const switched_model::vector3_t& position) const override {
    return sdf_.getDistanceAt(position);
  }

  /** 距离场梯度，世界系。碰撞代价用它做线性化。 */
  switched_model::vector3_t derivative(
      const switched_model::vector3_t& position) const override {
    return sdf_.getDistanceGradientAt(position);
  }

  std::pair<switched_model::scalar_t, switched_model::vector3_t>
  valueAndDerivative(const switched_model::vector3_t& position) const override {
    return {value(position), derivative(position)};
  }

  grid_map::SignedDistanceField& asGridmapSdf() { return sdf_; }
  const grid_map::SignedDistanceField& asGridmapSdf() const { return sdf_; }
  /** 原高程图，可视化点云时用来填 frame_id / 时间戳。 */
  const grid_map::GridMap& gridMap() const {return gridMap_; } 

 protected:
  SegmentedPlanesSignedDistanceField(
      const SegmentedPlanesSignedDistanceField& other)
      : sdf_(other.sdf_){};

 private:
  grid_map::SignedDistanceField sdf_;
  grid_map::GridMap gridMap_;
};

}  // namespace switched_model
