//
// Created by rgrandia on 24.06.20.
//
// SegmentedPlanesTerrainModel 的 ROS 包装：订阅平面分割话题，更新地形模型。
//
// 话题：
//   订阅 /convex_plane_decomposition_ros/planar_terrain
//   发布 /convex_plane_decomposition_ros/signed_distance_field
//       （SDF 近表面点云，给 RViz 看，不是给 MPC 用的）
//
// 线程模型（为什么要 move 走所有权）：
//   回调在 ROS 线程里构造完整模型（含 SDF）；MPC 在求解前调 getTerrainModel()
//   把指针拿走。拿走之后内部变空，下一帧没有新消息就不会重复 reset。
//   TerrainReceiverSynchronizedModule::preSolverRun() 就是这样接的。
//
// SDF 包围盒：
//   默认用整张高程图 XY，z 再上下扩 0.1 m；也可用 createSignedDistanceBetween()
//   从外部指定（例如只算机器人周围）。真正建场发生在下一次分割回调里。
//
// 感知 MPC 节点（quadrupedLoopshapingMpcNode）会挂上 TerrainReceiver；
// 离线 perceptive demo 不走本类，直接构造 SegmentedPlanesTerrainModel。
//

#pragma once

#include <ocs2_core/misc/Benchmark.h>

#include <convex_plane_decomposition_msgs/msg/planar_terrain.hpp>
#include <mutex>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include "SegmentedPlanesTerrainModel.h"
#include "rclcpp/rclcpp.hpp"

namespace switched_model {

class SegmentedPlanesTerrainModelRos {
 public:
  SegmentedPlanesTerrainModelRos(const rclcpp::Node::SharedPtr& node);

  ~SegmentedPlanesTerrainModelRos();

  /// Extract the latest terrain model. Resets internal model to a nullptr
  /** 取出最新模型并清空内部指针。没有新回调时返回 nullptr。 */
  std::unique_ptr<SegmentedPlanesTerrainModel> getTerrainModel();

  /** 记下下次建 SDF 时用的包围盒。不会立刻计算，等下一条分割消息。 */
  void createSignedDistanceBetween(const Eigen::Vector3d& minCoordinates,
                                   const Eigen::Vector3d& maxCoordinates);

  /** 若回调里生成了点云，发布到 signed_distance_field 话题。 */
  void publish();
  /**
   * 把 SDF 转成 PointCloud2。condition(sdfValue) 为真的体素才写入。
   * 回调里筛的是 [-0.05, 0]，即贴着表面的一层，便于 RViz 看地形轮廓。
   */
  static void toPointCloud(
      const SegmentedPlanesSignedDistanceField& segmentedPlanesSignedDistanceField,
      sensor_msgs::msg::PointCloud2& pointCloud, size_t decimation,
      const std::function<bool(float)>& condition);

 private:
  void callback(
      const convex_plane_decomposition_msgs::msg::PlanarTerrain::ConstSharedPtr&
          msg);

  std::pair<Eigen::Vector3d, Eigen::Vector3d> getSignedDistanceRange(
      const grid_map::GridMap& gridMap, const std::string& elevationLayer);

  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<convex_plane_decomposition_msgs::msg::PlanarTerrain>::
      SharedPtr terrainSubscriber_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr
      distanceFieldPublisher_;

  std::mutex updateMutex_;
  std::atomic_bool terrainUpdated_;
  std::unique_ptr<SegmentedPlanesTerrainModel> terrainPtr_;

  std::mutex updateCoordinatesMutex_;
  Eigen::Vector3d minCoordinates_;
  Eigen::Vector3d maxCoordinates_;
  bool externalCoordinatesGiven_;

  std::mutex pointCloudMutex_;
  std::unique_ptr<sensor_msgs::msg::PointCloud2> pointCloud2MsgPtr_;

  ocs2::benchmark::RepeatedTimer callbackTimer_;
};

}  // namespace switched_model
