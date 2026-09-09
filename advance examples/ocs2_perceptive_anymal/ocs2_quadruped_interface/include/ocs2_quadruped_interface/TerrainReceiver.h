//
// Created by rgrandia on 28.09.20.
//
// 把 ROS 上的分段平面地形写进 MPC 用的 TerrainModel。
//
// 内部是 SegmentedPlanesTerrainModelRos：订平面分割结果。
// 每次求解前（preSolverRun）：
//   - 若有新地形，reset 到 ModeScheduleManager 持有的 Synchronized<TerrainModel>
//   - 再调用 segmentedPlanesRos_->publish()（例如 SDF 点云）
//
// 没有新消息时什么都不改，求解器继续用上一份地形。
//

#pragma once

#include "rclcpp/rclcpp.hpp"
#include "rclcpp/publisher.hpp"

#include <ocs2_core/thread_support/Synchronized.h>
#include <ocs2_oc/synchronized_module/SolverSynchronizedModule.h>

#include <ocs2_switched_model_interface/terrain/TerrainModel.h>

#include <segmented_planes_terrain_model/SegmentedPlanesTerrainModelRos.h>

namespace switched_model {

class TerrainReceiverSynchronizedModule : public ocs2::SolverSynchronizedModule {
 public:
  TerrainReceiverSynchronizedModule(ocs2::Synchronized<TerrainModel>& terrainModel, const rclcpp::Node::SharedPtr &node);
  ~TerrainReceiverSynchronizedModule() override = default;

  void preSolverRun(scalar_t initTime, scalar_t finalTime, const vector_t& currentState,
                    const ocs2::ReferenceManagerInterface& referenceManager) override;

  void postSolverRun(const ocs2::PrimalSolution& primalSolution) override{};

 private:
  ocs2::Synchronized<TerrainModel>* terrainModelPtr_;
  std::unique_ptr<switched_model::SegmentedPlanesTerrainModelRos> segmentedPlanesRos_;
};

}  // namespace switched_model
