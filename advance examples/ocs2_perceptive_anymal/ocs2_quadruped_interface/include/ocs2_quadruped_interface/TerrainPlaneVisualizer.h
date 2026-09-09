//
// Created by rgrandia on 30.04.20.
//
// 局部地形平面可视化。
//
// TerrainPlaneVisualizer
//   把一块 TerrainPlane 画成半透明平板，发到 /ocs2_anymal/localTerrain。
//   命令层 PoseCommand / Dummy 动作也会订这个话题当“脚下地面”。
//
// TerrainPlaneVisualizerSynchronizedModule
//   求解结束后：取每腿名义落足的第一块平面原点，点数 ≥ 3 时拟合一个平面
//   再交给上面的 visualizer。点数不够则本周期不更新。
//

#pragma once

#include <ocs2_core/thread_support/Synchronized.h>
#include <ocs2_oc/synchronized_module/SolverSynchronizedModule.h>
#include <ocs2_switched_model_interface/core/ComModelBase.h>
#include <ocs2_switched_model_interface/core/KinematicsModelBase.h>
#include <ocs2_switched_model_interface/foot_planner/SwingTrajectoryPlanner.h>
#include <ocs2_switched_model_interface/terrain/TerrainModel.h>

#include <visualization_msgs/msg/marker.hpp>

#include "rclcpp/publisher.hpp"
#include "rclcpp/rclcpp.hpp"

namespace switched_model {

class TerrainPlaneVisualizer {
 public:
  /** Visualization settings (publicly available) */
  std::string frameId_ = "world";  // Frame name all messages are published in
  double planeWidth_ = 1.5;
  double planeLength_ = 1.5;
  double planeThickness_ = 0.005;
  double planeAlpha_ = 0.5;

  explicit TerrainPlaneVisualizer(const rclcpp::Node::SharedPtr& node);

  void update(scalar_t time, const TerrainPlane& terrainPlane);

 private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr
      terrainPublisher_;
};

class TerrainPlaneVisualizerSynchronizedModule
    : public ocs2::SolverSynchronizedModule {
 public:
  TerrainPlaneVisualizerSynchronizedModule(
      const SwingTrajectoryPlanner& swingTrajectoryPlanner,
      const rclcpp::Node::SharedPtr& node);

  void preSolverRun(
      scalar_t initTime, scalar_t finalTime, const vector_t& currentState,
      const ocs2::ReferenceManagerInterface& referenceManager) override{};

  void postSolverRun(const ocs2::PrimalSolution& primalSolution) override;

 private:
  const SwingTrajectoryPlanner* swingTrajectoryPlanner_;
  TerrainPlaneVisualizer planeVisualizer_;
};

}  // namespace switched_model
