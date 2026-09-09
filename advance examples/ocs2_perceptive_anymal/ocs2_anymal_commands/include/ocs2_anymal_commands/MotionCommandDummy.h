//
// Created by rgrandia on 14.10.21.
//
// 动作回放的 Dummy 后端，给本地 MPC + dummy MRT 演示用。
//
// 没有 TrajectoryRequest 服务时走这条路径。它：
// 1. 订阅 <robot>_mpc_observation，拿到当前 MPC 时间
// 2. 把 CSV 局部时间平移到 observation.time + 1s（1s 是通信/求解余量）
// 3. 同时发布目标轨迹和排程步态，两者必须用同一个 startTime
//
// 还订阅 /ocs2_anymal/localTerrain，把可视化 Marker 转成 TerrainPlane 缓存。
// 当前 publishMotion() 并未用这块地形去变形轨迹（离线动作按录制姿态回放），
// 缓存是为了和位姿命令节点保持同一套地形接口。
//
// 若从未收到 observation，会在终端提示并放弃本次发布，避免时间轴对不上。
//

#pragma once

#include <ocs2_mpc/SystemObservation.h>
#include <ocs2_switched_model_interface/terrain/TerrainPlane.h>

#include <ocs2_msgs/msg/mpc_observation.hpp>
#include <ocs2_msgs/msg/mpc_target_trajectories.hpp>
#include <ocs2_switched_model_msgs/msg/scheduled_gait_sequence.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include "ocs2_anymal_commands/MotionCommandInterface.h"
#include "rclcpp/rclcpp.hpp"

namespace switched_model {

class MotionCommandDummy : public MotionCommandInterface {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  MotionCommandDummy(const rclcpp::Node::SharedPtr& node,
                     const std::string& configFile,
                     const std::string& robotName);
  ~MotionCommandDummy() override = default;

  void publishMotion(
      const std::pair<ocs2::TargetTrajectories, Gait>& motion) override;

 private:
  /** 回调线程写入 observationPtr_，与键盘线程用 observationMutex_ 互斥。 */
  void observationCallback(
      const ocs2_msgs::msg::MpcObservation::ConstSharedPtr& msg);

  /**
   * Marker.pose 是 terrain→world。
   * TerrainPlane.orientationWorldToTerrain 是它的转置（world→terrain）。
   */
  void terrainCallback(
      const visualization_msgs::msg::Marker::ConstSharedPtr& msg);

  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<ocs2_msgs::msg::MpcTargetTrajectories>::SharedPtr
      targetTrajectoryPublisher_;
  rclcpp::Publisher<ocs2_switched_model_msgs::msg::ScheduledGaitSequence>::
      SharedPtr gaitSequencePublisher_;

  rclcpp::Subscription<ocs2_msgs::msg::MpcObservation>::SharedPtr
      observationSubscriber_;
  std::mutex observationMutex_;
  std::unique_ptr<ocs2::SystemObservation> observationPtr_;

  rclcpp::Subscription<visualization_msgs::msg::Marker>::SharedPtr
      terrainSubscriber_;
  std::mutex terrainMutex_;
  TerrainPlane localTerrain_;
};

}  // namespace switched_model
