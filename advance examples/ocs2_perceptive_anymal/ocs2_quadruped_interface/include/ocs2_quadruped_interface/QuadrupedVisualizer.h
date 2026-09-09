//
// Created by rgrandia on 13.02.19.
//
// Dummy MRT 的 RViz 可视化：当前状态、期望轨迹、MPC 优化轨迹。
//
// 作为 ocs2::DummyObserver，每次 dummy 更新时：
//   publishObservation          足端、力、支撑多边形、碰撞球、TF / joint_states
//   publishDesiredTrajectory    TargetTrajectories（代价跟踪的参考）
//   publishOptimizedStateTrajectory  求解器吐出的状态轨迹 + 未来落足点
//
// 话题都在 /ocs2_anymal/... 下。观察时间间隔小于 1/maxUpdateFrequency 会跳过。
// 状态只取前 STATE_DIM（24）维，loopshaping dummy 会先把增广状态拆开再进来。
//

#pragma once

#include <ocs2_ros_interfaces/mrt/DummyObserver.h>
#include <ocs2_ros_interfaces/visualization/VisualizationColors.h>
#include <ocs2_switched_model_interface/core/KinematicsModelBase.h>
#include <ocs2_switched_model_interface/core/SwitchedModel.h>
#include <tf2_ros/transform_broadcaster.hpp>

#include <robot_state_publisher/robot_state_publisher.hpp>

#include "ocs2_quadruped_interface/QuadrupedTfPublisher.h"
#include "rclcpp/rclcpp.hpp"

// Additional messages not in the helpers file
#include <geometry_msgs/msg/pose_array.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

namespace switched_model {

class QuadrupedVisualizer : public ocs2::DummyObserver {
 public:
  using kinematic_model_t = KinematicsModelBase<scalar_t>;

  /** Visualization settings (publicly available) */
  std::string frameId_ = "world";  // Frame name all messages are published in
  scalar_t footMarkerDiameter_ = 0.03;  // Size of the spheres at the feet
  scalar_t footAlphaWhenLifted_ = 0.3;  // Alpha value when a foot is lifted.
  scalar_t forceScale_ = 1000.0;        // Vector scale in N/m
  scalar_t velScale_ = 20.0;            // Vector scale in m/s
  scalar_t copMarkerDiameter_ =
      0.03;  // Size of the sphere at the center of pressure
  scalar_t supportPolygonLineWidth_ =
      0.005;  // LineThickness for the support polygon
  scalar_t trajectoryLineWidth_ = 0.01;  // LineThickness for trajectories
  feet_array_t<ocs2::Color> feetColorMap_ = {
      ocs2::Color::blue, ocs2::Color::orange, ocs2::Color::yellow,
      ocs2::Color::purple};  // Colors for markers per feet

  /**
   *
   * @param kinematicModel
   * @param comModel
   * @param n
   * @param maxUpdateFrequency : maximum publish frequency measured in MPC time.
   *
   * jointNames / baseName 交给 QuadrupedTfPublisher 发 TF 和 joint_states。
   */
  QuadrupedVisualizer(const kinematic_model_t& kinematicModel,
                      std::vector<std::string> jointNames, std::string baseName,
                      const rclcpp::Node::SharedPtr& node,
                      scalar_t maxUpdateFrequency = 1000.0);

  ~QuadrupedVisualizer() override = default;

  void update(const ocs2::SystemObservation& observation,
              const ocs2::PrimalSolution& primalSolution,
              const ocs2::CommandData& command) override;

  /** 按时间间隔回放一段观察序列（speed 为播放倍率）。 */
  void publishTrajectory(
      const std::vector<ocs2::SystemObservation>& system_observation_array,
      scalar_t speed = 1.0);

  void publishObservation(rclcpp::Time timeStamp,
                          const ocs2::SystemObservation& observation);

  void publishDesiredTrajectory(
      rclcpp::Time timeStamp,
      const ocs2::TargetTrajectories& targetTrajectories) const;

  void publishOptimizedStateTrajectory(
      rclcpp::Time timeStamp, const scalar_array_t& mpcTimeTrajectory,
      const vector_array_t& mpcStateTrajectory,
      const ocs2::ModeSchedule& modeSchedule) const;

 private:
  void publishCartesianMarkers(rclcpp::Time timeStamp,
                               const contact_flag_t& contactFlags,
                               const feet_array_t<vector3_t>& feetPosition,
                               const feet_array_t<vector3_t>& feetForce) const;
  void publishEndEffectorPoses(
      rclcpp::Time timeStamp, const feet_array_t<vector3_t>& feetPositions,
      const feet_array_t<Eigen::Quaternion<scalar_t>>& feetOrientations) const;
  void publishCollisionSpheres(rclcpp::Time timeStamp,
                               const base_coordinate_t& basePose,
                               const joint_coordinate_t& jointAngles) const;

  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<kinematic_model_t> kinematicModelPtr_;

  QuadrupedTfPublisher quadrupedTfPublisher_;

  // Cost desired publisher.
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr
      costDesiredBasePositionPublisher_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr
      costDesiredBasePosePublisher_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr
      costDesiredBaseVelocityPublisher_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr
      costDesiredBaseAngVelocityPublisher_;
  feet_array_t<rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr>
      costDesiredFeetPositionPublishers_;
  feet_array_t<
      rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr>
      costDesiredFeetVelocityPublishers_;

  // State optimized publisher.
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr
      stateOptimizedPublisher_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr
      stateOptimizedPosePublisher_;

  // Current state publisher..
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr
      currentStatePublisher_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr
      currentFeetPosesPublisher_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr
      currentCollisionSpheresPublisher_;

  scalar_t lastTime_;
  scalar_t minPublishTimeDifference_;
};

}  // namespace switched_model
