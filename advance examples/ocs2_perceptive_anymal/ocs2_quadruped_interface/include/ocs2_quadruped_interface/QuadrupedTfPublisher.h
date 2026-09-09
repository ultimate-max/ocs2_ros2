//
// Created by rgrandia on 10.03.22.
//
// 把 24 维 switched-model 状态拆成 ROS TF + joint_states。
//
//   TF：worldFrame → <tfPrefix>/<baseName>
//   joint_states：按构造时给的关节名顺序填 12 个位置
//
// 同一时间戳重复 publish 会被丢掉。launchNode() 之后才能 publish；
// 未 launch 时 jointPublisher_ 为空，publish 直接返回。
// RViz 里的机器人模型通常由其它 launch（如 ocs2_anymal_models）订阅
// joint_states 再显示。
//

#pragma once

#include <ocs2_switched_model_interface/core/SwitchedModel.h>
#include <tf2_ros/transform_broadcaster.hpp>

#include <geometry_msgs/msg/pose_array.hpp>
#include <robot_state_publisher/robot_state_publisher.hpp>

#include "rclcpp/rclcpp.hpp"

namespace switched_model {

class QuadrupedTfPublisher {
 public:
  QuadrupedTfPublisher() = default;

  /**
   * 创建 TF broadcaster 和 joint_states 发布器。
   * @param descriptionName 保留参数，当前实现未使用
   * @param tfPrefix 加在 baseName 前面的 TF 前缀，默认空
   */
  void launchNode(const rclcpp::Node::SharedPtr& node,
                  const std::string& descriptionName,
                  std::vector<std::string> jointNames, std::string baseName,
                  const std::string& tfPrefix = "");

  /** 从完整状态向量取机身位姿和关节角再发布。 */
  void publish(rclcpp::Time timeStamp, const vector_t& state,
               const std::string& worldFrame);

  void publish(rclcpp::Time timeStamp, const base_coordinate_t& basePose,
               const joint_coordinate_t& jointPositions,
               const std::string& worldFrame);

 private:
  void updateJointPositions(const joint_coordinate_t& jointPositions);
  void updateBasePose(rclcpp::Time timeStamp, const base_coordinate_t& basePose,
                      const std::string& worldFrame);

  rclcpp::Node::SharedPtr node_;
  // Publishers
  std::unique_ptr<tf2_ros::TransformBroadcaster> tfBroadcaster_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr jointPublisher_;

  // Messages
  std::string tfPrefix_ = "";
  std::string baseName_;
  std::vector<std::string> jointNames_;
  std::map<std::string, double> jointPositionsMap_;
  geometry_msgs::msg::TransformStamped baseToWorldTransform_;
  rclcpp::Time lastTimeStamp_;
};

}  // namespace switched_model
