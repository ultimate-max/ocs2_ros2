/*
 * 动作命令的服务端适配器。
 * 将离线动作解析得到的 TargetTrajectories 和 Gait 打包为 TrajectoryRequest，
 * 异步发送给 <controllerName>/trajectory_request；本类不等待服务响应。
 */

#include "ocs2_anymal_commands/MotionCommandController.h"

#include <ocs2_ros_interfaces/common/RosMsgConversions.h>
#include <ocs2_switched_model_interface/ros_msg_conversions/RosMsgConversions.h>

#include <ocs2_switched_model_msgs/msg/scheduled_gait_sequence.hpp>

namespace switched_model {

MotionCommandController::MotionCommandController(
    const rclcpp::Node::SharedPtr& node, const std::string& configFile,
    const std::string& controllerName)
    : MotionCommandInterface(configFile),
      node_(node),
      // controllerName 是控制器命名空间，而不是机器人名前缀。
      client(
          node->create_client<ocs2_switched_model_msgs::srv::TrajectoryRequest>(
              controllerName + "/trajectory_request")) {}

void MotionCommandController::publishMotion(
    const std::pair<ocs2::TargetTrajectories, Gait>& motion) {
  // 动作结束后接 1 s 四足支撑（mode 15 = STANCE），与 Dummy 后端保持同一约定。
  Gait stance;
  stance.duration = 1.0;
  stance.modeSequence = {15};

  auto srv = std::make_shared<
      ocs2_switched_model_msgs::srv::TrajectoryRequest::Request>();
  // trajectory 是期望状态/输入采样；gait_sequence 决定相同时间轴上的接触模式。
  srv->trajectory =
      ocs2::ros_msg_conversions::createTargetTrajectoriesMsg(motion.first);
  srv->gait_sequence =
      switched_model::ros_msg_conversions::toMessage({motion.second, stance});

  client->async_send_request(srv);
}

}  // namespace switched_model
