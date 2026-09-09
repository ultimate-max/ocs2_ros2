//
// Created by rgrandia on 14.10.21.
//
// 动作回放的服务端后端。
//
// 把 (TargetTrajectories, Gait) 打包成 TrajectoryRequest，异步发给
// <controllerName>/trajectory_request。控制器自己负责把轨迹插入当前 MPC。
//
// 和 Dummy 后端的差别：
// - 不订阅 observation，因此也不做“局部时间 → MPC 绝对时间”的平移
// - 不等待服务响应（async_send_request）
// - 会在动作末尾自动接 1 秒四足支撑（mode = 15），避免周期结束后接触模式未定义
//
// launch 里传入 dummy 时不会走到这个类；只有参数是真实控制器名时才用它。
//

#pragma once

#include <ocs2_mpc/SystemObservation.h>
#include <ocs2_switched_model_interface/terrain/TerrainPlane.h>

#include <ocs2_msgs/msg/mpc_observation.hpp>
#include <ocs2_switched_model_msgs/srv/trajectory_request.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include "ocs2_anymal_commands/MotionCommandInterface.h"

namespace switched_model {

class MotionCommandController : public MotionCommandInterface {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  /**
   * @param node           ROS 节点，用来创建 service client
   * @param configFile     motions.info，交给基类加载 CSV
   * @param controllerName 控制器命名空间，不是机器人名前缀。
   *                       服务名为 controllerName + "/trajectory_request"
   */
  MotionCommandController(const rclcpp::Node::SharedPtr& node,
                          const std::string& configFile,
                          const std::string& controllerName);
  ~MotionCommandController() override = default;

  void publishMotion(
      const std::pair<ocs2::TargetTrajectories, Gait>& motion) override;

 private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::Client<ocs2_switched_model_msgs::srv::TrajectoryRequest>::SharedPtr
      client;
};

}  // namespace switched_model
