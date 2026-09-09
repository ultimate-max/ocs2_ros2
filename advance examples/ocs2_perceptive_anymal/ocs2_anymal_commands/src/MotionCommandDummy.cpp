/*
 * 不依赖轨迹服务的动作发布后端。
 * 它从 MPC 接收 observation 作为时间基准，再直接发布目标轨迹和排程步态，
 * 因而适用于本地 dummy/MRT 演示，而非必须拥有 trajectory_request 服务的场景。
 */

#include "ocs2_anymal_commands/MotionCommandDummy.h"

#include <ocs2_ros_interfaces/common/RosMsgConversions.h>
#include <ocs2_switched_model_msgs/msg/scheduled_gait_sequence.hpp>
#include <ocs2_switched_model_interface/ros_msg_conversions/RosMsgConversions.h>

#include "ocs2_anymal_commands/TerrainAdaptation.h"

namespace switched_model
{

  MotionCommandDummy::MotionCommandDummy(const rclcpp::Node::SharedPtr &node, const std::string &configFile, const std::string &robotName)
      : MotionCommandInterface(configFile), node_(node), localTerrain_()
  {
    // 发布给 MPC：参考轨迹与接触排程必须使用同一 startTime。
    targetTrajectoryPublisher_ = node->create_publisher<ocs2_msgs::msg::MpcTargetTrajectories>(robotName + "_mpc_target", 1);
    gaitSequencePublisher_ =
        node->create_publisher<ocs2_switched_model_msgs::msg::ScheduledGaitSequence>(robotName + "_mpc_gait_schedule", 1);

    // observation 提供当前 MPC 时间；localTerrain 仅缓存可视化发布的地形平面。
    observationSubscriber_ = node->create_subscription<ocs2_msgs::msg::MpcObservation>(robotName + "_mpc_observation", 1,
                                                                                       std::bind(&MotionCommandDummy::observationCallback, this, std::placeholders::_1));
    terrainSubscriber_ = node->create_subscription<visualization_msgs::msg::Marker>("/ocs2_anymal/localTerrain", 1,
                                                                                    std::bind(&MotionCommandDummy::terrainCallback, this, std::placeholders::_1));
  }

  void MotionCommandDummy::observationCallback(const ocs2_msgs::msg::MpcObservation::ConstSharedPtr &msg)
  {
    // 回调线程与键盘线程共享最新 observation，故转换和替换均受互斥锁保护。
    std::lock_guard<std::mutex> lock(observationMutex_);
    observationPtr_.reset(new ocs2::SystemObservation(ocs2::ros_msg_conversions::readObservationMsg(*msg)));
  }

  void MotionCommandDummy::terrainCallback(const visualization_msgs::msg::Marker::ConstSharedPtr &msg)
  {
    // Marker pose 定义 terrain->world；TerrainPlane 保存的是 world->terrain，故取转置。
    Eigen::Quaterniond orientationTerrainToWorld{msg->pose.orientation.w, msg->pose.orientation.x, msg->pose.orientation.y,
                                                 msg->pose.orientation.z};

    std::lock_guard<std::mutex> lock(terrainMutex_);
    localTerrain_.positionInWorld = {msg->pose.position.x, msg->pose.position.y, msg->pose.position.z};
    localTerrain_.orientationWorldToTerrain = orientationTerrainToWorld.toRotationMatrix().transpose();
  }

  void MotionCommandDummy::publishMotion(const std::pair<ocs2::TargetTrajectories, Gait> &motion)
  {
    rclcpp::spin_some(node_); // 在发布前处理积压回调，尽量使用最新的 MPC 时间。
    ocs2::SystemObservation observation;
    {
      std::lock_guard<std::mutex> lock(observationMutex_);
      if (observationPtr_)
      {
        observation = *observationPtr_;
      }
      else
      {
        std::cout << "No observation is received from the MPC node. Make sure the MPC node is running!"
                  << "\n";
        return;
      }
    }
    // 参考必须落在 MPC 视野的未来：加 1 s 给通信和本轮求解留余量。
    const scalar_t startTime = observation.time + 1.0;

    // 动作结束后接 1 s 四足支撑（mode 15 = STANCE），避免周期结束接触未定义。
    Gait stance;
    stance.duration = 1.0;
    stance.modeSequence = {15};

    const auto gaitMessage = switched_model::ros_msg_conversions::toMessage(startTime, {motion.second, stance});
    auto mpcTargetTrajectoriesMsg = ocs2::ros_msg_conversions::createTargetTrajectoriesMsg(motion.first);
    // CSV 轨迹以动作局部时间存储；ROS 消息需要转换为绝对 MPC 时间。
    for (auto &t : mpcTargetTrajectoriesMsg.time_trajectory)
    {
      t += startTime;
    }

    gaitSequencePublisher_->publish(gaitMessage);
    targetTrajectoryPublisher_->publish(mpcTargetTrajectoriesMsg);
  }

} // namespace switched_model
