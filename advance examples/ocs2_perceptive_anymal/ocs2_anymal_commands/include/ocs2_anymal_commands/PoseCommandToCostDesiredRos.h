//
// Created by rgrandia on 04.05.20.
//
// 把终端里输入的 6 维机身命令变成 MPC 的两点 TargetTrajectories。
//
// 键盘语义（AnymalPoseCommandNode 与这里必须一致）：
//   [dx, dy, dz, roll_deg, pitch_deg, dyaw_deg]
//   - dx, dy, dyaw 相对当前 observation
//   - roll, pitch 是绝对角，单位是度
//   - z 先加名义 COM 高度，再投影到局部地形
//
// 生成的轨迹只有两个 knot：
//   t0 = observation.time          状态取当前观测，关节换成默认站立角
//   t1 = t0 + desiredTime          机身到位、速度为 0、关节仍是默认角
// 输入全程填 0——真正的接触力由 MPC 自己优化，这里只给状态参考。
//
// 到达时间按平移、旋转两个速度上限并行估算，取较慢的那个，避免转急弯时
// 位置已经到了但 yaw 还在追。
//
// 局部地形来自 /ocs2_anymal/localTerrain。没有消息时 TerrainPlane 是默认
// 水平面（原点、单位旋转），等价于“当平地用”。
//

#pragma once

#include <mutex>

#include "rclcpp/rclcpp.hpp"
#include <visualization_msgs/msg/marker.hpp>

#include <ocs2_core/reference/TargetTrajectories.h>
#include <ocs2_mpc/SystemObservation.h>

#include <ocs2_switched_model_interface/core/SwitchedModel.h>
#include <ocs2_switched_model_interface/terrain/TerrainModel.h>

namespace switched_model
{

  class PoseCommandToCostDesiredRos
  {
  public:
    scalar_t targetDisplacementVelocity;  ///< 水平平移速度上限 [m/s]，用来估到达时间
    scalar_t targetRotationVelocity;      ///< yaw 速度上限 [rad/s]
    scalar_t comHeight;                   ///< 相对地形的名义质心高度 [m]
    joint_coordinate_t defaultJointState; ///< 12 维默认站立关节角

    PoseCommandToCostDesiredRos(const rclcpp::Node::SharedPtr &node, const std::string &configFile);

    /**
     * @param commadLineTarget 6 维键盘命令，见文件头注释（参数名沿用原拼写）
     * @param observation      当前 MPC 观测，提供时间和机身状态
     * @return 两点参考轨迹，时间从 observation.time 起算
     */
    ocs2::TargetTrajectories commandLineToTargetTrajectories(const vector_t &commadLineTarget, const ocs2::SystemObservation &observation) const;

  private:
    /** 平移时间和旋转时间取 max，保证两个速度上限同时被遵守。 */
    scalar_t desiredTimeToTarget(scalar_t dyaw, scalar_t dx, scalar_t dy) const;

    void terrainCallback(const visualization_msgs::msg::Marker::ConstSharedPtr &msg);

    TerrainPlane localTerrain_;
    mutable std::mutex terrainMutex_;  ///< commandLineToTargetTrajectories 是 const，所以 mutex 必须 mutable
    rclcpp::Subscription<visualization_msgs::msg::Marker>::SharedPtr terrainSubscriber_;
  };

}
