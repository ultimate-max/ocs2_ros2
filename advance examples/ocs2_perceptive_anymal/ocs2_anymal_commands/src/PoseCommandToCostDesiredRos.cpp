/* 交互式机身位姿 → switched-model MPC 的两点 TargetTrajectories，并随局部地形调整 COM 与姿态。
 *
 * 状态切片备忘（24 维）：
 *   [0:3)   eulerXYZ
 *   [3:6)   世界系位置
 *   [6:12)  机体系角速度 + 线速度
 *   [12:24) 12 个关节角
 */

#include "ocs2_anymal_commands/PoseCommandToCostDesiredRos.h"

#include <ocs2_core/misc/LoadData.h>

#include "ocs2_anymal_commands/TerrainAdaptation.h"

namespace switched_model
{

  PoseCommandToCostDesiredRos::PoseCommandToCostDesiredRos(const rclcpp::Node::SharedPtr &node, const std::string &configFile)
  {
    // 读取速度约束、名义 COM 高度和默认关节姿态；它们决定末端目标与到达时长。
    boost::property_tree::ptree pt;
    boost::property_tree::read_info(configFile, pt);
    targetDisplacementVelocity = pt.get<scalar_t>("targetDisplacementVelocity");
    targetRotationVelocity = pt.get<scalar_t>("targetRotationVelocity");
    comHeight = pt.get<scalar_t>("comHeight");
    ocs2::loadData::loadEigenMatrix(configFile, "defaultJointState", defaultJointState);

    // localTerrain 由可视化 Marker 传输，回调只更新缓存而不触发 MPC 求解。
    terrainSubscriber_ = node->create_subscription<visualization_msgs::msg::Marker>("/ocs2_anymal/localTerrain", 1, std::bind(&PoseCommandToCostDesiredRos::terrainCallback, this, std::placeholders::_1));
  }

  ocs2::TargetTrajectories PoseCommandToCostDesiredRos::commandLineToTargetTrajectories(const vector_t &commadLineTarget,
                                                                                        const ocs2::SystemObservation &observation) const
  {
    // 输入格式 [dx, dy, dz, roll_deg, pitch_deg, dyaw_deg]；输出时间从 observation.time 开始。
    auto deg2rad = [](scalar_t deg)
    { return (deg * M_PI / 180.0); };

    // x/y 相对当前世界位置；z 随后投影到地形并叠加名义 COM 高度。
    vector3_t comPositionDesired{commadLineTarget(0) + observation.state[3], commadLineTarget(1) + observation.state[4], commadLineTarget(2) + comHeight};
    // roll/pitch 为绝对角，yaw 相对当前朝向，避免无意的大转角。
    vector3_t comOrientationDesired{deg2rad(commadLineTarget(3)), deg2rad(commadLineTarget(4)), deg2rad(commadLineTarget(5)) + observation.state[2]};
    const auto desiredTime =
        desiredTimeToTarget(comOrientationDesired.z() - observation.state[2], comPositionDesired.x() - observation.state[3],
                            comPositionDesired.y() - observation.state[4]);

    { // 使用同一份地形缓存原子地调整位置和姿态。
      std::lock_guard<std::mutex> lock(terrainMutex_);
      comPositionDesired = adaptDesiredPositionHeightToTerrain(comPositionDesired, localTerrain_, comPositionDesired.z());
      comOrientationDesired = alignDesiredOrientationToTerrain(comOrientationDesired, localTerrain_);
    }

    // 两个 knot 就够了：MPC 会在中间自己插值。输入填 0，接触力由求解器产生。
    const ocs2::scalar_array_t tDesiredTrajectory{observation.time, observation.time + desiredTime};

    // Desired state trajectory
    ocs2::vector_array_t xDesiredTrajectory(2, ocs2::vector_t::Zero(STATE_DIM));
    // 起点：机身 12 维用当前观测，关节换成默认站立角（避免把弯腿姿态当参考）
    xDesiredTrajectory[0].segment<12>(0) = observation.state.segment<12>(0);
    xDesiredTrajectory[0].segment<12>(12) = defaultJointState;

    xDesiredTrajectory[1].segment<3>(0) = comOrientationDesired;  // 已贴地形的 roll/pitch/yaw
    xDesiredTrajectory[1].segment<3>(3) = comPositionDesired;     // 已贴地形的 COM 位置
    xDesiredTrajectory[1].segment<6>(6).setZero();                // 到达后速度为 0
    xDesiredTrajectory[1].segment<12>(12) = defaultJointState;

    const ocs2::vector_array_t uDesiredTrajectory(2, ocs2::vector_t::Zero(INPUT_DIM));

    return {tDesiredTrajectory, xDesiredTrajectory, uDesiredTrajectory};
  }

  void PoseCommandToCostDesiredRos::terrainCallback(const visualization_msgs::msg::Marker::ConstSharedPtr &msg)
  {
    // Marker 给出 terrain->world；TerrainPlane 保存 world->terrain，故旋转取转置。
    Eigen::Quaterniond orientationTerrainToWorld{msg->pose.orientation.w, msg->pose.orientation.x, msg->pose.orientation.y,
                                                 msg->pose.orientation.z};

    std::lock_guard<std::mutex> lock(terrainMutex_);
    localTerrain_.positionInWorld = {msg->pose.position.x, msg->pose.position.y, msg->pose.position.z};
    localTerrain_.orientationWorldToTerrain = orientationTerrainToWorld.toRotationMatrix().transpose();
  }

  scalar_t PoseCommandToCostDesiredRos::desiredTimeToTarget(scalar_t dyaw, scalar_t dx, scalar_t dy) const
  {
    // 平移和旋转并行，时长由较慢的一项决定以遵守两种速度限制。
    scalar_t rotationTime = std::abs(dyaw) / targetRotationVelocity;
    scalar_t displacement = std::sqrt(dx * dx + dy * dy);
    scalar_t displacementTime = displacement / targetDisplacementVelocity;

    return std::max(rotationTime, displacementTime);
  }

} // namespace switched_model
