/*
 * ROS MPC 节点入口（库函数，不是 main）。
 *
 * 在 interface 已有的同步模块之外再挂：
 *   GaitReceiver                         订步态
 *   TerrainReceiverSynchronizedModule    订分段平面地形
 *   TerrainPlaneVisualizerSynchronizedModule  拟合并画局部平面
 *   SwingPlanningVisualizer              画名义落足和摆动箭头
 * 然后用 RosReferenceManager 订目标轨迹，最后 MPC_ROS_Interface
 * 订阅 <robot>_mpc_observation、发布策略。
 *
 * robotName 写死 "anymal"，要和命令节点、dummy 前缀一致。
 */

#include "ocs2_quadruped_interface/QuadrupedMpcNode.h"

#include <ocs2_ros_interfaces/mpc/MPC_ROS_Interface.h>
#include <ocs2_ros_interfaces/synchronized_module/RosReferenceManager.h>

#include <ocs2_switched_model_interface/logic/GaitReceiver.h>
#include <ocs2_switched_model_interface/terrain/TerrainPlane.h>

#include <ocs2_quadruped_interface/SwingPlanningVisualizer.h>
#include <ocs2_quadruped_interface/TerrainPlaneVisualizer.h>
#include <ocs2_quadruped_interface/TerrainReceiver.h>

namespace switched_model {

void quadrupedMpcNode(const rclcpp::Node::SharedPtr &node, const QuadrupedInterface& quadrupedInterface, std::unique_ptr<ocs2::MPC_BASE> mpcPtr) {
  const std::string robotName = "anymal";

  auto solverModules = quadrupedInterface.getSynchronizedModules();

  // 步态：命令节点发 ModeSchedule / Gait，这里写入 GaitSchedule。
  // Gait
  auto gaitReceiver =
      std::make_shared<GaitReceiver>(node, quadrupedInterface.getSwitchedModelModeScheduleManagerPtr()->getGaitSchedule(), robotName);
  solverModules.push_back(gaitReceiver);

  // 感知地形：有新的分段平面就替换 ModeScheduleManager 里的 TerrainModel。
  // Terrain Receiver
  auto terrainReceiver = std::make_shared<TerrainReceiverSynchronizedModule>(
      quadrupedInterface.getSwitchedModelModeScheduleManagerPtr()->getTerrainModel(), node);
  solverModules.push_back(terrainReceiver);

  // Terrain plane visualization
  auto terrainVisualizer = std::make_shared<TerrainPlaneVisualizerSynchronizedModule>(
      quadrupedInterface.getSwitchedModelModeScheduleManagerPtr()->getSwingTrajectoryPlanner(), node);
  solverModules.push_back(terrainVisualizer);

  // Swing planner
  auto swingPlanningVisualizer = std::make_shared<SwingPlanningVisualizer>(
      quadrupedInterface.getSwitchedModelModeScheduleManagerPtr()->getSwingTrajectoryPlanner(), node);
  solverModules.push_back(swingPlanningVisualizer);

  // 订 <robot>_mpc_target 等参考话题，再包一层给求解器。
  // reference manager
  auto rosReferenceManagerPtr = std::make_shared<ocs2::RosReferenceManager>(robotName, quadrupedInterface.getReferenceManagerPtr());
  rosReferenceManagerPtr->subscribe(node);
  mpcPtr->getSolverPtr()->setReferenceManager(rosReferenceManagerPtr);

  // MPC
  mpcPtr->getSolverPtr()->setSynchronizedModules(solverModules);

  // launch MPC nodes
  ocs2::MPC_ROS_Interface mpcNode(*mpcPtr, robotName);
  mpcNode.launchNodes(node);
}
}  // namespace switched_model
