/*
 * loopshaping dummy MRT：收增广策略、积分增广动力学、再拆开给可视化。
 *
 * LoopshapingDummyObserver 把 48 维状态 / 24 维输入映回系统量，
 * 这样 QuadrupedVisualizer 和 QuadrupedLogger 无需知道滤波器。
 * 初始 TargetTrajectories 用底层 24 维状态，observation 用 48 维增广状态。
 */

#include "ocs2_quadruped_loopshaping_interface/QuadrupedLoopshapingDummyNode.h"

#include <ocs2_ros_interfaces/mrt/LoopshapingDummyObserver.h>

#include <ocs2_ros_interfaces/mrt/MRT_ROS_Dummy_Loop.h>
#include <ocs2_ros_interfaces/mrt/MRT_ROS_Interface.h>

#include <ocs2_switched_model_interface/core/MotionPhaseDefinition.h>

#include <ocs2_quadruped_interface/QuadrupedLogger.h>
#include <ocs2_quadruped_interface/QuadrupedVisualizer.h>

namespace switched_model_loopshaping {

void quadrupedLoopshapingDummyNode(const rclcpp::Node::SharedPtr &node, const QuadrupedLoopshapingInterface& quadrupedInterface,
                                   double mrtDesiredFrequency, double mpcDesiredFrequency) {
  const std::string robotName = "anymal";

  // MRT 始终带增广 rollout（没有“可选积分”分支）。
  ocs2::MRT_ROS_Interface mrt(robotName);
  mrt.initRollout(&quadrupedInterface.getRollout());
  mrt.launchNodes(node);

  // Visualization
  auto visualizer = std::make_shared<switched_model::QuadrupedVisualizer>(
      quadrupedInterface.getKinematicModel(), quadrupedInterface.getJointNames(), quadrupedInterface.getBaseName(), node);

  // Logging
  std::string logFileName = "/tmp/ocs2/QuadrupedLoopshapingDummyNodeLog.txt";
  auto logger = std::make_shared<switched_model::QuadrupedLogger>(logFileName, quadrupedInterface.getKinematicModel(),
                                                                  quadrupedInterface.getComModel());

  // 先拆增广观察，再转给原来的 visualizer / logger。
  std::vector<std::shared_ptr<ocs2::DummyObserver>> observers{visualizer, logger};
  auto loopshapingObservers = std::make_shared<ocs2::LoopshapingDummyObserver>(quadrupedInterface.getLoopshapingDefinition(), observers);

  // Dummy MRT
  ocs2::MRT_ROS_Dummy_Loop dummySimulator(mrt, mrtDesiredFrequency, mpcDesiredFrequency);
  dummySimulator.subscribeObservers({loopshapingObservers});

  // initial state：增广 48 维，输入 24 维，模式 STANCE。
  ocs2::SystemObservation initObservation;
  initObservation.state = quadrupedInterface.getInitialState();
  initObservation.input.setZero(INPUT_DIM);
  initObservation.mode = switched_model::ModeNumber::STANCE;

  // 参考轨迹仍用系统（24 维）初始状态。
  ocs2::TargetTrajectories initTargetTrajectories({0.0}, {quadrupedInterface.getQuadrupedInterface().getInitialState()},
                                                  {initObservation.input});

  // run dummy
  dummySimulator.run(initObservation, initTargetTrajectories);
}

}  // namespace switched_model_loopshaping
