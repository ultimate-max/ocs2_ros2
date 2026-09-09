/*
 * Dummy MRT 循环：收策略、积分可视化、写日志，不接硬件。
 *
 * rolloutPtr 非空时 MRT 用动力学积分；ANYmal dummy 会传入 getRollout()。
 * 观察器：QuadrupedVisualizer + QuadrupedLogger（析构写 /tmp/ocs2/...）。
 * 初始模式 STANCE，输入全零，参考轨迹就是当前初始状态。
 */

#include "ocs2_quadruped_interface/QuadrupedDummyNode.h"

#include <ocs2_ros_interfaces/mrt/MRT_ROS_Dummy_Loop.h>
#include <ocs2_ros_interfaces/mrt/MRT_ROS_Interface.h>

#include <ocs2_switched_model_interface/core/MotionPhaseDefinition.h>

#include <ocs2_quadruped_interface/QuadrupedLogger.h>
#include <ocs2_quadruped_interface/QuadrupedVisualizer.h>

namespace switched_model {

void quadrupedDummyNode(const rclcpp::Node::SharedPtr &node, const QuadrupedInterface& quadrupedInterface, const ocs2::RolloutBase* rolloutPtr,
                        double mrtDesiredFrequency, double mpcDesiredFrequency) {
  const std::string robotName = "anymal";

  // MRT
  ocs2::MRT_ROS_Interface mrt(robotName);
  if (rolloutPtr != nullptr) {
    mrt.initRollout(rolloutPtr);  // 有动力学就积分；空指针则只跟踪策略轨迹
  }
  mrt.launchNodes(node);

  // Visualization
  auto visualizer = std::make_shared<switched_model::QuadrupedVisualizer>(
      quadrupedInterface.getKinematicModel(), quadrupedInterface.getJointNames(), quadrupedInterface.getBaseName(), node);

  // Logging
  std::string logFileName = "/tmp/ocs2/QuadrupedDummyNodeLog.txt";
  auto logger = std::make_shared<switched_model::QuadrupedLogger>(logFileName, quadrupedInterface.getKinematicModel(),
                                                                  quadrupedInterface.getComModel());

  // Dummy MRT：按 mrtDesiredFrequency 积分/可视化，按 mpcDesiredFrequency 向 MPC 要策略。
  ocs2::MRT_ROS_Dummy_Loop dummySimulator(mrt, mrtDesiredFrequency, mpcDesiredFrequency);
  dummySimulator.subscribeObservers({visualizer, logger});

  // 冷启动：站立、零输入。参考轨迹就是这一点，直到命令节点发新目标。
  // initial state
  ocs2::SystemObservation initObservation;
  initObservation.state = quadrupedInterface.getInitialState();
  initObservation.input = vector_t::Zero(INPUT_DIM);
  initObservation.mode = switched_model::ModeNumber::STANCE;

  // initial command
  const ocs2::TargetTrajectories initTargetTrajectories({0.0}, {initObservation.state}, {initObservation.input});

  // run dummy
  dummySimulator.run(initObservation, initTargetTrajectories);
}

}  // namespace switched_model
