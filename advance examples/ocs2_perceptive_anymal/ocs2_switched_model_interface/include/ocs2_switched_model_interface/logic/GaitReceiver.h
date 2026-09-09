//
// Created by rgrandia on 18.03.20.
//
// ROS → GaitSchedule 的桥梁。作为 SolverSynchronizedModule，在每次 MPC 求解前
// 把回调里攒下的步态写进调度器。
//
// 三条订阅（robotName 默认 anymal）：
//   <robot>_mpc_mode_schedule           模板，等当前 MPC 地平线结束后再套
//   <robot>_mpc_scheduled_mode_schedule 模板，switchingTimes[0] 是绝对开始时刻
//   <robot>_mpc_gait_schedule           ScheduledGaitSequence，带 start_time
//
// 回调只填 setGaitAction_；真正改 GaitSchedule 发生在 preSolverRun（求解线程）。
//

#pragma once

#include <ocs2_core/thread_support/Synchronized.h>
#include <ocs2_oc/synchronized_module/SolverSynchronizedModule.h>

#include <mutex>
#include <ocs2_msgs/msg/mode_schedule.hpp>
#include <ocs2_switched_model_msgs/msg/scheduled_gait_sequence.hpp>

#include "ocs2_switched_model_interface/core/SwitchedModel.h"
#include "ocs2_switched_model_interface/logic/GaitSchedule.h"
#include "rclcpp/rclcpp.hpp"

namespace switched_model {

/** 订阅步态话题，在 preSolverRun 里写进 GaitSchedule。 */
class GaitReceiver : public ocs2::SolverSynchronizedModule {
 public:
  GaitReceiver(const rclcpp::Node::SharedPtr& node,
               ocs2::Synchronized<GaitSchedule>& gaitSchedule,
               const std::string& robotName);

  /** 若本轮有新步态，在求解前写进 GaitSchedule。 */
  void preSolverRun(
      scalar_t initTime, scalar_t finalTime, const vector_t& currentState,
      const ocs2::ReferenceManagerInterface& referenceManager) override;

  void postSolverRun(const ocs2::PrimalSolution& primalSolution) override{};

 private:
  void mpcModeSequenceCallback(
      const ocs2_msgs::msg::ModeSchedule::ConstSharedPtr& msg);
  void mpcModeScheduledGaitCallback(
      const ocs2_msgs::msg::ModeSchedule::ConstSharedPtr& msg);
  void mpcGaitSequenceCallback(
      const ocs2_switched_model_msgs::msg::ScheduledGaitSequence::ConstSharedPtr&
          msg);

  rclcpp::Subscription<ocs2_msgs::msg::ModeSchedule>::SharedPtr
      mpcModeSequenceSubscriber_;
  rclcpp::Subscription<ocs2_msgs::msg::ModeSchedule>::SharedPtr
      mpcScheduledModeSequenceSubscriber_;
  rclcpp::Subscription<ocs2_switched_model_msgs::msg::ScheduledGaitSequence>::
      SharedPtr mpcGaitSequenceSubscriber_;

  ocs2::Synchronized<GaitSchedule>* gaitSchedulePtr_;

  std::atomic_bool gaitUpdated_;

  std::mutex receivedGaitMutex_;  // protects the setGaitAction_ variable
  std::function<void(scalar_t initTime, scalar_t finalTime,
                     const vector_t& currentState,
                     const ocs2::TargetTrajectories& targetTrajectories)>
      setGaitAction_;
};

}  // namespace switched_model
