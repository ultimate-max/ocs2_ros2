/*
 * modeSequence_Keyboard_Quadruped.h
 *
 *  Created on: Oct 11, 2018
 *      Author: farbod
 *
 * 键盘步态选择器。
 *
 * 启动时从 gait.info 读入所有命名步态，把每个名字映射成 ModeSequenceTemplate
 * （绝对切换时刻 + 接触模式序列）。用户在终端输入名字后，本类把它转成
 * ocs2_msgs/ModeSchedule，发布到 <robotName>_mpc_mode_schedule。
 *
 * 本类只发“期望模板”，不决定模板从哪一时刻开始套用——那是 MPC 端的事。
 * 输入 list 会打印可用名字；未知名字只打印提示，不会向 MPC 发空消息。
 */

#pragma once

#include <ocs2_switched_model_interface/core/SwitchedModel.h>
#include <ocs2_switched_model_interface/logic/ModeSequenceTemplate.h>

#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"

namespace switched_model {

/** 用 ROS 发布步态模板的键盘前端。 */
class ModeSequenceKeyboard {
 public:
  /**
   * @param node      已创建的 ROS 节点，用来建 publisher
   * @param gaitFile  gait.info 的绝对路径
   * @param robotName 话题前缀，ANYmal 演示里固定为 "anymal"
   * @param verbose   为 true 时，加载每个步态都会往日志打细节
   */
  ModeSequenceKeyboard(const rclcpp::Node::SharedPtr& node,
                       const std::string& gaitFile,
                       const std::string& robotName, bool verbose = false);

  /**
   * 打印提示并阻塞读取一行终端输入，处理完立刻返回。
   * 外层节点用 while (rclcpp::ok()) 反复调用它。
   *
   * 合法输入：
   * - 步态名（如 trot、stance）→ 发布对应模板
   * - "list" → 只打印名单
   * - 空行 → 什么都不做
   */
  void getKeyboardCommand();

 private:
  /** 按 [0] name 的格式打印可用步态。 */
  void printGaitList(const std::vector<std::string>& gaitList) const;

  /** 把 ModeSequenceTemplate 转成 ROS 消息并发布。 */
  void publishModeSequenceTemplate(const ModeSequenceTemplate& modeSchedule);

  std::vector<std::string> gaitList_;  ///< gait.info 里 list 字段的顺序
  std::map<std::string, ModeSequenceTemplate> gaitMap_;  ///< 名字 → 模板

  rclcpp::Publisher<ocs2_msgs::msg::ModeSchedule>::SharedPtr
      modeSequenceTemplatePublisher_;
};

}  // end of namespace switched_model
