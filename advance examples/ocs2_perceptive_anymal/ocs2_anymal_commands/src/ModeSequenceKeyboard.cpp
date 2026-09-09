/*
 * 键盘步态模板发布器。
 * gait.info 里的名字 → ModeSequenceTemplate（绝对时刻 + 模式序列）。
 * 发布的是模板本身；MPC 端按当前时间把它展开成真正的切换时刻。
 */

#include "ocs2_anymal_commands/ModeSequenceKeyboard.h"

#include <ocs2_core/misc/CommandLine.h>
#include <ocs2_core/misc/LoadData.h>

#include <ocs2_msgs/msg/mode_schedule.hpp>

namespace switched_model {

ModeSequenceKeyboard::ModeSequenceKeyboard(const rclcpp::Node::SharedPtr& node,
                                           const std::string& gaitFile,
                                           const std::string& robotName,
                                           bool verbose) {
  RCLCPP_INFO_STREAM(node->get_logger(),
                     robotName + "_mpc_mode_schedule node is setting up ...");
  // 先读取可选名称，再逐个加载对应的相位事件和接触模式序列。
  ocs2::loadData::loadStdVector(gaitFile, "list", gaitList_, verbose);

  modeSequenceTemplatePublisher_ =
      node->create_publisher<ocs2_msgs::msg::ModeSchedule>(
          robotName + "_mpc_mode_schedule", 1);

  gaitMap_.clear();
  for (const auto& gaitName : gaitList_) {
    gaitMap_.insert(
        {gaitName, loadModeSequenceTemplate(gaitFile, gaitName, verbose)});
  }
  RCLCPP_INFO_STREAM(node->get_logger(),
                     robotName + "_mpc_mode_schedule command node is ready.");
}

void ModeSequenceKeyboard::getKeyboardCommand() {
  // list 仅打印可选名称；无效输入不会向 MPC 发布任何消息。
  const std::string commadMsg =
      "Enter the desired gait, for the list of available gait enter \"list\"";
  std::cout << commadMsg << ": ";

  auto shouldTerminate = []() { return !rclcpp::ok(); };
  const auto gaitCommand = ocs2::getCommandLineString(shouldTerminate);

  if (gaitCommand.empty()) {
    return;
  }

  if (gaitCommand == "list") {
    printGaitList(gaitList_);
    return;
  }

  try {
    // 取模板副本并转换为 ROS 消息。
    ModeSequenceTemplate ModeSequenceTemplate = gaitMap_.at(gaitCommand);
    publishModeSequenceTemplate(ModeSequenceTemplate);
  } catch (const std::out_of_range& e) {
    std::cout << "Gait \"" << gaitCommand << "\" not found.\n";
    printGaitList(gaitList_);
  }
}

void ModeSequenceKeyboard::printGaitList(
    const std::vector<std::string>& gaitList) const {
  std::cout << "List of available gaits:\n";
  size_t itr = 0;
  for (const auto& s : gaitList) {
    std::cout << "[" << itr++ << "]: " << s << "\n";
  }
  std::cout << std::endl;
}

void ModeSequenceKeyboard::publishModeSequenceTemplate(
    const ModeSequenceTemplate& modeSchedule) {
  // 发布的是期望模板；下游根据当前时间把它展开为实际切换时刻。
  modeSequenceTemplatePublisher_->publish(
      createModeSequenceTemplateMsg(modeSchedule));
}

}  // namespace switched_model
