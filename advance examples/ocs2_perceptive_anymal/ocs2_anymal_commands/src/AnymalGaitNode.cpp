/*
 * gait_command_node —— 键盘步态选择入口。
 *
 * 本进程：
 *   1. 从本包 share/config/gait.info 加载全部 ModeSequenceTemplate
 *   2. 阻塞读取终端输入的步态名
 *   3. 发布到 anymal_mpc_mode_schedule
 *
 * 它不求解 MPC，也不发关节命令。MPC 收到模板后，按当前时间展开成真正的
 * ModeSchedule（何时抬哪条腿）。
 *
 * 由 mpc.launch.py 拉起，通常独占一个 xterm，因为要从 stdin 读键盘。
 */

#include <ament_index_cpp/get_package_share_directory.hpp>

#include "ocs2_anymal_commands/ModeSequenceKeyboard.h"
#include "rclcpp/rclcpp.hpp"

int main(int argc, char* argv[]) {
  // 话题前缀必须和 MPC 节点一致，演示里写死为 anymal。
  const std::string robotName = "anymal";
  std::string gaitFile =
      ament_index_cpp::get_package_share_directory("ocs2_anymal_commands") +
      "/config/gait.info";
  std::cerr << "Loading gait file: " << gaitFile << std::endl;

  rclcpp::init(argc, argv);
  rclcpp::Node::SharedPtr node =
      rclcpp::Node::make_shared(robotName + "_mpc_modeSequence");

  switched_model::ModeSequenceKeyboard modeSequenceCommand(node, gaitFile,
                                                           robotName, true);

  // getKeyboardCommand() 每次处理一行就返回，所以外层要循环到 ROS 退出。
  while (rclcpp::ok()) {
    modeSequenceCommand.getKeyboardCommand();
  }

  // Successful exit
  return 0;
}
