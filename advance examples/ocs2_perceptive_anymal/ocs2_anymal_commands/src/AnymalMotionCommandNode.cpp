/*
 * motion_command_node —— 离线动作回放入口。
 *
 * 用法：
 *   ros2 run ocs2_anymal_commands motion_command_node dummy
 *   ros2 run ocs2_anymal_commands motion_command_node <controllerName>
 *
 * 第一个非 ROS 参数选择后端：
 *   dummy              MotionCommandDummy，直接发话题给本地 MRT
 *   其它字符串         MotionCommandController，调用
 *                      <controllerName>/trajectory_request 服务
 *
 * mpc.launch.py 默认传 dummy。两个后端共用基类的 CSV 加载和键盘循环，
 * 只在“轨迹怎么交给 MPC”上不同。
 */

#include "rclcpp/rclcpp.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include "ocs2_anymal_commands/MotionCommandController.h"
#include "ocs2_anymal_commands/MotionCommandDummy.h"

int main(int argc, char *argv[])
{
  const std::string robotName = "anymal";
  std::string motionFile = ament_index_cpp::get_package_share_directory("ocs2_anymal_commands") + "/config/motions.info";
  std::cerr << "Loading motion file: " << motionFile << std::endl;

  // remove_ros_arguments 去掉 --ros-args 及其后面的项，剩下的 [0] 是可执行文件名。
  const std::string controllerName = [&]
  {
    std::vector<std::string> programArgs = rclcpp::remove_ros_arguments(argc, argv);
    
    if (programArgs.size() <= 1)
    {
      throw std::runtime_error("No operation mode specified. Aborting.");
    }
    return programArgs[1];
  }();

  rclcpp::init(argc, argv);
  rclcpp::Node::SharedPtr node = rclcpp::Node::make_shared(robotName + "_mpc_motion_command");

  std::unique_ptr<switched_model::MotionCommandInterface> motionCommandInterface;
  if (controllerName == "dummy")
  {
    motionCommandInterface.reset(new switched_model::MotionCommandDummy(node, motionFile, robotName));
  }
  else
  {
    motionCommandInterface.reset(new switched_model::MotionCommandController(node, motionFile, controllerName));
  }

  rclcpp::Rate rate(10);
  // 10 Hz 只限制空转；真正读键盘时 getKeyboardCommand() 会阻塞。
  while (rclcpp::ok())
  {
    motionCommandInterface->getKeyboardCommand();
    rate.sleep();
  }

  // Successful exit
  return 0;
}
