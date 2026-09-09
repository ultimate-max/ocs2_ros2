/*
 * 动作命令的公共键盘前端。
 *
 * 构造时：
 *   1. 读 motions.info 的 dt 和 motionList
 *   2. 用 ament_index 找到本包 share/config/motions/
 *   3. 每个名字读 <name>.txt，经 readMotion() 缓存
 *
 * 派生类只实现 publishMotion()。键盘循环本身不关心 Dummy 还是 Controller。
 */

#include "ocs2_anymal_commands/MotionCommandInterface.h"

#include "rclcpp/rclcpp.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <ocs2_core/misc/CommandLine.h>
#include <ocs2_core/misc/LoadData.h>

#include "ocs2_anymal_commands/LoadMotions.h"

namespace switched_model
{

  MotionCommandInterface::MotionCommandInterface(const std::string &configFile)
  {
    bool verbose = false;

    scalar_t dt = 0.0;
    ocs2::loadData::loadCppDataType(configFile, "dt", dt);

    std::vector<std::string> motionList;
    ocs2::loadData::loadStdVector(configFile, "motionList", motionList, verbose);

    // dt 是参考轨迹重采样的最小间隔，过密但接触模式未变化的 CSV 点会被丢弃。
    const std::string motionFilesPath = ament_index_cpp::get_package_share_directory("ocs2_anymal_commands") + "/config/motions/";
    for (const auto &motionName : motionList)
    {
      const auto csvData = readCsv(motionFilesPath + motionName + ".txt");
      motionData_.insert({motionName, readMotion(csvData, dt)});
    }
    printAnimationList();
  }

  void MotionCommandInterface::getKeyboardCommand()
  {
    // 一次调用只消费一条终端命令；该函数由可执行节点的主循环反复调用。
    const std::string commandMsg = "Enter the desired motion, for the list of available motions enter \"list\"";
    std::cout << commandMsg << ": ";

    auto shouldTerminate = []()
    { return !rclcpp::ok(); };
    const std::string motionCommand = ocs2::getCommandLineString(shouldTerminate);

    if (motionCommand.empty())
    {
      return;
    }

    if (motionCommand == "list")
    {
      printAnimationList();
      return;
    }

    try
    {
      const auto &motion = motionData_.at(motionCommand);
      std::cout << "Executing \"" << motionCommand << "\" \n";
      // 虚函数边界：controller 后端走服务，dummy 后端走 MPC ROS 话题。
      publishMotion(motion);
    }
    catch (const std::out_of_range &e)
    {
      std::cout << "Motion \"" << motionCommand << "\" not found.\n";
      printAnimationList();
    }
  }

  void MotionCommandInterface::printAnimationList() const
  {
    std::cout << "\nList of available motions:\n";
    for (const auto &s : motionData_)
    {
      std::cout << "  * " << s.first << "\n";
    }
    std::cout << std::endl;
  }

} // namespace switched_model
