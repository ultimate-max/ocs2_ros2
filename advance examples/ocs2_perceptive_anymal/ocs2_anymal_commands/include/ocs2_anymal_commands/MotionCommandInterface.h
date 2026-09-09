//
// Created by Timon Kaufmann in June 2021
//
// 离线动作回放的公共键盘前端。
//
// 构造时读 motions.info：
//   dt          轨迹重采样最小间隔
//   motionList  动作名列表，对应 config/motions/<name>.txt
//
// 每个 CSV 用 LoadMotions::readMotion() 解码后缓存在 motionData_ 里。
// 用户输入动作名后，调用纯虚函数 publishMotion()——具体怎么交给 MPC，
// 由派生类决定：
//   MotionCommandDummy      发 ROS 话题（本地 dummy / MRT）
//   MotionCommandController 调 TrajectoryRequest 服务（实机控制器）
//

#pragma once

#include <string>
#include <unordered_map>

#include "rclcpp/rclcpp.hpp"

#include <ocs2_core/reference/TargetTrajectories.h>
#include <ocs2_switched_model_interface/logic/Gait.h>

namespace switched_model {

class MotionCommandInterface {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  /** @param configFile motions.info 的绝对路径 */
  explicit MotionCommandInterface(const std::string& configFile);
  virtual ~MotionCommandInterface() = default;

  /**
   * 把选中的动作交给后端。
   * first 是参考轨迹（局部时间，从 CSV 的 time 列来），second 是整段步态。
   */
  virtual void publishMotion(const std::pair<ocs2::TargetTrajectories, Gait>& motion) = 0;

  /**
   * 阻塞读一行终端输入并分发。
   * "list" 打印缓存的动作名；未知名字只提示，不调用 publishMotion。
   */
  void getKeyboardCommand();

 private:
  void printAnimationList() const;

  /// 动作名 → (参考轨迹, 步态)。轨迹时间仍是 CSV 局部时间，尚未对齐到 MPC 时钟。
  std::unordered_map<std::string, std::pair<ocs2::TargetTrajectories, Gait>> motionData_;
};

}  // namespace switched_model
