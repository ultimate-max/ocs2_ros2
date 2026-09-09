//
// ANYmal 模型工厂。
//
// 本包在感知四足栈里的位置：把 URDF + FrameDeclaration 变成 MPC 真正调用的三样东西
//   1. KinematicsModelBase   —— 足端位置 / Jacobian / 碰撞球（机体系）
//   2. InverseKinematicsModelBase —— 足端位置 → 三关节角
//   3. ComModelBase          —— 总质量、质心、浮基局部加速度
//
// 上游：ocs2_anymal_mpc / ocs2_anymal_loopshaping_mpc 的 getAnymalInterface
// 下游：ocs2_quadruped_interface 把这些对象塞进 OCP
//
// 标量类型：
//   scalar_t     数值仿真 / dummy MRT
//   ad_scalar_t  CppAD 自动微分，给代价和约束生成代码
//
// 目前枚举里只有 Camel。演示 launch 通常把 anymal_c 的 URDF 路径直接传给
// getUrdfString(path)，并不走这个枚举。
//

#pragma once

#include <ocs2_switched_model_interface/core/ComModelBase.h>
#include <ocs2_switched_model_interface/core/InverseKinematicsModelBase.h>
#include <ocs2_switched_model_interface/core/KinematicsModelBase.h>

#include "ocs2_anymal_models/FrameDeclaration.h"

namespace anymal {

/** 预定义 URDF 的枚举。新增型号时必须同步 getUrdfPath() 和 stringToAnymalModel()。 */
enum class AnymalModel { Camel };

std::string toString(AnymalModel model);

/** @param name 目前只认 "camel"（小写）。未知名字会抛 unordered_map::at 异常。 */
AnymalModel stringToAnymalModel(const std::string& name);

/** 返回包内预定义 URDF 的绝对路径，或从给定路径读取完整 XML 字符串。 */
std::string getUrdfPath(AnymalModel model);
std::string getUrdfString(const std::string& urdfPath);
std::string getUrdfString(AnymalModel model);

/**
 * 工厂函数：frameDeclaration 给出 link / 关节名和足序，urdf 给出几何与惯量。
 *
 * 内部都会先构造一份 PinocchioInterface。COM 那两个用带 free-flyer 的模型
 * （机身 7 维位姿 + 12 关节）；运动学 / IK 用固定基模型（只有 12 关节）。
 */
std::unique_ptr<switched_model::InverseKinematicsModelBase> getAnymalInverseKinematics(const FrameDeclaration& frameDeclaration,
                                                                                       const std::string& urdf);

std::unique_ptr<switched_model::KinematicsModelBase<ocs2::scalar_t>> getAnymalKinematics(const FrameDeclaration& frameDeclaration,
                                                                                         const std::string& urdf);

std::unique_ptr<switched_model::KinematicsModelBase<ocs2::ad_scalar_t>> getAnymalKinematicsAd(const FrameDeclaration& frameDeclaration,
                                                                                              const std::string& urdf);

std::unique_ptr<switched_model::ComModelBase<ocs2::scalar_t>> getAnymalComModel(const FrameDeclaration& frameDeclaration,
                                                                                const std::string& urdf);

std::unique_ptr<switched_model::ComModelBase<ocs2::ad_scalar_t>> getAnymalComModelAd(const FrameDeclaration& frameDeclaration,
                                                                                     const std::string& urdf);

}  // namespace anymal
