//
// Created by rgrandia on 13.02.20.
//
// 感知 / loopshaping MPC 入口：在普通 QuadrupedInterface 外包一层滤波器增广。
//
// 和 ocs2_anymal_mpc 的差别：
//   1. 多读 loopshaping.info，把接触力 / 关节速度通道串上 S 滤波器
//   2. 求解器看到的状态是 48 维 = 24 系统 + 24 滤波器（见 LoopshapingDimensions.h）
//   3. 机器人真实状态仍是 24 维；dummy / 可视化会拆回系统状态
//
// 内部仍调用 getAnymalInterface()，再 wrap 成 QuadrupedLoopshapingInterface。
//

#pragma once

#include <ocs2_anymal_models/AnymalModels.h>
#include <ocs2_quadruped_loopshaping_interface/QuadrupedLoopshapingInterface.h>

namespace anymal {

/**
 * 从配置目录组装 loopshaping 接口。
 * @param urdf         URDF XML 字符串
 * @param configFolder 含 task.info、frame_declaration.info、loopshaping.info
 */
std::unique_ptr<switched_model_loopshaping::QuadrupedLoopshapingInterface> getAnymalLoopshapingInterface(const std::string& urdf,
                                                                                                         const std::string& configFolder);

/**
 * 已经解析好 Settings / FrameDeclaration / LoopshapingDefinition 时用。
 * 会把 quadrupedInterface->nominalCostApproximation().dfduu 写进
 * loopshapingDefinition->costMatrix()，作为滤波后输入的二次代价 R。
 */
std::unique_ptr<switched_model_loopshaping::QuadrupedLoopshapingInterface> getAnymalLoopshapingInterface(
    const std::string& urdf, switched_model::QuadrupedInterface::Settings settings, const FrameDeclaration& frameDeclaration,
    std::shared_ptr<ocs2::LoopshapingDefinition> loopshapingDefinition);

std::string getConfigFolderLoopshaping(const std::string& configName);

std::string getTaskFilePathLoopshaping(const std::string& configName);

}  // end of namespace anymal
