//
// Created by rgrandia on 17.02.20.
//
// 无 loopshaping 的普通 MPC 入口：把 URDF + task 配置组装成 QuadrupedInterface。
//
// 流水线位置：
//   ocs2_anymal_models 提供运动学 / COM / IK
//   本文件把它们和 task.info 里的代价、约束、摆动、初始状态捆在一起
//   AnymalMpcNode / AnymalDummyMRT 再拿这个接口去求解或可视化
//
// 状态仍是 switched-model 的 24 维，没有滤波器增广。
//

#pragma once

#include <ocs2_quadruped_interface/QuadrupedInterface.h>

#include <ocs2_anymal_models/AnymalModels.h>
#include <ocs2_anymal_models/FrameDeclaration.h>

namespace anymal
{
    /**
     * 从 task 目录组装接口。
     * @param urdf        URDF 的 XML 字符串（不是路径）
     * @param taskFolder  含 task.info 和 frame_declaration.info 的目录，
     *                    例如 share/ocs2_anymal_mpc/config/c_series
     */
    std::unique_ptr<switched_model::QuadrupedInterface> getAnymalInterface(
        const std::string& urdf, const std::string& taskFolder);

    /**
     * 已经解析好 Settings 和 FrameDeclaration 时用。
     * analyticalInverseKinematics_ 为 true 才构造解析 IK，否则 invKin 保持空指针。
     * 返回的是 QuadrupedPointfootInterface（点足模型）。
     */
    std::unique_ptr<switched_model::QuadrupedInterface> getAnymalInterface(const std::string& urdf,
                                                                           switched_model::QuadrupedInterface::Settings
                                                                           settings,
                                                                           const FrameDeclaration& frameDeclaration);

    /** share/ocs2_anymal_mpc/config/<configName>，演示里 configName 是 c_series。 */
    std::string getConfigFolder(const std::string& configName);

    /** 上面那个目录下的 task.info 绝对路径。 */
    std::string getTaskFilePath(const std::string& configName);
} // end of namespace anymal
