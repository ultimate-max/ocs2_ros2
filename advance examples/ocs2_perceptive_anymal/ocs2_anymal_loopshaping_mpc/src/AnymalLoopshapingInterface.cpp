//
// Created by rgrandia on 13.02.20.
//
// 读 task.info + frame_declaration.info + loopshaping.info，
// 先 getAnymalInterface，再按 eliminate-pattern 包一层滤波器。
//
// loopshaping_property_tree::load() 看到 s_inv_filter 会 invert=true 得到 S，
// 类型是 LoopshapingType::eliminatepattern：增广系统的输入是滤波后的 v，
// 原系统输入 u 由滤波器状态和 v 线性组合还原。
//

#include "ocs2_anymal_loopshaping_mpc/AnymalLoopshapingInterface.h"

#include <ocs2_anymal_mpc/AnymalInterface.h>

#include <ament_index_cpp/get_package_share_directory.hpp>

#include "rclcpp/rclcpp.hpp"

namespace anymal {

std::unique_ptr<switched_model_loopshaping::QuadrupedLoopshapingInterface>
getAnymalLoopshapingInterface(const std::string& urdf,
                              const std::string& configFolder) {
  return getAnymalLoopshapingInterface(
      urdf, switched_model::loadQuadrupedSettings(configFolder + "/task.info"),
      frameDeclarationFromFile(configFolder + "/frame_declaration.info"),
      ocs2::loopshaping_property_tree::load(configFolder +
                                            "/loopshaping.info"));
}

std::unique_ptr<switched_model_loopshaping::QuadrupedLoopshapingInterface>
getAnymalLoopshapingInterface(
    const std::string& urdf,
    switched_model::QuadrupedInterface::Settings settings,
    const FrameDeclaration& frameDeclaration,
    std::shared_ptr<ocs2::LoopshapingDefinition> loopshapingDefinition) {
  auto quadrupedInterface =
      getAnymalInterface(urdf, std::move(settings), frameDeclaration);
  // 用名义工况的输入 Hessian 当滤波输入的二次代价，避免再手调一整张 R。
  loopshapingDefinition->costMatrix() =
      quadrupedInterface->nominalCostApproximation().dfduu;
  loopshapingDefinition->print();

  return std::make_unique<
      switched_model_loopshaping::QuadrupedLoopshapingInterface>(
      std::move(quadrupedInterface), std::move(loopshapingDefinition));
}

std::string getConfigFolderLoopshaping(const std::string& configName) {
  return ament_index_cpp::get_package_share_directory(
             "ocs2_anymal_loopshaping_mpc") +
         "/config/" + configName;
}

std::string getTaskFilePathLoopshaping(const std::string& configName) {
  return getConfigFolderLoopshaping(configName) + "/task.info";
}

}  // end of namespace anymal
