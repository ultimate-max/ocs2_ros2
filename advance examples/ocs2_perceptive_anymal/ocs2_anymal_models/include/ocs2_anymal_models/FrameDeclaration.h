//
// URDF 名称适配：告诉 Pinocchio「哪个 link 是机身、哪条腿、哪个是足端」。
//
// switched-model 的足序写死为 LF, RF, LH, RH（左前、右前、左后、右后），
// 每条腿关节顺序写死为 HAA, HFE, KFE。URDF 里的名字和遍历顺序都可以不同，
// 所以必须有一份声明把两边对上。
//
// 典型来源：urdf/frame_declaration_anymal_c.info，或各 MPC 包
// config/c_series/frame_declaration.info（内容相同）。
//
// 读文件时 legs[0..3] 按 left_front / right_front / left_hind / right_hind 填，
// 不要按 URDF 出现顺序填。
//

#pragma once

#include <ocs2_switched_model_interface/core/SwitchedModel.h>

namespace anymal {

/**
 * 一个近似碰撞球：挂在某个 link / joint frame 上，中心 = frame 原点 + offset。
 *
 * offset 在该 frame 里表达。radius 单位米。摆动腿避障用，不是完整碰撞网格。
 */
struct CollisionDeclaration {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  std::string link;  // 碰撞球所属 link 或 joint frame 名。
  switched_model::scalar_t radius;
  switched_model::vector3_t offset;
};

/**
 * 一条腿在 URDF 里的三个关键名字。
 * - root：髋部参考 frame（通常是 HAA 关节 frame）
 * - tip：足端 frame（接触点）
 * - joints：从髋到膝的运动链，必须正好 3 个（解析 IK 依赖这个）
 */
struct LimbFrames {
  std::string root;
  std::string tip;
  std::vector<std::string> joints;
};

/**
 * 整机坐标系声明。
 * - root：机身 base frame，通常叫 "base"
 * - legs：长度 4，下标就是 OCS2 足序
 * - collisions：可选的碰撞球列表
 */
struct FrameDeclaration {
  std::string root;
  switched_model::feet_array_t<LimbFrames> legs;
  std::vector<CollisionDeclaration> collisions;
};

/**
 * 按固定 OCS2 足序拼接四条腿的 12 个关节名称：
 *   [LF_HAA, LF_HFE, LF_KFE, RF_..., LH_..., RH_...]
 */
std::vector<std::string> getJointNames(const FrameDeclaration& frameDeclaration);

/** 从 .info 文件读取一条腿的 root/tip/joints，或完整 frame declaration。 */
LimbFrames limbFramesFromFile(const std::string& file, const std::string& field);

FrameDeclaration frameDeclarationFromFile(const std::string& file);

}  // namespace anymal
