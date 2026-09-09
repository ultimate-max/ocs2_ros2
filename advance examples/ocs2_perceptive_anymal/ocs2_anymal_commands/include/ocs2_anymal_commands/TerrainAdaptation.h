//
// Created by rgrandia on 04.05.20.
//
// 把“世界系里的期望位姿”贴到局部地形切平面上。
//
// 四足在斜坡上不能继续跟踪水平姿态，否则机身 z 轴不垂直于地面，足端力锥、
// 摆动轨迹都会偏。这组函数只做几何，不碰动力学：
//
//   adaptDesiredPositionHeightToTerrain  保持 xy，z = 地形高度 + 期望离地高度
//   alignDesiredOrientationToTerrain     机身 z 对齐地形法向，机身 x 的水平投影方向不变
//
// 核心坐标系叫 projected heading frame（投影朝向系）：
// - x：把机身当前 x 轴投到世界水平面，再投到地形上，指向“还是原来那个前方”
// - z：地形法向
// - y：右手系补全
// - 原点：地形平面的原点
//
// 高度投影沿世界重力（世界 -z），不是沿地形法向。这样 “COM 离地 0.55 m”
// 始终是竖直高度，斜坡上不会变成沿法向的 0.55 m。
//
// Euler 角一律 XYZ。从旋转矩阵还原时会：
//   1. makeEulerAnglesUnique 去掉等价的多解
//   2. 让 yaw 靠近给定参考值，避免轨迹在 ±π 处跳变
//

#pragma once

#include <ocs2_robotic_tools/common/RotationTransforms.h>
#include <ocs2_switched_model_interface/core/Rotations.h>
#include <ocs2_switched_model_interface/core/SwitchedModel.h>
#include <ocs2_switched_model_interface/terrain/TerrainPlane.h>

namespace switched_model {

/**
 * 三维重载：丢掉 desiredPosition.z，只用 x/y 再按 desiredHeight 抬高。
 */
vector3_t adaptDesiredPositionHeightToTerrain(const vector3_t& desiredPosition, const TerrainPlane& terrainPlane, scalar_t desiredHeight);

/**
 * 在 (x, y) 处沿重力投到地形，再加上 desiredHeight，得到世界系三维位置。
 */
vector3_t adaptDesiredPositionHeightToTerrain(const vector2_t& desiredXYPosition, const TerrainPlane& terrainPlane, scalar_t desiredHeight);

/**
 * 旋转矩阵 → XYZ Euler。
 * @param referenceYaw 希望新 yaw 靠近的值（弧度）。默认 0。
 */
vector3_t eulerXYZFromRotationMatrix(const matrix3_t& orientationTargetToWorld, scalar_t referenceYaw = 0.0);

/**
 * 机身 x 轴在世界系下的方向，也就是“朝向向量”。
 */
vector3_t getHeadingVectorInWorld(const vector3_t& eulerXYZ);

/**
 * 把朝向投到世界水平面后，与世界 X 轴的夹角（yaw）。
 * 实现上等价于对水平地形调用 alignDesiredOrientationToTerrain 再取 z 分量。
 */
scalar_t getHeadingAngleInWorld(const vector3_t& eulerXYZ);

/**
 * 构造 projected heading frame → world 的旋转矩阵。见文件头定义。
 */
matrix3_t getOrientationProjectedHeadingFrameToWorld(const vector3_t& headingVector, const TerrainPlane& terrainPlane);

/**
 * 把 projected heading frame 包成 TerrainPlane。
 * 注意 TerrainPlane 存的是 world→frame，所以内部会对旋转矩阵取转置。
 *
 * @param eulerXYZ     当前机身姿态，用来取朝向向量
 * @param terrainPlane 要投影上去的地形
 */
TerrainPlane getProjectedHeadingFrame(const vector3_t& eulerXYZ, const TerrainPlane& terrainPlane);

/**
 * 修改期望姿态：z 轴对齐地形法向，水平投影后的前方不变。
 * @return 适配后的 XYZ Euler，yaw 靠近原来的 desiredEulerXYZ.z()
 */
vector3_t alignDesiredOrientationToTerrain(const vector3_t& desiredEulerXYZ, const TerrainPlane& terrainPlane);

/**
 * 绕世界系轴转一个角度，推进姿态。
 * 旋转是左乘的：world_R_new = Rot(axis, angle) * world_R_curr，
 * 所以 axis 必须在世界系里给。
 * @return 连续 yaw 的 XYZ Euler
 */
vector3_t advanceOrientationInWorld(const vector3_t& eulerXYZ, const vector3_t& unitRotationAxisInWorld, double angle);

}  // namespace switched_model
