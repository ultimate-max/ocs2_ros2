//
// Created by rgrandia on 02.03.20.
//
// 由速度命令向前外推机身参考轨迹。
//
// 感知 MPC（例如 ocs2_anymal_loopshaping_mpc 的 PerceptiveMpcDemo）会调用这里：
// 用户给的是“向前走多快、横移多快、转多快、离地多高”，而 MPC 跟踪的是
// 未来一段时间内的机身位姿。本文件负责把速度积分成位姿序列。
//
// 计算分两步，避免一开始就在三维斜坡上积分：
//   1. generate2DExtrapolatedBaseReference
//      只在水平面做显式欧拉：积分 x、y、yaw
//   2. 再抬到三维
//      - 平面地形 overload：整段用同一个 TerrainPlane
//      - GridMap overload：每个时刻用四个名义足端采样拟合局部平面
//
// 线速度 / 角速度不是用动力学推的，而是相邻位姿的有限差分。
// 这样参考一定和生成的位置序列自洽，代价是末点只能重复最后一段差分。
//

#pragma once

#include <grid_map_core/GridMap.hpp>

#include <ocs2_switched_model_interface/terrain/TerrainPlane.h>

namespace switched_model {

/** 参考地平线：从 t0 起，步长 dt，一共 N 个采样点。 */
struct BaseReferenceHorizon {
  double dt;   ///< 秒
  size_t N;    ///< 包含起点在内的点数
};

/** 外推起点：当前时间、世界系位置、XYZ Euler。 */
struct BaseReferenceState {
  double t0;
  Eigen::Vector3d positionInWorld;
  Eigen::Vector3d eulerXyz;
};

/**
 * 机体速度命令。
 * headingVelocity / lateralVelocity 在“当前朝向”下理解：前向是机身 x，横向是机身 y。
 * yawRate 绕世界竖直轴。baseHeight 是相对地形的期望机身高度，不是世界 z。
 */
struct BaseReferenceCommand {
  double headingVelocity;
  double lateralVelocity;
  double yawRate;
  double baseHeight;
};

/** 水平面参考：只有时间、yaw、xy。三维 lift 之前的中间结果。 */
struct Base2dReferenceTrajectory {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  std::vector<double> time;
  std::vector<double> yaw;
  std::vector<Eigen::Vector2d> positionInWorld;
};

/** 完整机身参考，给 MPC 当基座位姿/速度跟踪目标。 */
struct BaseReferenceTrajectory {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  std::vector<double> time;
  std::vector<Eigen::Vector3d> eulerXyz;
  std::vector<Eigen::Vector3d> positionInWorld;
  std::vector<Eigen::Vector3d> linearVelocityInWorld;
  std::vector<Eigen::Vector3d> angularVelocityInWorld;
};

/**
 * 把机体系 [前向, 横向] 速度旋到世界 xy。
 * @param yaw 当前机身 yaw（世界系）
 */
Eigen::Vector2d velocityCommand2dInWorld(double headingVelocity, double lateralVelocity, double yaw);

/**
 * 水平面欧拉积分。
 * 线速度使用“半步 yaw”（当前 yaw + 0.5*dt*yawRate）再旋转到世界系，
 * 转弯时位置不会明显偏向圆弧内侧。
 */
Base2dReferenceTrajectory generate2DExtrapolatedBaseReference(const BaseReferenceHorizon& horizon, const BaseReferenceState& initialState,
                                                                const BaseReferenceCommand& command);

/**
 * 用固定地形平面把 2D 参考抬到三维：
 * - xy 不变，z = 地形高度 + command.baseHeight
 * - roll/pitch 由地形法向决定，yaw 沿用 2D 结果
 */
BaseReferenceTrajectory generateExtrapolatedBaseReference(const BaseReferenceHorizon& horizon, const BaseReferenceState& initialState,
                                                          const BaseReferenceCommand& command,
                                                          const switched_model::TerrainPlane& projectedHeadingFrame);

/**
 * 用 elevation map（层名 "smooth_planar"）逐点拟合局部地形后再抬到三维。
 *
 * @param nominalStanceWidthInHeading  前后足间距，用来在机身周围摆四个虚拟足端
 * @param nominalStanceWidthLateral    左右足间距
 *
 * 四个虚拟足端投影到地图取高程，拟合平面，再得到该时刻的 projected heading frame。
 * 地图边缘越界时会向地图中心回退一个分辨率，避免单点失败中断整段外推。
 */
BaseReferenceTrajectory generateExtrapolatedBaseReference(const BaseReferenceHorizon& horizon, const BaseReferenceState& initialState,
                                                          const BaseReferenceCommand& command, const grid_map::GridMap& gridMap,
                                                          double nominalStanceWidthInHeading, double nominalStanceWidthLateral);

}  // namespace switched_model
