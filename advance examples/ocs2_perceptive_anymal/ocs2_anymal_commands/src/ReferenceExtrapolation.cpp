/* 根据速度命令前向外推机身参考，并贴合平面地形或 elevation map；速度由相邻姿态的有限差分反算，而非动力学积分。 */

#include "ocs2_anymal_commands/ReferenceExtrapolation.h"

#include <ocs2_anymal_commands/TerrainAdaptation.h>
#include <ocs2_switched_model_interface/core/Rotations.h>
#include <ocs2_switched_model_interface/terrain/PlaneFitting.h>
#include <grid_map_filters_rsl/lookup.hpp>

namespace switched_model {

namespace {
void addVelocitiesFromFiniteDifference(BaseReferenceTrajectory& baseRef) {
  // 末点复用最后一段差分，使所有轨迹数组长度均为 horizon.N。
  auto N = baseRef.time.size();
  if (N <= 1) {
    return;
  }

  baseRef.linearVelocityInWorld.clear();
  baseRef.angularVelocityInWorld.clear();
  baseRef.linearVelocityInWorld.reserve(N);
  baseRef.angularVelocityInWorld.reserve(N);

  for (int k = 0; (k + 1) < baseRef.time.size(); ++k) {
    auto dt = baseRef.time[k + 1] - baseRef.time[k];
    baseRef.angularVelocityInWorld.push_back(rotationErrorInWorldEulerXYZ(baseRef.eulerXyz[k + 1], baseRef.eulerXyz[k]) / dt);
    baseRef.linearVelocityInWorld.push_back((baseRef.positionInWorld[k + 1] - baseRef.positionInWorld[k]) / dt);
  }

  auto dt = baseRef.time[N - 1] - baseRef.time[N - 2];
  baseRef.angularVelocityInWorld.push_back(rotationErrorInWorldEulerXYZ(baseRef.eulerXyz[N - 1], baseRef.eulerXyz[N - 2]) / dt);
  baseRef.linearVelocityInWorld.push_back((baseRef.positionInWorld[N - 1] - baseRef.positionInWorld[N - 2]) / dt);
}
}  // namespace

Eigen::Vector2d velocityCommand2dInWorld(double headingVelocity, double lateralVelocity, double yaw) {
  // 命令先在 heading 坐标系表示 [前向, 横向]，再绕世界 z 轴旋转到世界 xy。
  Eigen::Vector2d commandInBase{headingVelocity, lateralVelocity};
  rotateInPlace2d(commandInBase, yaw);
  return commandInBase;
}

Base2dReferenceTrajectory generate2DExtrapolatedBaseReference(const BaseReferenceHorizon& horizon, const BaseReferenceState& initialState,
                                                              const BaseReferenceCommand& command) {
  // 水平面显式 Euler 积分；线速度使用半步 yaw，减小转弯时的位置误差。
  const double dt = horizon.dt;  // 显式欧拉步长，N 个点覆盖 (N-1)*dt 秒

  Base2dReferenceTrajectory baseRef;
  baseRef.time.reserve(horizon.N);
  baseRef.yaw.reserve(horizon.N);
  baseRef.positionInWorld.reserve(horizon.N);

  baseRef.time.push_back(initialState.t0);

    // 水平面投影：丢掉 roll/pitch，只保留 yaw。TerrainPlane() 默认是水平面。
  baseRef.positionInWorld.emplace_back(initialState.positionInWorld.x(), initialState.positionInWorld.y());
  baseRef.yaw.emplace_back(alignDesiredOrientationToTerrain(initialState.eulerXyz, TerrainPlane()).z());

  for (int k = 1; k < horizon.N; ++k) {
    baseRef.time.push_back(baseRef.time.back() + dt);

    // 用半步 yaw 把机体系速度旋到世界系，再积分位置、再积分 yaw。
    const auto commandedLinearVelocityInWorld =
        velocityCommand2dInWorld(command.headingVelocity, command.lateralVelocity, baseRef.yaw.back() + 0.5 * dt * command.yawRate);

    baseRef.positionInWorld.push_back(baseRef.positionInWorld.back() + dt * commandedLinearVelocityInWorld);
    baseRef.yaw.push_back(baseRef.yaw.back() + dt * command.yawRate);
  }

  return baseRef;
}

BaseReferenceTrajectory generateExtrapolatedBaseReference(const BaseReferenceHorizon& horizon, const BaseReferenceState& initialState,
                                                          const BaseReferenceCommand& command, const TerrainPlane& projectedHeadingFrame) {
  // 先生成 x/y/yaw，再用固定地形平面恢复三维 COM 高度及 roll/pitch。
  auto reference2d = generate2DExtrapolatedBaseReference(horizon, initialState, command);

  BaseReferenceTrajectory baseRef;
  baseRef.time = std::move(reference2d.time);
  baseRef.eulerXyz.reserve(horizon.N);
  baseRef.positionInWorld.reserve(horizon.N);

  // 每个采样：xy 来自 2D 积分，z/roll/pitch 贴到给定平面。
  for (int k = 0; k < horizon.N; ++k) {
    baseRef.positionInWorld.push_back(
        adaptDesiredPositionHeightToTerrain(reference2d.positionInWorld[k], projectedHeadingFrame, command.baseHeight));
    baseRef.eulerXyz.emplace_back(alignDesiredOrientationToTerrain({0.0, 0.0, reference2d.yaw[k]}, projectedHeadingFrame));
  }

  addVelocitiesFromFiniteDifference(baseRef);
  return baseRef;
}

BaseReferenceTrajectory generateExtrapolatedBaseReference(const BaseReferenceHorizon& horizon, const BaseReferenceState& initialState,
                                                          const BaseReferenceCommand& command, const grid_map::GridMap& gridMap,
                                                          double nominalStanceWidthInHeading, double nominalStanceWidthLateral) {
  const auto& baseReferenceLayer = gridMap.get("smooth_planar");  // 缺少该层会在这里抛异常

  // 由当前预测机身下的四个足端采样拟合局部平面，得到随位置变化的 heading frame。
  auto getLocalHeadingFrame = [&](const vector2_t& baseXYPosition, scalar_t yaw) {
    vector2_t lfOffset(nominalStanceWidthInHeading / 2.0, nominalStanceWidthLateral / 2.0);
    vector2_t rfOffset(nominalStanceWidthInHeading / 2.0, -nominalStanceWidthLateral / 2.0);
    vector2_t lhOffset(-nominalStanceWidthInHeading / 2.0, nominalStanceWidthLateral / 2.0);
    vector2_t rhOffset(-nominalStanceWidthInHeading / 2.0, -nominalStanceWidthLateral / 2.0);
    // 四个虚拟足端先在 heading 系给出前后左右偏移，再旋到世界 xy，最后加上机身中心。
    rotateInPlace2d(lfOffset, yaw);
    rotateInPlace2d(rfOffset, yaw);
    rotateInPlace2d(lhOffset, yaw);
    rotateInPlace2d(rhOffset, yaw);
    lfOffset += baseXYPosition;
    rfOffset += baseXYPosition;
    lhOffset += baseXYPosition;
    rhOffset += baseXYPosition;

    auto interp = [&](const vector2_t& offset) -> vector3_t {
      auto projection = grid_map::lookup::projectToMapWithMargin(gridMap, grid_map::Position(offset.x(), offset.y()));

      try {
        auto z = gridMap.atPosition("smooth_planar", projection, grid_map::InterpolationMethods::INTER_NEAREST);
        return vector3_t(offset.x(), offset.y(), z);
      } catch (std::out_of_range& e) {
        // 靠近地图边缘时向地图中心回退，避免单点越界中断参考外推。
        double interp = gridMap.getResolution() / (projection - gridMap.getPosition()).norm();
        projection = (1.0 - interp) * projection + interp * gridMap.getPosition();
        auto z = gridMap.atPosition("smooth_planar", projection, grid_map::InterpolationMethods::INTER_NEAREST);
        return vector3_t(offset.x(), offset.y(), z);
      }
    };

    vector3_t lfVerticalProjection = interp(lfOffset);
    vector3_t rfVerticalProjection = interp(rfOffset);
    vector3_t lhVerticalProjection = interp(lhOffset);
    vector3_t rhVerticalProjection = interp(rhOffset);

    const auto normalAndPosition = estimatePlane({lfVerticalProjection, rfVerticalProjection, lhVerticalProjection, rhVerticalProjection});

    TerrainPlane terrainPlane(normalAndPosition.position, orientationWorldToTerrainFromSurfaceNormalInWorld(normalAndPosition.normal));
    return getProjectedHeadingFrame({0.0, 0.0, yaw}, terrainPlane);
  };

  auto reference2d = generate2DExtrapolatedBaseReference(horizon, initialState, command);

  BaseReferenceTrajectory baseRef;
  baseRef.time = std::move(reference2d.time);
  baseRef.eulerXyz.reserve(horizon.N);
  baseRef.positionInWorld.reserve(horizon.N);

  // 每个时间点独立拟合地形，坡度变化会反映在参考 roll/pitch 和 COM z 中。
  for (int k = 0; k < horizon.N; ++k) {
    const auto projectedHeadingFrame = getLocalHeadingFrame(reference2d.positionInWorld[k], reference2d.yaw[k]);

    baseRef.positionInWorld.push_back(
        adaptDesiredPositionHeightToTerrain(reference2d.positionInWorld[k], projectedHeadingFrame, command.baseHeight));
    baseRef.eulerXyz.emplace_back(alignDesiredOrientationToTerrain({0.0, 0.0, reference2d.yaw[k]}, projectedHeadingFrame));
  }

  addVelocitiesFromFiniteDifference(baseRef);
  return baseRef;
}

}  // namespace switched_model
