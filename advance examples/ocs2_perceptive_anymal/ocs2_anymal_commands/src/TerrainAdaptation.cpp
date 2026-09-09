/* 世界系命令到局部地形切平面的几何适配工具：保持 heading，并使机身 z 轴对齐地形法向；Euler 角采用 XYZ 约定。 */

#include "ocs2_anymal_commands/TerrainAdaptation.h"

namespace switched_model {

vector3_t adaptDesiredPositionHeightToTerrain(const vector3_t& desiredPosition, const TerrainPlane& terrainPlane, scalar_t desiredHeight) {
  // 三维重载只保留 x/y；高度由对应地形点 z 加 desiredHeight 决定。
  return adaptDesiredPositionHeightToTerrain(vector2_t{desiredPosition.x(), desiredPosition.y()}, terrainPlane, desiredHeight);
}

vector3_t adaptDesiredPositionHeightToTerrain(const vector2_t& desiredXYPosition, const TerrainPlane& terrainPlane,
                                              scalar_t desiredHeight) {
  // 沿世界重力方向投影，而非沿平面法向，符合竖直 COM 高度的语义。
  const auto adaptedHeight = projectPositionInWorldOntoPlaneAlongGravity(desiredXYPosition, terrainPlane).z() + desiredHeight;
  return {desiredXYPosition.x(), desiredXYPosition.y(), adaptedHeight};
}

vector3_t eulerXYZFromRotationMatrix(const matrix3_t& orientationTargetToWorld, scalar_t referenceYaw) {
  // 消除 Euler 多解，并令 yaw 靠近参考值，避免轨迹在 +/-pi 处跳变。
  vector3_t eulerXYZ = orientationTargetToWorld.eulerAngles(0, 1, 2);
  ocs2::makeEulerAnglesUnique(eulerXYZ);
  eulerXYZ.z() = ocs2::moduloAngleWithReference(eulerXYZ.z(), referenceYaw);
  return eulerXYZ;
}

vector3_t getHeadingVectorInWorld(const vector3_t& eulerXYZ) {
  // rotationMatrixBaseToOrigin 的第 0 列就是机身 x 轴在世界系的方向。
  return rotationMatrixBaseToOrigin(eulerXYZ).col(0);
}

scalar_t getHeadingAngleInWorld(const vector3_t& eulerXYZ) {
  // 投到水平面后只剩 yaw。TerrainPlane() 默认水平。
  return alignDesiredOrientationToTerrain(eulerXYZ, TerrainPlane()).z();
}

matrix3_t getOrientationProjectedHeadingFrameToWorld(const vector3_t& headingVector, const TerrainPlane& terrainPlane) {
  // 右手系：x = 朝向沿重力投到地形后的方向，z = 地形法向，y = z × x。
  const vector3_t xAxisProjectedHeadingFrame = projectVectorInWorldOntoPlaneAlongGravity(headingVector, terrainPlane).normalized();
  const vector3_t zAxisProjectedHeadingFrame = surfaceNormalInWorld(terrainPlane);
  const vector3_t yAxisProjectedHeadingFrame = zAxisProjectedHeadingFrame.cross(xAxisProjectedHeadingFrame);

  matrix3_t o_R_projectedheading;
  o_R_projectedheading.col(0) = xAxisProjectedHeadingFrame;
  o_R_projectedheading.col(1) = yAxisProjectedHeadingFrame;
  o_R_projectedheading.col(2) = zAxisProjectedHeadingFrame;
  return o_R_projectedheading;
}

TerrainPlane getProjectedHeadingFrame(const vector3_t& eulerXYZ, const TerrainPlane& terrainPlane) {
  // TerrainPlane 保存 world->frame；此处由 target->world 旋转转置得到它。
  const vector3_t xAxisInWorld = getHeadingVectorInWorld(eulerXYZ);
  return {terrainPlane.positionInWorld, getOrientationProjectedHeadingFrameToWorld(xAxisInWorld, terrainPlane).transpose()};
}

vector3_t alignDesiredOrientationToTerrain(const vector3_t& desiredEulerXYZ, const TerrainPlane& terrainPlane) {
  // 只保留期望前方；roll/pitch 由地形法向唯一确定。
  const vector3_t xAxisInWorld = getHeadingVectorInWorld(desiredEulerXYZ);
  matrix3_t o_R_adapted = getOrientationProjectedHeadingFrameToWorld(xAxisInWorld, terrainPlane);

  // 还原 Euler 时 yaw 靠近原来的 desiredEulerXYZ.z()，避免 ±π 跳变。
  return eulerXYZFromRotationMatrix(o_R_adapted, desiredEulerXYZ.z());
}

vector3_t advanceOrientationInWorld(const vector3_t& eulerXYZ, const vector3_t& unitRotationAxisInWorld, double angle) {
  // 左乘世界系增量旋转，所以 axis 必须在世界系。
  const matrix3_t world_R_curr = rotationMatrixBaseToOrigin(eulerXYZ);

  const matrix3_t delta_R = Eigen::AngleAxis<scalar_t>(angle, unitRotationAxisInWorld).toRotationMatrix();

  // world_R_new = ΔR * world_R_curr
  const matrix3_t world_R_new = delta_R * world_R_curr;
  const vector3_t advancedEulerXYZ = eulerXYZFromRotationMatrix(world_R_new, eulerXYZ.z());

  return advancedEulerXYZ;
}

}  // namespace switched_model
