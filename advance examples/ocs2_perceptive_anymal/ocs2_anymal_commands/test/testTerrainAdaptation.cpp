//
// testTerrainAdaptation.cpp
//
// 验证“贴地形”几何的几条不变量：
//   - 水平地形上，align 不应改变纯 yaw 姿态，乱给的 roll/pitch 会被清掉
//   - getHeadingAngleInWorld 对水平姿态就是 euler.z
//   - 随机斜坡上，适配后机身 x 轴的水平投影方向与期望朝向一致
//     （斜坡会改 roll/pitch，但不许把机器人拧到别的前方去）
//

#include <gtest/gtest.h>

#include "ocs2_anymal_commands/TerrainAdaptation.h"

using namespace switched_model;

TerrainPlane getRandomTerrain() {
  vector3_t eulerXYZ = vector3_t::Random();
  return {vector3_t::Random(), rotationMatrixOriginToBase(eulerXYZ)};
}

TEST(TestTerrainAdaptation, adaptDesiredOrientationToTerrain_flatTerrain) {
  vector3_t eulerXYZ(0, 0, 0.3);
  TerrainPlane flatTerrain = {vector3_t::Random(), rotationMatrixOriginToBase(eulerXYZ)};

  vector3_t desiredEulerXYZ(0, 0, 0.0);
  const auto adaptedEulerXYZ = alignDesiredOrientationToTerrain(desiredEulerXYZ, flatTerrain);
  ASSERT_TRUE(desiredEulerXYZ.isApprox(adaptedEulerXYZ));

  vector3_t desiredEulerXYZ_multipleRotations(0, 0, 10.0);
  const auto adaptedEulerXYZ_multipleRotations = alignDesiredOrientationToTerrain(desiredEulerXYZ_multipleRotations, flatTerrain);
  ASSERT_TRUE(desiredEulerXYZ_multipleRotations.isApprox(adaptedEulerXYZ_multipleRotations));

  vector3_t desiredEulerXYZ_mixed(1.0, 2.0, 10.0);
  const auto adaptedEulerXYZ_mixed = alignDesiredOrientationToTerrain(desiredEulerXYZ_mixed, flatTerrain);
  ASSERT_TRUE(std::abs(adaptedEulerXYZ_mixed.x()) < 1e-9);
  ASSERT_TRUE(std::abs(adaptedEulerXYZ_mixed.y()) < 1e-9);
}

TEST(TestTerrainAdaptation, headingAngle) {
  vector3_t desiredEulerXYZ(0, 0, -0.1);
  const auto headingAngle = getHeadingAngleInWorld(desiredEulerXYZ);
  ASSERT_DOUBLE_EQ(headingAngle, desiredEulerXYZ.z());

  vector3_t desiredEulerXYZ_zero(0, 0, 0);
  const auto headingAngle_zero = getHeadingAngleInWorld(desiredEulerXYZ_zero);
  ASSERT_DOUBLE_EQ(headingAngle_zero, desiredEulerXYZ_zero.z());

  vector3_t desiredEulerXYZ_multipleRotations(0, 0, 10.0);
  const auto headingAngle_multipleRotations = getHeadingAngleInWorld(desiredEulerXYZ_multipleRotations);
  ASSERT_DOUBLE_EQ(headingAngle_multipleRotations, desiredEulerXYZ_multipleRotations.z());
}

TEST(TestTerrainAdaptation, adaptDesiredOrientationToTerrain_randomTerrain) {
  const auto randomTerrain = getRandomTerrain();
  TerrainPlane canonicalTerrain;

  {  // Zero desired angle
    const vector3_t desiredEulerXYZ(0, 0, 0.0);
    const auto adaptedEulerXYZ = alignDesiredOrientationToTerrain(desiredEulerXYZ, randomTerrain);
    const vector3_t adaptedXaxis = rotationMatrixBaseToOrigin(adaptedEulerXYZ).col(0);
    const vector3_t projectedAdaptedXaxis = projectPositionInWorldOntoPlaneAlongGravity(adaptedXaxis, canonicalTerrain).normalized();
    ASSERT_DOUBLE_EQ(projectedAdaptedXaxis.x(), 1.0);
  }

  {  // Multi rotation desired angle
    const vector3_t desiredEulerXYZ(0, 0, 10.0);
    const vector3_t desiredXaxis = rotationMatrixBaseToOrigin(desiredEulerXYZ).col(0);
    const auto adaptedEulerXYZ = alignDesiredOrientationToTerrain(desiredEulerXYZ, randomTerrain);
    const vector3_t adaptedXaxis = rotationMatrixBaseToOrigin(adaptedEulerXYZ).col(0);
    const vector3_t projectedAdaptedXaxis = projectPositionInWorldOntoPlaneAlongGravity(adaptedXaxis, canonicalTerrain).normalized();
    ASSERT_TRUE(desiredXaxis.isApprox(projectedAdaptedXaxis));
  }

  {  // random
    const vector3_t desiredEulerXYZ(0.1, 0.2, -5.0);
    const vector3_t desiredXaxis = rotationMatrixBaseToOrigin(desiredEulerXYZ).col(0);
    const vector3_t projectedDesiredXaxis = projectPositionInWorldOntoPlaneAlongGravity(desiredXaxis, canonicalTerrain).normalized();
    const auto adaptedEulerXYZ = alignDesiredOrientationToTerrain(desiredEulerXYZ, randomTerrain);
    const vector3_t adaptedXaxis = rotationMatrixBaseToOrigin(adaptedEulerXYZ).col(0);
    const vector3_t projectedAdaptedXaxis = projectPositionInWorldOntoPlaneAlongGravity(adaptedXaxis, canonicalTerrain).normalized();
    ASSERT_TRUE(projectedDesiredXaxis.isApprox(projectedAdaptedXaxis));
  }

  {  // Debug : previously produced euler angles around pi, pi, pi
    const vector3_t positionInWorld(-0.00807168, 0.00535307, 0.00841279);
    const vector3_t surfaceNormal(-8.46512e-06, 2.99018e-05, 1);
    TerrainPlane debugTerrain{positionInWorld, orientationWorldToTerrainFromSurfaceNormalInWorld(surfaceNormal)};
    const vector3_t desiredEulerXYZ(-0.000508991, -0.000493831, 0.000299875);
    const vector3_t desiredXaxis = rotationMatrixBaseToOrigin(desiredEulerXYZ).col(0);
    const vector3_t projectedDesiredXaxis = projectPositionInWorldOntoPlaneAlongGravity(desiredXaxis, canonicalTerrain).normalized();
    const auto adaptedEulerXYZ = alignDesiredOrientationToTerrain(desiredEulerXYZ, debugTerrain);
    const vector3_t adaptedXaxis = rotationMatrixBaseToOrigin(adaptedEulerXYZ).col(0);
    const vector3_t projectedAdaptedXaxis = projectPositionInWorldOntoPlaneAlongGravity(adaptedXaxis, canonicalTerrain).normalized();
    ASSERT_TRUE(projectedDesiredXaxis.isApprox(projectedAdaptedXaxis));
  }
}
