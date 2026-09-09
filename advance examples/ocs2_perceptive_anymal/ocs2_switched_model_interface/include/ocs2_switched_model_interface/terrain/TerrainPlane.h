//
// Created by rgrandia on 21.04.20.
//
// 局部地形平面：一个世界系原点 + 世界→地形的旋转。
//
// 地形系 z 轴 = 表面法向（世界系下是 orientationWorldToTerrain 的第 3 行）。
// 注意存的是 WorldToTerrain，不是 TerrainToWorld；从 Isometry3d 构造时会对线性部分取转置。
//
// 两类投影不要混：
//   projectPositionInWorldOntoPlane              沿法向正交投影
//   projectPositionInWorldOntoPlaneAlongGravity  沿世界重力（-z）投影，xy 不变
// 机身高度、落足启发式用后者，这样“离地 0.55 m”始终是竖直高度。
//

#pragma once

#include "ocs2_switched_model_interface/core/SwitchedModel.h"

namespace switched_model
{
    /**
     * 平面地形：原点在 positionInWorld，法向是地形系 +z。
     *
     * Planar terrain represented by a single coordinate frame.
     * - The terrain frame is located at positionInWorld.
     * - The surface normal points in positive z direction in the terrain frame.
     */
    struct TerrainPlane
    {
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW
        vector3_t positionInWorld;              ///< 平面原点，世界系
        matrix3_t orientationWorldToTerrain;    ///< 世界→地形。第 3 行 = 法向ᵀ

        TerrainPlane() : positionInWorld(vector3_t::Zero()), orientationWorldToTerrain(matrix3_t::Identity())
        {
        }

        TerrainPlane(vector3_t positionInWorld_, matrix3_t orientationWorldToTerrain_)
            : positionInWorld(std::move(positionInWorld_)),
              orientationWorldToTerrain(std::move(orientationWorldToTerrain_))
        {
        }

        explicit TerrainPlane(const Eigen::Isometry3d& transform)
            : positionInWorld(transform.translation()), orientationWorldToTerrain(transform.linear().transpose())
        {
        }
    };

    /** 法向 + 平面上一点。点云拟合的返回值。 */
    struct NormalAndPosition
    {
        vector3_t normal;
        vector3_t position;
    };

    /** 世界系表面法向 = 地形系 z 轴。 */
    inline vector3_t surfaceNormalInWorld(const TerrainPlane& terrainPlane)
    {
        return terrainPlane.orientationWorldToTerrain.row(2).transpose();
    }

    /**
     * 由法向构造切平面 xy 基（2×3）。绕法向的绝对朝向不指定。
     * 法向几乎平行世界 x 时换用 y 轴叉乘，避免退化。
     *
     * Constructs the x-y unit vectors for a given z-axis. The absolute orientation of the x-y vectors is unspecified.
     * @param surfaceNormal (z-axis) of the terrain.
     * @return 2x3 matrix forming the [x-axis; y-axis] of the terrain
     */
    inline Eigen::Matrix<scalar_t, 2, 3> tangentialBasisFromSurfaceNormal(const vector3_t& surfaceNormal)
    {
        // Cross with any vector that is not equal to surfaceNormal
        Eigen::Vector3d yAxisInGlobal = surfaceNormal.cross(Eigen::Vector3d::UnitX());
        {
            // Normalize the yAxis. Need to pick a different direction if z happened to intersect with unitX
            const auto ySquaredNorm = yAxisInGlobal.squaredNorm();
            const double crossTolerance = 1e-3;
            if (ySquaredNorm > crossTolerance)
            {
                yAxisInGlobal /= std::sqrt(ySquaredNorm);
            }
            else
            {
                // normal was almost equal to unitX. Pick the y-axis in a different way (approximately equal to unitY):
                yAxisInGlobal = surfaceNormal.cross(Eigen::Vector3d::UnitY().cross(surfaceNormal)).normalized();
            }
        }

        // Assumes the surface normal is normalized
        Eigen::Matrix<scalar_t, 2, 3> tangentBasis;
        tangentBasis.row(0) = yAxisInGlobal.cross(surfaceNormal);
        tangentBasis.row(1) = yAxisInGlobal;
        return tangentBasis;
    }

    /**
     * 由世界系法向构造 World→Terrain 旋转，z 对齐法向，绕 z 的 yaw 不指定。
     *
     * Constructs a rotation matrix from the specified surface normal (z-axis). The rotation around the surface normal is unspecified.
     * @param surfaceNormal
     * @return Rotation matrix world to terrain, where the terrain frame has the z-axis aligned with the specified surface normal.
     */
    inline matrix3_t orientationWorldToTerrainFromSurfaceNormalInWorld(const vector3_t& surfaceNormal)
    {
        Eigen::Matrix<scalar_t, 2, 3> tangents = tangentialBasisFromSurfaceNormal(surfaceNormal);
        matrix3_t orientationWorldToTerrain;
        orientationWorldToTerrain.topRows(2) = tangents;
        orientationWorldToTerrain.row(2) = surfaceNormal.transpose();
        return orientationWorldToTerrain;
    }

    /** 世界系点 → 地形系。 */
    inline vector3_t positionInTerrainFrameFromPositionInWorld(const vector3_t& positionWorld,
                                                               const TerrainPlane& terrainPlane)
    {
        return terrainPlane.orientationWorldToTerrain * (positionWorld - terrainPlane.positionInWorld);
    }

    /** 地形系点 → 世界系。 */
    inline vector3_t positionInWorldFrameFromPositionInTerrain(const vector3_t& positionInTerrain,
                                                               const TerrainPlane& terrainPlane)
    {
        return terrainPlane.orientationWorldToTerrain.transpose() * positionInTerrain + terrainPlane.positionInWorld;
    }

    /** 点到平面的有符号正交距离。法向一侧为正（平面上方）。 */
    inline scalar_t terrainSignedDistanceFromPositionInWorld(const vector3_t& positionWorld,
                                                             const TerrainPlane& terrainPlane)
    {
        const vector3_t surfaceNormal = surfaceNormalInWorld(terrainPlane);
        return surfaceNormal.dot(positionWorld - terrainPlane.positionInWorld);
    }

    /** 2D 水平位置沿重力投到平面，返回世界系 3D 点（xy 不变）。 */
    inline vector3_t projectPositionInWorldOntoPlaneAlongGravity(const vector2_t& positionXYWorld,
                                                                 const TerrainPlane& terrainPlane)
    {
        // solve surfaceNormal.dot(projectedPosition - terrainPlane.positionInWorld) = 0
        // Distance = positionWorld.z() - projectedPosition.z()
        const vector3_t surfaceNormal = surfaceNormalInWorld(terrainPlane);
        const scalar_t projectedPositionZ = (surfaceNormal.dot(terrainPlane.positionInWorld) - positionXYWorld.x() *
                surfaceNormal.x() -
                positionXYWorld.y() * surfaceNormal.y()) /
            surfaceNormal.z();
        return {positionXYWorld.x(), positionXYWorld.y(), projectedPositionZ};
    }

    /** 沿法向正交投影到平面。 */
    inline vector3_t projectPositionInWorldOntoPlane(const vector3_t& positionWorld, const TerrainPlane& terrainPlane)
    {
        const vector3_t surfaceNormal = surfaceNormalInWorld(terrainPlane);
        return surfaceNormal.dot(terrainPlane.positionInWorld - positionWorld) * surfaceNormal + positionWorld;
    }

    /** 3D 点沿重力投到平面（只改 z）。 */
    inline vector3_t projectPositionInWorldOntoPlaneAlongGravity(const vector3_t& positionWorld,
                                                                 const TerrainPlane& terrainPlane)
    {
        return projectPositionInWorldOntoPlaneAlongGravity(vector2_t{positionWorld.x(), positionWorld.y()},
                                                           terrainPlane);
    }

    /**
     * 把世界系向量沿重力投到平面取向：xy 分量不变，z 调到与法向垂直。
     * 仍在世界系表达。用来构造 projected heading。
     *
     *  Returns the projection along gravity onto the terrain orientation for a vector represented in world frame
     *  This projection is such that the x-y components of the vector remain unchanged.
     *  The returned vector is still represented in the world frame.
     */
    inline vector3_t projectVectorInWorldOntoPlaneAlongGravity(const vector3_t& vectorInWorld,
                                                               const TerrainPlane& terrainPlane)
    {
        const vector3_t surfaceNormal = surfaceNormalInWorld(terrainPlane);
        vector3_t projectedVector = vectorInWorld;
        // solve
        // 1. projectedVector.x() = vectorInWorld.x();
        // 2. projectedVector.y() = vectorInWorld.y();
        // 3. surfaceNormal.dot(projectedVector) = 0
        projectedVector.z() = -(vectorInWorld.x() * surfaceNormal.x() + vectorInWorld.y() * surfaceNormal.y()) /
            surfaceNormal.z();
        return projectedVector;
    }

    /** 从 Boost INFO 读 position xyz 和 roll/pitch/yaw（XYZ Euler）。 */
    TerrainPlane loadTerrainPlane(const std::string& filename, bool verbose);
} // namespace switched_model
