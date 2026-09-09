//
// Created by rgrandia on 23.06.20.
//
// 凸落足域：一块 TerrainPlane + 地形系 x-y 上的凸多边形边界（逆时针）。
//
// boundary 为空表示“整块无限平面都可以踩”（PlanarTerrainModel 默认如此）。
// 有边界时 StancePhase 会生成 A p_world + b >= 0，FootPlacementCost 软约束足端。
//
// 投影：先变到地形系，2D 凸包投影（内部距离为负的平方），再抬回 z=0 的平面。
//

#pragma once

#include <limits>
#include <utility>

#include "ocs2_switched_model_interface/core/SwitchedModel.h"

#include "ocs2_switched_model_interface/terrain/TerrainPlane.h"

namespace switched_model
{
    /**
     * 局部凸地形。boundary 在平面局部 xy，最后一点连回第一点。
     */
    struct ConvexTerrain
    {
        /// Plane coordinate defining the origin of the terrain
        TerrainPlane plane;

        /// Boundary points x-y in the terrain frame, points are order counter-clockwise. The last point is connected to the first point
        std::vector<vector2_t> boundary;
    };

    inline int getNextVertex(int i, size_t N)
    {
        int next = i + 1;
        return (next < N) ? next : 0; // next point with wrap around
    }

    inline int getPreviousVertex(int i, size_t N)
    {
        return (i > 0) ? (i - 1) : (N - 1); // previous point with wrap around
    }

    /**
     * 把 2D 点投到凸多边形边界。返回 (有符号距离平方, 投影点)：
     * 内部为负、外部为正、边上为 0。距离是到最近边/顶点的欧氏距离平方。
     *
     * Projects a 2D point into boundary of a 2D convex polygon.
     * @param [in] boundary: The vertices of the polygon in clockwise or counter-clockwise order.
     * @param [in] p: The 2D point.
     * @return A pair of signed squared distance to the boundary (negative inside, positive outside) and the projected point.
     */
    inline std::pair<scalar_t, vector2_t> projectToConvex2dPolygonBoundary(
        const std::vector<vector2_t>& boundary, const vector2_t& p)
    {
        vector2_t image = p;
        scalar_t dist2 = std::numeric_limits<scalar_t>::max();
        auto saveIfCloser = [&p, &dist2, &image](const vector2_t& q)
        {
            const scalar_t newDist2 = (p - q).squaredNorm();
            if (newDist2 < dist2)
            {
                dist2 = newDist2;
                image = q;
            }
        };

        bool isInside = true;
        for (int i = 0; i < boundary.size(); i++)
        {
            const auto& p1 = boundary[i];
            const auto& p2 = boundary[getNextVertex(i, boundary.size())];

            const vector2_t p12 = p2 - p1;
            const scalar_t r = p12.dot(p - p1) / p12.squaredNorm();

            if (r > 1.0)
            {
                saveIfCloser(p2);
            }
            else if (r < 0.0)
            {
                saveIfCloser(p1);
                isInside = false; // the point is outside since the angle is obtuse
            }
            else
            {
                const vector2_t q = p1 + r * p12;
                saveIfCloser(q);
            }
        } // end of i loop

        return {(isInside ? -dist2 : dist2), image};
    }

    /**
     * 3D 点投到凸多边形所在平面：先到地形系，内部则 z=0 原 xy，外部则投到 2D 边界。
     *
     * Projects a 3D point onto a 3D convex polygon.
     * @param [in] convexTerrain: The 3D convex polygon.
     * @param [in] p: The 3D point.
     * @return The projected point.
     */
    inline vector3_t projectToConvex3dPolygon(const ConvexTerrain& convexTerrain, const vector3_t& p)
    {
        const vector3_t local_p = positionInTerrainFrameFromPositionInWorld(p, convexTerrain.plane);
        const vector2_t local_2d_p(local_p.x(), local_p.y());

        const auto distance2ImagePair = projectToConvex2dPolygonBoundary(convexTerrain.boundary, local_2d_p);

        vector3_t local_q;
        if (distance2ImagePair.first <= 0.0)
        {
            // the 2d local point is inside polygon
            local_q << local_2d_p, 0.0;
        }
        else
        {
            // the 2d local point is outside polygon
            local_q << distance2ImagePair.second, 0.0;
        }

        return positionInWorldFrameFromPositionInTerrain(local_q, convexTerrain.plane);
    }
} // namespace switched_model
