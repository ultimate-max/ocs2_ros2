//
// Created by rgrandia on 27.11.20.
//
// 点云拟合平面：最小化到各点的法向距离（PCA）。
// 至少 3 个点。法向取最小特征值对应的特征向量，并翻转到 z>0。
// 若点几乎共线（第二特征值≈0），法向退回世界 +z。
//

#pragma once

#include "ocs2_switched_model_interface/core/SwitchedModel.h"
#include "ocs2_switched_model_interface/terrain/TerrainPlane.h"

namespace switched_model
{
    /** 拟合平面。返回世界系单位法向 + 点云均值（当作平面上一点）。 */
    NormalAndPosition estimatePlane(const std::vector<vector3_t>& regressionPoints);
} // namespace switched_model
