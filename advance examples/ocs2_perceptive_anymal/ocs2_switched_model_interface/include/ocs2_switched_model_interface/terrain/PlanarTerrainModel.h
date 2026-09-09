//
// Created by rgrandia on 29.04.20.
//
// 无限平面地形。任何查询点都返回同一姿态，原点沿重力投到该平面。
// 自带 PlanarSignedDistanceField：value = 点到平面的有符号正交距离。
//

#pragma once

#include "ocs2_switched_model_interface/core/SwitchedModel.h"
#include "ocs2_switched_model_interface/terrain/PlanarSignedDistanceField.h"
#include "ocs2_switched_model_interface/terrain/TerrainModel.h"

namespace switched_model
{
    /**
     * 整片地面就是一块无限平面。
     *
     * This class models the terrain as a single infinite plane.
     */
    class PlanarTerrainModel : public TerrainModel
    {
    public:
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW
        explicit PlanarTerrainModel(TerrainPlane terrainPlane);
        ~PlanarTerrainModel() override = default;

        TerrainPlane getLocalTerrainAtPositionInWorldAlongGravity(const vector3_t& positionInWorld,
                                                                  std::function<scalar_t(const vector3_t&)>
                                                                  penaltyFunction) const override;

        vector3_t getHighestObstacleAlongLine(const vector3_t& position1InWorld,
                                              const vector3_t& position2InWorld) const override;

        std::vector<vector2_t> getHeightProfileAlongLine(const vector3_t& position1InWorld,
                                                         const vector3_t& position2InWorld) const override;

        const SignedDistanceField* getSignedDistanceField() const override { return &sdf_; }

    private:
        TerrainPlane terrainPlane_;
        PlanarSignedDistanceField sdf_;
    };
} // namespace switched_model
