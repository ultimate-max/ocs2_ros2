//
// Created by rgrandia on 14.08.20.
//
// 有符号距离场接口。value>0 在障碍/地面外侧。
// 平面实现见 PlanarSignedDistanceField；网格地图实现在感知层其它包。
// CollisionAvoidanceCost 用 value 和 derivative（∇sdf）。
//

#pragma once

#include "ocs2_switched_model_interface/core/SwitchedModel.h"

namespace switched_model
{
    /**
     * SDF：查询世界系点的有符号距离及其梯度。
     *
     * This abstract class defines the interface for a signed distance field.
     */
    class SignedDistanceField
    {
    public:
        SignedDistanceField() = default;
        virtual ~SignedDistanceField() = default;
        SignedDistanceField(const SignedDistanceField&) = delete;
        SignedDistanceField& operator=(const SignedDistanceField&) = delete;

        virtual SignedDistanceField* clone() const = 0;
        /** 有符号距离。平面上方 / 障碍外侧为正。 */
        virtual scalar_t value(const vector3_t& position) const = 0;
        /** ∇sdf，指向距离增大的方向。 */
        virtual Eigen::Vector3d derivative(const vector3_t& position) const = 0;
        virtual std::pair<scalar_t, vector3_t> valueAndDerivative(const vector3_t& position) const = 0;
    };
} // namespace switched_model
