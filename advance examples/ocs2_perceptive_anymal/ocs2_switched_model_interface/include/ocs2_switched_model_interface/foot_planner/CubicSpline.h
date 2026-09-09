/*
 * CubicSpline.h
 *
 *  Created on: Apr 30, 2017
 *      Author: farbod
 *
 * 一维 Hermite 三次样条：给定两端 (t, p, v)，中间 C1。
 * 时间归一化到 τ=(t-t0)/dt。也提供对起点/终点时刻的导数（给 CPG 用）。
 */

#pragma once

#include "ocs2_switched_model_interface/core/SwitchedModel.h"

namespace switched_model {
    /** 两端位置+速度已知的三次多项式。 */
    class CubicSpline {
    public:
        struct Node {
            scalar_t time;
            scalar_t position;
            scalar_t velocity;
        };

        CubicSpline(Node start, Node end);

        scalar_t position(scalar_t time) const;

        scalar_t velocity(scalar_t time) const;

        scalar_t acceleration(scalar_t time) const;

        /** 把起点时刻当自变量时，当前位置对 t0 的导数。 */
        scalar_t startTimeDerivative(scalar_t t) const;

        scalar_t finalTimeDerivative(scalar_t t) const;

    private:
        scalar_t normalizedTime(scalar_t t) const;

        scalar_t t0_;
        scalar_t t1_;
        scalar_t dt_;

        scalar_t c0_;
        scalar_t c1_;
        scalar_t c2_;
        scalar_t c3_;

        scalar_t dc0_; // derivative w.r.t. dt_
        scalar_t dc1_; // derivative w.r.t. dt_
        scalar_t dc2_; // derivative w.r.t. dt_
        scalar_t dc3_; // derivative w.r.t. dt_
    };
} // namespace switched_model
