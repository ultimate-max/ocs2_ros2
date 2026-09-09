//
// Created by rgrandia on 21.01.21.
//
// 一维五次样条，以及用多段五次样条拼出的摆动高度曲线 QuinticSwing。
//
// QuinticSpline：y = c5 τ^5 + ... + c0，τ=(t-t0)/dt。
// QuinticSwing：至少 2 段（至少 3 个节点）。边界条件：
//   起点/终点：位置、速度给定，加速度=0
//   中间点：位置、速度给定且连续，加速度和 jerk 连续
// 系数用稀疏线性系统一次解出。
//

#pragma once

#include "ocs2_switched_model_interface/core/SwitchedModel.h"

namespace switched_model {
    /** 一维摆动节点：时刻、位置、速度。 */
    struct SwingNode {
        scalar_t time;
        scalar_t position;
        scalar_t velocity;
    };

    /**
     * 单段五次多项式。
     * Implements a quintic polynomial:
     *  y = c_5 * tau^5 + ... + c_1 * tau + c_0,
     *  where tau = (t - t0) / dt
     */
    class QuinticSpline {
    public:
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW

        /** Default constructor creates a flat spline, y(t) = 0.0 for t in [-1e30, 1e30]*/
        QuinticSpline() : c_(vector6_t::Zero()), t0_(-1e30), dt_(2e30) {
        }

        /**
         * Constructs a quintic spline. See class description for the definition.
         *
         * @param coefficients : spline coefficients [c_5, ..., c_0]
         * @param t0 : start time of the spline.
         * @param dt : time normalization factor. The normalized time is 1.0 at t = t0 + dt
         */
        QuinticSpline(const vector6_t &coefficients, scalar_t t0, scalar_t dt) : c_(coefficients), t0_(t0), dt_(dt) {
        }

        /** returns y(t) */
        scalar_t position(scalar_t time) const;

        /** returns dy/dt(t) */
        scalar_t velocity(scalar_t time) const;

        /** returns d2y/dt2(t) */
        scalar_t acceleration(scalar_t time) const;

        /** returns d3y/dt3(t) */
        scalar_t jerk(scalar_t time) const;

    private:
        scalar_t normalizedTime(scalar_t t) const;

        /// Coefficients [c_5, ..., c_0] for normalized time
        vector6_t c_;

        /// Start time of the spline
        scalar_t t0_;

        /// Spline time normalization
        scalar_t dt_;
    };

    /**
     * 多段五次摆动：穿过给定节点，端点加速度为 0，中间加速度/jerk 连续。
     *
     * Implements a swing trajectory based on (at least 2) quintic splines
     * The trajectory is made with the following conditions
     *  start:
     *      position = given
     *      velocity = given
     *      acceleration = 0.0
     *  Mid (can be multiple):
     *      position = given & continuous
     *      velocity = given & continuous
     *      acceleration = continuous
     *      jerk = continuous
     *  End:
     *      position = given
     *      velocity = given
     *      acceleration = 0.0
     */
    class QuinticSwing {
    public:
        /**
         * trajectory of constant zero
         */
        QuinticSwing();

        /**
         * Construct a swing trajectory with given boundary conditions
         *
         * @param start : starting time and boundary conditions
         * @param midHeight : desired height at the middle of the trajectory. Assumes zero velocity.
         * @param end : ending time and boundary conditions
         */
        QuinticSwing(const SwingNode &start, scalar_t midHeight, const SwingNode &end);

        /**
         * Construct a swing trajectory with given boundary conditions
         *
         * @param start : starting time and boundary conditions
         * @param mid : waypoint time, position, and velocity. Time must be between start and end.
         * @param end : ending time and boundary conditions
         */
        QuinticSwing(const SwingNode &start, const SwingNode &mid, const SwingNode &end);

        /**
         * Construct a swing trajectory with through the given nodes. At least 3 need to be passed (such that there are at least 2 splines)
         *
         * @param nodes : each node is a waypoint in time, position, and velocity. Vector needs to be sorted in time.
         */
        explicit QuinticSwing(const std::vector<SwingNode> &nodes);

        /** returns z(t) */
        scalar_t position(scalar_t time) const;

        /** returns dz/dt(t) */
        scalar_t velocity(scalar_t time) const;

        /** returns d2z/dt2(t) */
        scalar_t acceleration(scalar_t time) const;

        /** returns d3z/dt3(t) */
        scalar_t jerk(scalar_t time) const;

    private:
        std::vector<scalar_t> nodeTimes;
        std::vector<QuinticSpline> splines;
    };
} // namespace switched_model
