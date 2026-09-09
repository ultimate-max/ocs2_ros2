//
// Created by rgrandia on 24.04.20.
//
// 单腿足端相位：支撑相 vs 摆动相。
//
// FootPhase 是接口。三种实现：
//   StancePhase        着地。位置钉在名义落足点，速度/加速度=0。
//                      提供凸多边形切向不等式，给 FootPlacementCost 用。
//   SwingPhase         在离地平面和着地平面之间插 3D 五次样条。
//                      可选 SDF 间隙曲线；没有着地平面时做“半摆动”（抬起来停在空中）。
//   ExternalSwingPhase 直接从参考轨迹插值足端位置/速度（演示动作回放）。
//
// 位置、速度、法向都在世界/origin 系。
// FootTangentialConstraintMatrix：A p_world + b >= 0，只在支撑相、边界非空时有。
//

#pragma once

#include "ocs2_switched_model_interface/core/SwitchedModel.h"
#include "ocs2_switched_model_interface/foot_planner/SwingSpline3d.h"
#include "ocs2_switched_model_interface/terrain/ConvexTerrain.h"
#include "ocs2_switched_model_interface/terrain/TerrainModel.h"
#include "ocs2_switched_model_interface/terrain/TerrainPlane.h"

namespace switched_model {
    /**
     * 世界系切向半空间：A_p * p_world + b >= 0。每行对应凸多边形的一条边。
     *
     * Linear inequality constraint A_p * p_world + b >=  0
     */
    struct FootTangentialConstraintMatrix {
        Eigen::Matrix<scalar_t, -1, 3> A;
        vector_t b;
    };

    /**
     * 从凸地形边界生成切向约束。margin>0 把多边形向内收缩。
     */
    FootTangentialConstraintMatrix tangentialConstraintsFromConvexTerrain(
        const ConvexTerrain &stanceTerrain, scalar_t margin);

    /**
     * 规划好的足端相位基类：支撑或摆动。
     *
     * Base class for a planned foot phase : Stance or Swing.
     */
    class FootPhase {
    public:
        FootPhase() = default;

        virtual ~FootPhase() = default;

        FootPhase(const FootPhase &) = delete;

        FootPhase &operator=(const FootPhase &) = delete;

        /** Returns the contact flag for this phase. Stance phase: True, Swing phase: false */
        virtual bool contactFlag() const = 0;

        /** 世界系单位法向（摆动中会从离地面插值到着地面）。 */
        virtual vector3_t normalDirectionInWorldFrame(scalar_t time) const = 0;

        /** 名义落足点（摆动腿是即将着地点）。 */
        virtual vector3_t nominalFootholdLocation() const = 0;

        /** 摆动腿为 nullptr。 */
        virtual const ConvexTerrain *nominalFootholdConstraint() const { return nullptr; };

        /** 世界系足端参考位置 / 速度 / 加速度。 */
        virtual vector3_t getPositionInWorld(scalar_t time) const = 0;

        virtual vector3_t getVelocityInWorld(scalar_t time) const = 0;

        virtual vector3_t getAccelerationInWorld(scalar_t time) const = 0;

        /** 切向多边形约束，仅支撑相且边界非空时非空。 */
        virtual const FootTangentialConstraintMatrix *getFootTangentialConstraintInWorldFrame() const {
            return nullptr;
        };

        /** SDF 最小离地间隙；无 SDF 时为 0。 */
        virtual scalar_t getMinimumFootClearance(scalar_t time) const { return 0.0; };
    };

    /**
     * 支撑相：足端钉在凸地形原点，切向约束把落足锁在多边形内。
     *
     * Encodes a planned stance phase on a terrain plane.
     * The normal constraint makes the foot converge to the terrain plane when positionGain > 0.0
     */
    class StancePhase final : public FootPhase {
    public:
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW

        explicit StancePhase(ConvexTerrain stanceTerrain, scalar_t terrainMargin = 0.0);

        ~StancePhase() override = default;

        bool contactFlag() const override { return true; };

        vector3_t normalDirectionInWorldFrame(scalar_t time) const override;

        vector3_t nominalFootholdLocation() const override;

        const ConvexTerrain *nominalFootholdConstraint() const override;

        vector3_t getPositionInWorld(scalar_t time) const override;

        vector3_t getVelocityInWorld(scalar_t time) const override;

        vector3_t getAccelerationInWorld(scalar_t time) const override;

        const FootTangentialConstraintMatrix *getFootTangentialConstraintInWorldFrame() const override;

    private:
        ConvexTerrain stanceTerrain_;
        const vector3_t nominalFootholdLocation_;
        const vector3_t surfaceNormalInWorldFrame_;
        const FootTangentialConstraintMatrix footTangentialConstraint_;
    };

    /**
     * 摆动相：离地事件到着地事件之间的 3D 样条 + 可选 SDF 间隙曲线。
     *
     * Encodes a swing trajectory between two terrain planes.
     * A spline based swing motion is designed in both liftoff and target plane.
     */
    class SwingPhase final : public FootPhase {
    public:
        struct SwingEvent {
            scalar_t time;
            scalar_t velocity;               ///< 法向速度：离地沿竖直，着地沿目标法向
            const TerrainPlane *terrainPlane;
        };

        struct SwingProfile {
            struct Node {
                /// Time progress in the swing phase in [0, 1]
                scalar_t phase = 0.5;
                /// Swing height in normal direction. 沿摆动平面法向的抬腿高度 [m]
                scalar_t swingHeight = 0.1;
                /// Velocity in normal direction
                scalar_t normalVelocity = 0.0;
                /// Swing progress in tangential direction in [0, 1]：0=离地点，1=着地点
                scalar_t tangentialProgress = 0.5;
                /// Tangantial velocity as a factor of the average velocity. The tangential velocity will be: velocityFactor * swingdistance / dt
                scalar_t tangentialVelocityFactor = 1.0;
            };

            /// Height / velocity profile
            std::vector<Node> nodes;
            /// Desired SDF clearance at the middle of the swing phase.
            scalar_t sdfMidswingMargin = 0.0;
            /// Desired SDF clearance at liftoff and touchdown. Slight negative margin allows a bit of ground penetration
            scalar_t sdfStartEndMargin = -0.02;
            /// Limits the amount of additional swing height from terrain adaptation
            scalar_t maxSwingHeightAdaptation = 0.3;
        };

        /**
         * Construct a swing phase:
         *    Creates a 3D swing reference motion
         *    Creates a 1D clearance profile for SDF based obstacle avoidance.
         * @param liftOff : Information about the liftoff event.
         * @param touchDown : Information about the touchdown event.
         * @param SwingProfile : Settings to shape the swing profile
         * @param terrainModel : (optional) Pointer to the terrain model. Terrain model should be kept alive externall as long as the swingphase
         * object exists. Will extract SDF and obstacle information from the terrain.
         */
        SwingPhase(SwingEvent liftOff, SwingEvent touchDown, const SwingProfile &swingProfile,
                   const TerrainModel *terrainModel = nullptr);

        ~SwingPhase() override = default;

        bool contactFlag() const override { return false; };

        vector3_t normalDirectionInWorldFrame(scalar_t time) const override;

        vector3_t nominalFootholdLocation() const override;

        vector3_t getPositionInWorld(scalar_t time) const override;

        vector3_t getVelocityInWorld(scalar_t time) const override;

        vector3_t getAccelerationInWorld(scalar_t time) const override;

        scalar_t getMinimumFootClearance(scalar_t time) const override;

    private:
        void setFullSwing(const SwingProfile &swingProfile, const TerrainModel *terrainModel);

        void setHalveSwing(const SwingProfile &swingProfile, const TerrainModel *terrainModel);

        scalar_t getScaling(scalar_t time) const;

        SwingEvent liftOff_;
        SwingEvent touchDown_;

        std::unique_ptr<SwingSpline3d> motion_;
        std::unique_ptr<QuinticSwing> terrainClearanceMotion_;
    };

    /**
     * 从参考轨迹线性插值出来的摆动，不做地形适配。
     *
     * Encodes a swing trajectory derived directly from the reference motion
     */
    class ExternalSwingPhase final : public FootPhase {
    public:
        ExternalSwingPhase(std::vector<scalar_t> timeTrajectory, std::vector<vector3_t> positionTrajectory,
                           std::vector<vector3_t> velocityTrajectory);

        ~ExternalSwingPhase() override = default;

        bool contactFlag() const override { return false; };
        vector3_t normalDirectionInWorldFrame(scalar_t time) const override { return {0.0, 0.0, 1.0}; }
        vector3_t nominalFootholdLocation() const override { return positionTrajectory_.back(); }

        vector3_t getPositionInWorld(scalar_t time) const override;

        vector3_t getVelocityInWorld(scalar_t time) const override;

        vector3_t getAccelerationInWorld(scalar_t time) const override { return vector3_t::Zero(); }
        scalar_t getMinimumFootClearance(scalar_t time) const override { return 0.0; }

    private:
        std::vector<scalar_t> timeTrajectory_;
        std::vector<vector3_t> positionTrajectory_;
        std::vector<vector3_t> velocityTrajectory_;
    };
} // namespace switched_model
