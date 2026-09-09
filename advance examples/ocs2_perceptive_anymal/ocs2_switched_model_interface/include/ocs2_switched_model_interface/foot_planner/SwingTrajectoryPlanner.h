//
// Created by rgrandia on 13.03.20.
//
// 按步态给每条腿生成摆动/支撑相位（笛卡尔足端轨迹）。
//
// 入口是 updateSwingMotions()，参考管理器每个 MPC 周期调用一次：
//   1. 把 TargetTrajectories 重采样到地平线内
//   2. 从 ModeSchedule 抽出每腿接触时段
//   3. 启发式落足（Raibert/倒立摆：Δp = √(h/g) * (v - v_des)）
//   4. 在启发式点向 TerrainModel 要凸落足域，并用运动学惩罚选点
//   5. 生成 StancePhase / SwingPhase（或从参考抽出 ExternalSwingPhase）
//   6. 可选：用解析 IK 把足端笛卡尔参考写回关节参考
//
// 查询用 getFootPhase(leg, t)。FootNormalConstraint / FootPlacementCost
// 读的就是这些相位给出的位置、速度、法向和切向多边形。
//

#pragma once

#include <ocs2_core/Types.h>
#include <ocs2_core/reference/TargetTrajectories.h>

#include "ocs2_switched_model_interface/core/InverseKinematicsModelBase.h"
#include "ocs2_switched_model_interface/core/KinematicsModelBase.h"
#include "ocs2_switched_model_interface/core/SwitchedModel.h"
#include "ocs2_switched_model_interface/foot_planner/FootPhase.h"
#include "ocs2_switched_model_interface/logic/SingleLegLogic.h"
#include "ocs2_switched_model_interface/terrain/ConvexTerrain.h"
#include "ocs2_switched_model_interface/terrain/TerrainModel.h"
#include "ocs2_switched_model_interface/terrain/TerrainPlane.h"

namespace switched_model {
    /** 摆动规划参数。短于 swingTimeScale 的摆动会按比例压低高度和速度。 */
    struct SwingTrajectoryPlannerSettings {
        scalar_t liftOffVelocity = 0.0;    ///< 离地法向速度 [m/s]
        scalar_t touchDownVelocity = 0.0;  ///< 着地法向速度 [m/s]
        scalar_t swingHeight = 0.1;        ///< 中间点相对摆动线的抬腿高度 [m]

        scalar_t errorGain = 0.0;
        // proportional gain for returning to the planned swing trajectory. 10-90%-rise_time ~= 2.2 / errorGain
        // alternatively can be measured as (velocity feedback) / (tracking error) ([m/s] / [m])
        scalar_t swingTimeScale = 0.15;
        // swing phases shorter than this time will be scaled down in height and velocity
        scalar_t sdfMidswingMargin = 0.0; // desired sdf based clearance in the middle of the swing phase [m]
        scalar_t terrainMargin = 0.0; // shrinkage of the convex terrain constrains in [m]

        scalar_t previousFootholdFactor = 0.0; // factor in [0, 1] with which to take previous foothold into account.
        scalar_t previousFootholdDeadzone = 0.0;
        // previous foothold is taken if the new reference is within this threshold. [m]
        scalar_t previousFootholdTimeDeadzone = 0.0;
        // previous foothold is taken if the contact phase is starting withing this time. [s]
        scalar_t invertedPendulumHeight = 0.5; // height used for the inverted pendulum foothold adjustment

        scalar_t nominalLegExtension = 0.55;
        // Leg extension beyond this length [m] will be penalized in terrain selection
        scalar_t legOverExtensionPenalty = 5.0; // Weight of the leg overextension penalty

        scalar_t referenceExtensionAfterHorizon = 1.0;
        // base and foot references generated for this amount of seconds after the horizon ends.
        scalar_t maximumReferenceSampleTime = 0.05;
        // if the reference trajectory has samples with longer intervals, it will be subsampled.

        bool swingTrajectoryFromReference = false; // Flag to take the swing trajectory from the reference trajectory
    };

    SwingTrajectoryPlannerSettings loadSwingTrajectorySettings(const std::string &filename, bool verbose = true);

    using inverse_kinematics_function_t = std::function<vector3_t(int, const vector3_t &)>;

    class SwingTrajectoryPlanner {
    public:
        /**
         * @param inverseKinematicsModelPtr 可空。非空且未从参考抽摆动时，会用 IK 改写关节参考。
         */
        SwingTrajectoryPlanner(SwingTrajectoryPlannerSettings settings,
                               const KinematicsModelBase<scalar_t> &kinematicsModel,
                               const InverseKinematicsModelBase *inverseKinematicsModelPtr);

        /** 接管地形模型所有权。之后 updateSwingMotions 才能跑。 */
        void updateTerrain(std::unique_ptr<TerrainModel> terrainModel);

        /** 当前地形的 SDF，可能为 nullptr。 */
        const SignedDistanceField *getSignedDistanceField() const;

        /**
         * 根据当前状态、参考轨迹和步态，重算四条腿的 FootPhase。
         * @param initTime / finalTime MPC 地平线
         */
        void updateSwingMotions(scalar_t initTime, scalar_t finalTime, const comkino_state_t &currentState,
                                const ocs2::TargetTrajectories &targetTrajectories,
                                const ocs2::ModeSchedule &modeSchedule);

        /** 查 t 时刻该腿处于哪段相位（支撑或摆动）。 */
        const FootPhase &getFootPhase(size_t leg, scalar_t time) const;

        /** 改过关节参考之后的 TargetTrajectories，给 precomputation / 可视化。 */
        const ocs2::TargetTrajectories &getTargetTrajectories() const { return targetTrajectories_; }

        /** 该腿各支撑相的凸落足域（可视化）。 */
        std::vector<ConvexTerrain> getNominalFootholds(size_t leg) const { return nominalFootholdsPerLeg_[leg]; }

        /** 倒立摆启发式落足点（可视化）。 */
        std::vector<vector3_t> getHeuristicFootholds(size_t leg) const { return heuristicFootholdsPerLeg_[leg]; }

        const SwingTrajectoryPlannerSettings &settings() const { return settings_; }

    private:
        void updateLastContact(int leg, scalar_t expectedLiftOff, const vector3_t &currentFootPosition,
                               const TerrainModel &terrainModel);

        std::pair<std::vector<scalar_t>, std::vector<std::unique_ptr<FootPhase> > > generateSwingTrajectories(
            int leg, const std::vector<ContactTiming> &contactTimings, scalar_t finalTime) const;

        std::pair<std::vector<scalar_t>, std::vector<std::unique_ptr<FootPhase> > >
        extractSwingTrajectoriesFromReference(
            int leg, const std::vector<ContactTiming> &contactTimings, scalar_t finalTime) const;

        std::vector<vector3_t> selectHeuristicFootholds(int leg, const std::vector<ContactTiming> &contactTimings,
                                                        const ocs2::TargetTrajectories &targetTrajectories,
                                                        scalar_t initTime,
                                                        const comkino_state_t &currentState, scalar_t finalTime) const;

        std::vector<ConvexTerrain> selectNominalFootholdTerrain(
            int leg, const std::vector<ContactTiming> &contactTimings,
            const std::vector<vector3_t> &heuristicFootholds,
            const ocs2::TargetTrajectories &targetTrajectories, scalar_t initTime,
            const comkino_state_t &currentState, scalar_t finalTime,
            const TerrainModel &terrainModel) const;

        void applySwingMotionScaling(SwingPhase::SwingEvent &liftOff, SwingPhase::SwingEvent &touchDown,
                                     SwingPhase::SwingProfile &swingProfile) const;

        void subsampleReferenceTrajectory(const ocs2::TargetTrajectories &targetTrajectories, scalar_t initTime,
                                          scalar_t finalTime);

        /** 用解析 IK 把笛卡尔足端参考写回状态里的关节角和 input 里的关节速度。 */
        void adaptJointReferencesWithInverseKinematics(scalar_t finalTime);

        std::unique_ptr<ExternalSwingPhase> extractExternalSwingPhase(int leg, scalar_t liftOffTime,
                                                                      scalar_t touchDownTime) const;

        SwingPhase::SwingProfile getDefaultSwingProfile() const;

        scalar_t getContactEndTime(const ContactTiming &contactPhase, scalar_t finalTime) const;

        const FootPhase *getFootPhaseIfInContact(size_t leg, scalar_t time) const;

        vector3_t filterFoothold(const vector3_t &newFoothold, const vector3_t &previousFoothold) const;

        SwingTrajectoryPlannerSettings settings_;
        std::unique_ptr<KinematicsModelBase<scalar_t> > kinematicsModel_;
        std::unique_ptr<InverseKinematicsModelBase> inverseKinematicsModelPtr_;

        feet_array_t<std::pair<scalar_t, TerrainPlane> > lastContacts_;  ///< 上次着地点：离地时刻 + 局部平面
        feet_array_t<std::vector<std::unique_ptr<FootPhase> > > feetNormalTrajectories_;
        feet_array_t<std::vector<scalar_t> > feetNormalTrajectoriesEvents_;  ///< 与相位序列对齐的切换时刻

        feet_array_t<std::vector<ConvexTerrain> > nominalFootholdsPerLeg_;
        feet_array_t<std::vector<vector3_t> > heuristicFootholdsPerLeg_;
        std::unique_ptr<TerrainModel> terrainModel_;

        ocs2::TargetTrajectories targetTrajectories_;
    };
} // namespace switched_model
