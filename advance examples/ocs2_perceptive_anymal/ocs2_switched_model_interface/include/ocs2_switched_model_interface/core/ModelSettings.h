//
// ModelSettings.h
//
// 从 task.info 的 model_settings 段读出的机器人无关选项。
//
// 几何和惯性不在这里：那些由 ComModelBase / KinematicsModelBase 的具体实现提供。
// 本结构管求解器选择、CppAD 代码生成路径、摩擦锥 / 落脚 / 碰撞 / 关节限位的软约束参数。
//
// mu / delta 是松弛屏障（relaxed barrier）的两个标量：
//   mu    控制惩罚强度
//   delta 控制离约束边界多远开始从对数变成二次
//

#pragma once

#include <string>

#include "ocs2_switched_model_interface/core/SwitchedModel.h"

namespace switched_model {
    /** MPC 求解算法。字符串不区分大小写，合法值 "DDP" / "SQP"。 */
    enum class Algorithm { DDP, SQP };

    std::string toAlgorithmName(Algorithm type);

    Algorithm fromAlgorithmName(std::string name);

    struct ModelSettings {
        Algorithm algorithm_ = Algorithm::SQP;
        bool recompileLibraries_ = true;              ///< true：每次启动重新生成 CppAD 库
        std::string robotName_ = "quadruped";         ///< CppAD 库文件名前缀
        std::string autodiffLibraryFolder_ = "/tmp/ocs2";

        scalar_t phaseTransitionStanceTime_ = 0.4;    ///< 步态切换时插入的短支撑时长 [s]

        // Analytical IK
        bool analyticalInverseKinematics_ = false;    ///< true：用解析 IK 而不是数值 IK

        // Friction Cone
        scalar_t frictionCoefficient_ = 1.0;          ///< 摩擦因数 μ
        scalar_t coneRegularization_ = 25.0;          ///< 锥约束的正则项，避免 Fx=Fy=0 时梯度爆炸
        scalar_t gripperForce_ = 0.0;                 ///< 把摩擦锥原点沿法向下移，允许轻微“拉力”
        scalar_t muFrictionCone_ = 0.1;
        scalar_t deltaFrictionCone_ = 5.0;

        // FootPlacement relaxed barrier parameters
        scalar_t muFootPlacement_ = 0.1; // magnitude scaling
        scalar_t deltaFootPlacement_ = 0.01;
        // [m] distance from constraint boundary where the barrier becomes quadratic.

        // Collision avoidance relaxed barrier parameters
        scalar_t muSdf_ = 2.5;
        scalar_t deltaSdf_ = 0.005;

        // Joint Limits  12 维，顺序与 q_joint 相同：LF-RF-LH-RH × [HAA, HFE, KFE]
        joint_coordinate_t lowerJointLimits_ = joint_coordinate_t::Constant(-1e30);
        joint_coordinate_t upperJointLimits_ = joint_coordinate_t::Constant(1e30);
        joint_coordinate_t jointVelocityLimits = joint_coordinate_t::Constant(1e30);
        joint_coordinate_t jointTorqueLimits = joint_coordinate_t::Constant(1e30);
        scalar_t muJointsPosition_ = 0.1;
        scalar_t deltaJointsPosition_ = 0.1;
        scalar_t muJointsVelocity_ = 0.1;
        scalar_t deltaJointsVelocity_ = 0.1;
        scalar_t muJointsTorque_ = 0.1;
        scalar_t deltaJointsTorque_ = 0.1;
    };

    /** 从 Boost INFO 文件读取 model_settings.*。关节限位是 12 维向量。 */
    ModelSettings loadModelSettings(const std::string &filename, bool verbose = true);
} // end of namespace switched_model
