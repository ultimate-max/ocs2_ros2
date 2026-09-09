//
// LegInverseKinematicParameters.h
//
// 零位连杆几何 → 解析 IK 用的常数（工作空间半径、三角形边长 a1/a2、KFE 偏角）。
// 四个输入向量都在机体系、关节角全 0。
//

#pragma once

#include <Eigen/Core>

namespace switched_model {
namespace analytical_inverse_kinematics {

/**
 * 一条腿在关节全零时的连杆几何，以及由此推出的解析 IK 常数。
 *
 * 构造时传入的四个向量都在机体系、零位：
 *   base→hip, hip→thigh, thigh→shank, shank→foot
 *
 * 派生量：
 *   a1 / a2     大腿、小腿在 XZ 平面的长度（三角形两边）
 *   min/maxReach 髋中心到足端的球形工作空间半径
 *   KFEOffset   小腿相对纯竖直的固定偏角
 *
 * Contains the relative positions of base, hip, thigh, shank, and foot in the zero configuration.
 * From there it derives constant parameters for the analytical inverse kinematics computation.
 */
class LegInverseKinematicParameters {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  LegInverseKinematicParameters() = default;

  // Construct these parameters with the robot configuration at all 0.0 joint angles
  /** 四个向量都是机体系、关节角全 0 时的相对位置 */
  LegInverseKinematicParameters(const Eigen::Vector3d& positionBaseToHipInBaseFrame, const Eigen::Vector3d& positionHipToThighInBaseFrame,
                                const Eigen::Vector3d& positionThighToShankInBaseFrame,
                                const Eigen::Vector3d& positionShankToFootInBaseFrame);

  // Zero configuration
  Eigen::Vector3d positionBaseToHipInBaseFrame_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d positionHipToThighInBaseFrame_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d positionThighToShankInBaseFrame_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d positionShankToFootInBaseFrame_{Eigen::Vector3d::Zero()};

  // Inverse kinematics parameters (derived from zero configuration)
  Eigen::Vector3d positionBaseToHaaCenterInBaseFrame_{Eigen::Vector3d::Zero()};
  double positionHipToFootYoffset_{0.0};
  double positionHipToFootYoffsetSquared_{0.0};
  double minReach_{0.0};
  double minReach_SP_{0.0};
  double minReachSquared_{0.0};
  double maxReach_SP_{0.0};
  double maxReach_{0.0};
  double maxReachSquared_{0.0};
  double KFEOffset_{0.0};
  double a1_{0.0};
  double a1_squared_{0.0};
  double a2_{0.0};
  double a2_squared_{0.0};

 private:
  /** @brief Initializes all derived parameters. Requires the base parameters to be set. */
  void initialize();
};

}  // namespace analytical_inverse_kinematics
}  // namespace switched_model
