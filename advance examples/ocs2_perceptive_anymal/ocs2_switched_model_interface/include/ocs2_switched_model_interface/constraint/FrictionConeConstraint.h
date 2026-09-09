//
// 摩擦锥不等式的数学核（地形系）。
//
// 支撑腿的接触力必须落在摩擦锥内，否则足端会打滑。本文件不定义 OCS2 约束类，
// 只给出 h(F) >= 0 及其一阶/二阶导数。感知 MPC 里通常由 FrictionConeCost
// 把这条不等式做成松弛屏障代价（软约束），而不是硬约束。
//
// 力必须先变到地形系：z 轴 = 地形法向，x/y 在切平面内。
// MPC 的 input 接触力在机体系，旋转链是
//   F_terrain = t_R_w * w_R_b * F_body
//
// 不等式（h >= 0 才在锥内）：
//   μ * (Fz + gripperForce) - sqrt(Fx² + Fy² + regularization) >= 0
//
// gripperForce 把锥顶点沿法向往下移，允许很小的法向力仍产生切向力，
// 甚至“往上拉”一只脚（夹持器）。四足默认 gripperForce = 0。
// regularization > 0 避免 F=0 时梯度炸掉，并在锥底留出抛物线安全余量：
//   Fx=Fy=0 时，零交叉在 Fz = sqrt(reg)/μ，而不是 Fz=0。
// hessianDiagonalShift 把 Hessian 往负定方向再推一点，二次模型严格凸。
//

#pragma once

#include <ocs2_core/constraint/StateInputConstraint.h>

#include <ocs2_switched_model_interface/core/SwitchedModel.h>
#include <ocs2_switched_model_interface/logic/SwitchedModelModeScheduleManager.h>

namespace switched_model {

/**
 * Implements the constraint h(t,x,u) >= 0
 *
 * frictionCoefficient * (Fz + gripperForce) - sqrt(Fx * Fx + Fy * Fy + regularization) >= 0
 *
 * The gripper force shifts the origin of the friction cone down in z-direction by the amount of gripping force available. This makes it
 * possible to produce tangential forces without applying a regular normal force on that foot, or to "pull" on the foot with magnitude up to
 * the gripping force.
 *
 * The regularization prevents the constraint gradient / hessian to go to infinity when Fx = Fz = 0. It also creates a parabolic safety
 * margin to the friction cone. For example: when Fx = Fy = 0 the constraint zero-crossing will be at Fz = 1/frictionCoefficient *
 * sqrt(regularization) instead of Fz = 0
 *
 */
namespace friction_cone {

/**
 * 摩擦锥参数。默认 μ=0.7、regularization=25、gripper=0。
 *
 * frictionCoefficient: The coefficient of friction.
 * regularization: A positive number to regulize the friction constraint. refer to the FrictionConeConstraint documentation.
 * gripperForce: Gripper force in normal direction.
 * hessianDiagonalShift: The Hessian shift to assure a strictly-convex quadratic constraint approximation.
 */
struct Config {
  explicit Config(scalar_t frictionCoefficientParam = 0.7, scalar_t regularizationParam = 25.0, scalar_t gripperForceParam = 0.0,
                  scalar_t hessianDiagonalShiftParam = 1e-6)
      : frictionCoefficient(frictionCoefficientParam),
        regularization(regularizationParam),
        gripperForce(gripperForceParam),
        hessianDiagonalShift(hessianDiagonalShiftParam) {
    assert(frictionCoefficient > 0.0);
    assert(regularization > 0.0);
    assert(hessianDiagonalShift >= 0.0);
  }

  scalar_t frictionCoefficient;
  scalar_t regularization;
  scalar_t gripperForce;
  scalar_t hessianDiagonalShift;
};

/**
 * 在地形系里算摩擦锥残差 h。h>=0 表示力在锥内（含正则化余量）。
 *
 * Computes the friction cone constraint
 *
 * @param config : friction cone configuration
 * @param forcesInTerrainFrame : forces defined in the terrain frame. The z component is aligned with the normal direction.
 * @return scalar constraint value h(t,x,u) >= 0
 */
scalar_t frictionConeConstraint(const Config& config, const vector3_t& forcesInTerrainFrame);

/**
 * 对地形系力 F 的 0/1/2 阶导数。Hessian 已含 hessianDiagonalShift。
 *
 * Zero, first, and second order derivative of the friction cone constraint w.r.t forces in the terrain
 */
struct ConeLocalDerivatives {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  /// constraint value
  scalar_t coneConstraint;

  /// first derivative w.r.t force in the terrain frame
  vector3_t dCone_dF;

  /// second derivative w.r.t force in the terrain frame
  matrix3_t d2Cone_dF2;
};

/**
 * 地形系摩擦锥对 F_terrain 的导数。
 *
 * Compute the derivatives of the friction cone constraint w.r.t. the local forces
 *
 * @param config : friction cone configuration
 * @param forcesInTerrainFrame : forces defined in the terrain frame. The z component is aligned with the normal direction.
 * @return zero, first, and second derivative of the friction cone.
 */
ConeLocalDerivatives frictionConeLocalDerivatives(const Config& config, const vector3_t& forcesInTerrainFrame);

/**
 * 链式求导之后：对机体系力 F_body 和机身 EulerXYZ 的导数。
 * 姿态只影响旋转 w_R_b，所以 dCone_deuler 只填状态前 3 维。
 *
 * Zero, first, and second order derivative of the friction cone constraint w.r.t forces in the body frame
 */
struct ConeDerivatives {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  /// constraint value
  scalar_t coneConstraint;

  /// first derivative w.r.t body orientation (EulerXYZ)
  vector3_t dCone_deuler;

  /// first derivative w.r.t forces in body frame
  vector3_t dCone_du;

  /// second derivative w.r.t body orientation (EulerXYZ)
  matrix3_t d2Cone_deuler2;

  /// second derivative w.r.t forces in body frame
  matrix3_t d2Cone_du2;

  /// second derivative coupling terms {forces in body frame} x {body orientation (EulerXYZ)}
  matrix3_t d2Cone_dudeuler;
};

/**
 * 把地形系局部导数链到 (eulerXYZ, F_body)。
 * 实现上先算 dF_terrain/deuler、dF_terrain/dF_body，再左乘 dCone/dF。
 *
 * Computes the derivatives of the friction cone constraint w.r.t. forces in body frame and the body orientation (eulerXYZ).
 *
 * @param config : friction cone configuration
 * @param forcesInTerrainFrame : forces defined in the terrain frame. The z component is aligned with the normal direction.
 * @param t_R_w : rotation matrix world to terrain
 * @param w_R_b : rotation matrix body to world
 * @param eulerXYZ : current body orientation
 * @param forcesInBodyFrame : forces in body frame
 * @return zero, first, and second derivative of the friction cone.
 */
ConeDerivatives frictionConeDerivatives(const Config& config, const vector3_t& forcesInTerrainFrame, const matrix3_t& t_R_w,
                                        const matrix3_t& w_R_b, const vector3_t& eulerXYZ, const vector3_t& forcesInBodyFrame);

}  // namespace friction_cone

}  // namespace switched_model
