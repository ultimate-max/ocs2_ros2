//
// AnalyticalInverseKinematics.h
//
// 单腿解析 IK：机体系足端位置 → [HAA, HFE, KFE]。
// 超出工作空间会先径向裁剪。前后腿关节零位符号不同。
//

#pragma once

#include "ocs2_switched_model_interface/analytical_inverse_kinematics/LegInverseKinematicParameters.h"

namespace switched_model {
namespace analytical_inverse_kinematics {

/**
 * 单腿解析逆解：机体系足端位置 → [HAA, HFE, KFE]。
 *
 * 先把目标相对 HAA 中心的向量裁到可达工作空间（球形 + YZ 平面约束），
 * 再解两个平面三角形。
 *
 * limb：0=LF, 1=RF, 2=LH, 3=RH。后腿（limb > 1）HFE 符号相反，
 * 前腿 KFE 再取一次负号，以匹配 ANYmal 关节零位。
 *
 * Computes the inverse kinematics for a single leg given the position in base frame
 * @param legJoints : will be filled with the resulting [HAA, HFE, KFE] joint angles
 * @param positionBaseToFootInBaseFrame : position of the foot in base frame to compute the IK for.
 * @param parameters : precomputed inverse kinematics parameters
 * @param limb : limb number in {LF = 0, RF, LH, RH}
 */
void getLimbJointPositionsFromPositionBaseToFootInBaseFrame(Eigen::Vector3d& legJoints,
                                                            const Eigen::Vector3d& positionBaseToFootInBaseFrame,
                                                            const LegInverseKinematicParameters& parameters, size_t limb);

}  // namespace analytical_inverse_kinematics
}  // namespace switched_model
