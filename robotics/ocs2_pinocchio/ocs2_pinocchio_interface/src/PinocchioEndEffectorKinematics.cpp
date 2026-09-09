/******************************************************************************
Copyright (c) 2021, Farbod Farshidian. All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are met:

* Redistributions of source code must retain the above copyright notice, this
  list of conditions and the following disclaimer.

* Redistributions in binary form must reproduce the above copyright notice,
  this list of conditions and the following disclaimer in the documentation
  and/or other materials provided with the distribution.

* Neither the name of the copyright holder nor the names of its
  contributors may be used to endorse or promote products derived from
  this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
******************************************************************************/

// 数值型末端运动学：读取已更新 Pinocchio Data，并把 Pinocchio 导数映射回 OCS2 state/input。
#include <pinocchio/fwd.hpp>

#include <pinocchio/algorithm/frames-derivatives.hpp>
#include <pinocchio/algorithm/frames.hpp>

#include <ocs2_robotic_tools/common/AngularVelocityMapping.h>
#include <ocs2_robotic_tools/common/RotationTransforms.h>
#include <ocs2_robotic_tools/common/SkewSymmetricMatrix.h>

#include <ocs2_pinocchio_interface/PinocchioEndEffectorKinematics.h>

namespace ocs2
{
    PinocchioEndEffectorKinematics::PinocchioEndEffectorKinematics(const PinocchioInterface& pinocchioInterface,
                                                                   const PinocchioStateInputMapping<scalar_t>& mapping,
                                                                   std::vector<std::string> endEffectorIds)
        : pinocchioInterfacePtr_(nullptr), mappingPtr_(mapping.clone()), endEffectorIds_(std::move(endEffectorIds))
    {
        /*
         * mapping 是 OCS2 状态/输入与 Pinocchio(q,v) 的适配器。例如 OCS2 可能使用
         * Euler 角，而 Pinocchio free-flyer 使用四元数。这里 clone 一份 mapping，
         * 使本对象拥有独立生命周期，避免外部 mapping 被销毁。
         */
        // 名称只在构造时解析为 frame id，运行时直接索引 data.oMf。
        for (const auto& bodyName : endEffectorIds_)
        {
            endEffectorFrameIds_.push_back(pinocchioInterface.getModel().getBodyId(bodyName));
        }
    }

    PinocchioEndEffectorKinematics::PinocchioEndEffectorKinematics(const PinocchioEndEffectorKinematics& rhs)
        : EndEffectorKinematics<scalar_t>(rhs),
          pinocchioInterfacePtr_(nullptr),
          mappingPtr_(rhs.mappingPtr_->clone()),
          endEffectorIds_(rhs.endEffectorIds_),
          endEffectorFrameIds_(rhs.endEffectorFrameIds_)
    {
    }

    PinocchioEndEffectorKinematics* PinocchioEndEffectorKinematics::clone() const
    {
        return new PinocchioEndEffectorKinematics(*this);
    }

    const std::vector<std::string>& PinocchioEndEffectorKinematics::getIds() const
    {
        return endEffectorIds_;
    }

    auto PinocchioEndEffectorKinematics::getPosition(const vector_t& state) const -> std::vector<vector3_t>
    {
        // 外部必须先更新 PinocchioInterface；本函数只读取当前 frame placement。
        if (pinocchioInterfacePtr_ == nullptr)
        {
            throw std::runtime_error(
                "[PinocchioEndEffectorKinematics] pinocchioInterfacePtr_ is not set. Use setPinocchioInterface()");
        }

        const pinocchio::Data& data = pinocchioInterfacePtr_->getData();

        std::vector<vector3_t> positions;
        for (const auto& frameId : endEffectorFrameIds_)
        {
            positions.emplace_back(data.oMf[frameId].translation());
        }
        return positions;
    }

    auto PinocchioEndEffectorKinematics::getVelocity(const vector_t& state,
                                                     const vector_t& input) const -> std::vector<vector3_t>
    {
        /*
         * state 与 input 没有在函数体中直接使用：它们已被上游 mapping 转换并用于
         * 更新 pinocchioInterfacePtr_ 内的 Data。本函数的职责只是从该快照读取速度。
         * 这也是为何未先 setPinocchioInterface() 会抛异常。
         */
        if (pinocchioInterfacePtr_ == nullptr)
        {
            throw std::runtime_error(
                "[PinocchioEndEffectorKinematics] pinocchioInterfacePtr_ is not set. Use setPinocchioInterface()");
        }

        const pinocchio::ReferenceFrame rf = pinocchio::ReferenceFrame::LOCAL_WORLD_ALIGNED;
        const pinocchio::Model& model = pinocchioInterfacePtr_->getModel();
        const pinocchio::Data& data = pinocchioInterfacePtr_->getData();

        std::vector<vector3_t> velocities;
        for (const auto& frameId : endEffectorFrameIds_)
        {
            velocities.emplace_back(getFrameVelocity(model, data, frameId, rf).linear());
        }
        return velocities;
    }

    std::vector<VectorFunctionLinearApproximation> PinocchioEndEffectorKinematics::getPositionLinearApproximation(
        const vector_t& state) const
    {
        // 返回 f(x)、dfdx；MPC 线性化约束/代价会使用这两个量，而非再次数值差分。
        if (pinocchioInterfacePtr_ == nullptr)
        {
            throw std::runtime_error(
                "[PinocchioEndEffectorKinematics] pinocchioInterfacePtr_ is not set. Use setPinocchioInterface()");
        }

        const pinocchio::ReferenceFrame rf = pinocchio::ReferenceFrame::LOCAL_WORLD_ALIGNED;
        const pinocchio::Model& model = pinocchioInterfacePtr_->getModel();
        pinocchio::Data data = pinocchioInterfacePtr_->getData();

        std::vector<VectorFunctionLinearApproximation> positions;
        for (const auto& frameId : endEffectorFrameIds_)
        {
            // Pinocchio frame Jacobian 有 6 行：[线速度；角速度]，这里位置只取前 3 行。
            matrix_t J = matrix_t::Zero(6, model.nq);
            getFrameJacobian(model, data, frameId, rf, J);

            VectorFunctionLinearApproximation pos;
            pos.f = data.oMf[frameId].translation();
            // 将 Pinocchio dq 导数映射为 OCS2 state Jacobian；位置不直接依赖 input。
            std::tie(pos.dfdx, std::ignore) = mappingPtr_->getOcs2Jacobian(
                state, J.topRows<3>(), matrix_t::Zero(3, model.nv));
            positions.emplace_back(std::move(pos));
        }
        return positions;
    }

    std::vector<VectorFunctionLinearApproximation> PinocchioEndEffectorKinematics::getVelocityLinearApproximation(
        const vector_t& state,
        const vector_t& input) const
    {
        // 返回 v(x,u) 及其 dfdx/dfdu；导数由 Pinocchio 解析计算，而不是有限差分。
        if (pinocchioInterfacePtr_ == nullptr)
        {
            throw std::runtime_error(
                "[PinocchioEndEffectorKinematics] pinocchioInterfacePtr_ is not set. Use setPinocchioInterface()");
        }

        const pinocchio::ReferenceFrame rf = pinocchio::ReferenceFrame::LOCAL_WORLD_ALIGNED;
        const pinocchio::Model& model = pinocchioInterfacePtr_->getModel();
        pinocchio::Data data = pinocchioInterfacePtr_->getData();

        std::vector<VectorFunctionLinearApproximation> velocities;
        for (const auto& frameId : endEffectorFrameIds_)
        {
            matrix_t v_partial_dq = matrix_t::Zero(6, model.nv);
            matrix_t v_partial_dv = matrix_t::Zero(6, model.nv);
            getFrameVelocityDerivatives(model, data, frameId, rf, v_partial_dq, v_partial_dv);
            const auto frameVel = getFrameVelocity(model, data, frameId, rf);
            // LOCAL_WORLD_ALIGNED 需要补偿参考坐标系转动对速度导数的影响。
            if (rf == pinocchio::ReferenceFrame::LOCAL_WORLD_ALIGNED)
            {
                v_partial_dq.topRows<3>() += skewSymmetricMatrix(vector3_t(frameVel.angular())) * v_partial_dv.topRows<
                    3>();
            }
            VectorFunctionLinearApproximation vel;
            vel.f = frameVel.linear();
            std::tie(vel.dfdx, vel.dfdu) = mappingPtr_->getOcs2Jacobian(state, v_partial_dq.topRows<3>(),
                                                                        v_partial_dv.topRows<3>());
            velocities.emplace_back(std::move(vel));
        }
        return velocities;
    }

    auto PinocchioEndEffectorKinematics::getOrientationError(const vector_t& state,
                                                             const std::vector<quaternion_t>& referenceOrientations)
    const
        -> std::vector<vector3_t>
    {
        if (pinocchioInterfacePtr_ == nullptr)
        {
            throw std::runtime_error(
                "[PinocchioEndEffectorKinematics] pinocchioInterfacePtr_ is not set. Use setPinocchioInterface()");
        }

        const pinocchio::Data& data = pinocchioInterfacePtr_->getData();

        std::vector<vector3_t> errors;
        for (int i = 0; i < endEffectorFrameIds_.size(); i++)
        {
            const size_t frameId = endEffectorFrameIds_[i];
            // quaternionDistance 返回三维最小旋转误差，而非四元数分量之差。
            errors.emplace_back(quaternionDistance(matrixToQuaternion(data.oMf[frameId].rotation()),
                                                   referenceOrientations[i]));
        }
        return errors;
    }

    std::vector<VectorFunctionLinearApproximation>
    PinocchioEndEffectorKinematics::getOrientationErrorLinearApproximation(
        const vector_t& state, const std::vector<quaternion_t>& referenceOrientations) const
    {
        /* quaternionDistance 的 Jacobian 先把四元数扰动映射到 3 维旋转误差，
         * 再乘“角速度 -> 四元数导数”和 frame 的角速度 Jacobian，最终才映射到 OCS2 x。 */
        if (pinocchioInterfacePtr_ == nullptr)
        {
            throw std::runtime_error(
                "[PinocchioEndEffectorKinematics] pinocchioInterfacePtr_ is not set. Use setPinocchioInterface()");
        }

        const pinocchio::ReferenceFrame rf = pinocchio::ReferenceFrame::LOCAL_WORLD_ALIGNED;
        const pinocchio::Model& model = pinocchioInterfacePtr_->getModel();
        pinocchio::Data data = pinocchioInterfacePtr_->getData();

        std::vector<VectorFunctionLinearApproximation> errors;
        for (int i = 0; i < endEffectorFrameIds_.size(); i++)
        {
            VectorFunctionLinearApproximation err;
            const size_t frameId = endEffectorFrameIds_[i];
            const quaternion_t q = matrixToQuaternion(data.oMf[frameId].rotation());
            err.f = quaternionDistance(q, referenceOrientations[i]);
            matrix_t J = matrix_t::Zero(6, model.nq);
            getFrameJacobian(model, data, frameId, rf, J);
            const matrix_t Jqdist =
            (quaternionDistanceJacobian(q, referenceOrientations[i]) *
                angularVelocityToQuaternionTimeDerivative(q)) * J.bottomRows<3>();
            std::tie(err.dfdx, std::ignore) = mappingPtr_->getOcs2Jacobian(state, Jqdist, matrix_t::Zero(3, model.nv));
            errors.emplace_back(std::move(err));
        }
        return errors;
    }
} // namespace ocs2
