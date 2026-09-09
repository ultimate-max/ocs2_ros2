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

// CppADCodeGen 末端运动学：录制 Pinocchio 计算图，并由生成模型提供函数值/Jacobian。
#include <memory>
#include <pinocchio/fwd.hpp>  // forward declarations must be included first.

#include <ocs2_pinocchio_interface/PinocchioEndEffectorKinematicsCppAd.h>
#include <ocs2_robotic_tools/common/RotationTransforms.h>

#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/kinematics.hpp>

namespace
{
    void defaultUpdatePinocchioInterface(const ocs2::ad_vector_t&, ocs2::PinocchioInterfaceTpl<ocs2::ad_scalar_t>&)
    {
        // 默认模型不含随状态变化的额外参数；复杂系统可注入回调更新模型数据。
    }
} // unnamed namespace

namespace ocs2
{
    PinocchioEndEffectorKinematicsCppAd::PinocchioEndEffectorKinematicsCppAd(
        const PinocchioInterface& pinocchioInterface,
        const PinocchioStateInputMapping<ad_scalar_t>& mapping,
        std::vector<std::string> endEffectorIds, size_t stateDim,
        size_t inputDim, const std::string& modelName,
        const std::string& modelFolder, bool recompileLibraries,
        bool verbose)

        : PinocchioEndEffectorKinematicsCppAd(pinocchioInterface, mapping, std::move(endEffectorIds), stateDim,
                                              inputDim,
                                              &defaultUpdatePinocchioInterface, modelName, modelFolder,
                                              recompileLibraries, verbose)
    {
        /*
         * 这是构造/录制阶段，不是每个控制周期执行的求解。CppAdInterface 会记录下面
         * lambda 的算术运算，再生成可快速求值和求 Jacobian 的动态库。
         * stateDim/inputDim 必须与调用端的 OCS2 state/input 维度完全一致。
         */
    }

    PinocchioEndEffectorKinematicsCppAd::PinocchioEndEffectorKinematicsCppAd(
        const PinocchioInterface& pinocchioInterface, const PinocchioStateInputMapping<ad_scalar_t>& mapping,
        std::vector<std::string> endEffectorIds, size_t stateDim, size_t inputDim,
        const update_pinocchio_interface_callback& updateCallback,
        const std::string& modelName, const std::string& modelFolder, bool recompileLibraries, bool verbose)
        : endEffectorIds_(std::move(endEffectorIds))
    {
        for (const auto& bodyName : endEffectorIds_)
        {
            endEffectorFrameIds_.push_back(pinocchioInterface.getModel().getBodyId(bodyName));
        }

        // double 模型转为 ad_scalar，并让 mapping 使用同一份 AD PinocchioInterface。
        auto pinocchioInterfaceCppAd = pinocchioInterface.toCppAd();

        // set pinocchioInterface to mapping
        std::unique_ptr<PinocchioStateInputMapping<ad_scalar_t>> mappingPtr(mapping.clone());
        mappingPtr->setPinocchioInterface(pinocchioInterfaceCppAd);

        // 录制 position(x)、velocity([x;u])、orientationError(x, reference quaternion)。
        // x 仅为 state，输出 y 按 [p_ee0(3); p_ee1(3); ...] 连续拼接。
        auto positionFunc = [&, this](const ad_vector_t& x, ad_vector_t& y)
        {
            updateCallback(x, pinocchioInterfaceCppAd);
            y = getPositionCppAd(pinocchioInterfaceCppAd, *mappingPtr, x);
        };
        positionCppAdInterfacePtr_ = std::make_unique<CppAdInterface>(
            positionFunc, stateDim, modelName + "_position", modelFolder);

        // velocity function
        // x 为 [state; input]；head/tail 的切分必须与 stateDim/inputDim 一致。
        auto velocityFunc = [&, this](const ad_vector_t& x, ad_vector_t& y)
        {
            const ad_vector_t state = x.head(stateDim);
            const ad_vector_t input = x.tail(inputDim);
            updateCallback(state, pinocchioInterfaceCppAd);
            y = getVelocityCppAd(pinocchioInterfaceCppAd, *mappingPtr, state, input);
        };
        velocityCppAdInterfacePtr_ = std::make_unique<CppAdInterface>(
            velocityFunc, stateDim + inputDim, modelName + "_velocity", modelFolder);

        // orientation function
        // reference quaternion 放在 params 中，可每次调用变化，但不参与对 state 的求导。
        auto orientationFunc = [&, this](const ad_vector_t& x, const ad_vector_t& params, ad_vector_t& y)
        {
            updateCallback(x, pinocchioInterfaceCppAd);
            y = getOrientationErrorCppAd(pinocchioInterfaceCppAd, *mappingPtr, x, params);
        };
        orientationErrorCppAdInterfacePtr_.reset(
            new CppAdInterface(orientationFunc, stateDim, 4 * endEffectorFrameIds_.size(), modelName + "_orientation",
                               modelFolder));

        // 模型变化时生成共享库；否则优先从 modelFolder 复用代码生成结果。
        if (recompileLibraries)
        {
            positionCppAdInterfacePtr_->createModels(CppAdInterface::ApproximationOrder::First, verbose);
            velocityCppAdInterfacePtr_->createModels(CppAdInterface::ApproximationOrder::First, verbose);
            orientationErrorCppAdInterfacePtr_->createModels(CppAdInterface::ApproximationOrder::First, verbose);
        }
        else
        {
            positionCppAdInterfacePtr_->loadModelsIfAvailable(CppAdInterface::ApproximationOrder::First, verbose);
            velocityCppAdInterfacePtr_->loadModelsIfAvailable(CppAdInterface::ApproximationOrder::First, verbose);
            orientationErrorCppAdInterfacePtr_->loadModelsIfAvailable(CppAdInterface::ApproximationOrder::First,
                                                                      verbose);
        }
    }

    PinocchioEndEffectorKinematicsCppAd::PinocchioEndEffectorKinematicsCppAd(
        const PinocchioEndEffectorKinematicsCppAd& rhs)
        : EndEffectorKinematics(rhs),
          positionCppAdInterfacePtr_(new CppAdInterface(*rhs.positionCppAdInterfacePtr_)),
          velocityCppAdInterfacePtr_(new CppAdInterface(*rhs.velocityCppAdInterfacePtr_)),
          orientationErrorCppAdInterfacePtr_(new CppAdInterface(*rhs.orientationErrorCppAdInterfacePtr_)),
          endEffectorIds_(rhs.endEffectorIds_),
          endEffectorFrameIds_(rhs.endEffectorFrameIds_)
    {
    }

    PinocchioEndEffectorKinematicsCppAd* PinocchioEndEffectorKinematicsCppAd::clone() const
    {
        return new PinocchioEndEffectorKinematicsCppAd(*this);
    }

    const std::vector<std::string>& PinocchioEndEffectorKinematicsCppAd::getIds() const
    {
        return endEffectorIds_;
    }

    ad_vector_t PinocchioEndEffectorKinematicsCppAd::getPositionCppAd(PinocchioInterfaceCppAd& pinocchioInterfaceCppAd,
                                                                      const PinocchioStateInputMapping<ad_scalar_t>&
                                                                      mapping,
                                                                      const ad_vector_t& state)
    {
        // 此函数在“录制 lambda”中执行，因此所有计算必须使用 ad_scalar，不能转回 double。
        const auto& model = pinocchioInterfaceCppAd.getModel();
        auto& data = pinocchioInterfaceCppAd.getData();
        // mapping 把 OCS2 state 展开成 Pinocchio q，随后写入 AD 运算图。
        const ad_vector_t q = mapping.getPinocchioJointPosition(state);

        // forwardKinematics 更新关节树；updateFramePlacements 才将结果写入每个 frame 的 oMf。
        forwardKinematics(model, data, q);
        updateFramePlacements(model, data);

        ad_vector_t positions(3 * endEffectorFrameIds_.size());
        for (int i = 0; i < endEffectorFrameIds_.size(); i++)
        {
            const size_t frameId = endEffectorFrameIds_[i];
            positions.segment<3>(3 * i) = data.oMf[frameId].translation();
        }
        return positions;
    }

    auto PinocchioEndEffectorKinematicsCppAd::getPosition(const vector_t& state) const -> std::vector<vector3_t>
    {
        const vector_t positionValues = positionCppAdInterfacePtr_->getFunctionValue(state);

        std::vector<vector3_t> positions;
        for (int i = 0; i < endEffectorIds_.size(); i++)
        {
            positions.emplace_back(positionValues.segment<3>(3 * i));
        }
        return positions;
    }

    std::vector<VectorFunctionLinearApproximation> PinocchioEndEffectorKinematicsCppAd::getPositionLinearApproximation(
        const vector_t& state) const
    {
        // 运行阶段：直接查询生成函数的值和 Jacobian，不再逐帧调用 Pinocchio。
        const vector_t positionValues = positionCppAdInterfacePtr_->getFunctionValue(state);
        const matrix_t positionJacobian = positionCppAdInterfacePtr_->getJacobian(state);

        std::vector<VectorFunctionLinearApproximation> positions;
        for (int i = 0; i < endEffectorIds_.size(); i++)
        {
            VectorFunctionLinearApproximation pos;
            pos.f = positionValues.segment<3>(3 * i);
            pos.dfdx = positionJacobian.block(3 * i, 0, 3, state.rows());
            positions.emplace_back(std::move(pos));
        }
        return positions;
    }

    ad_vector_t PinocchioEndEffectorKinematicsCppAd::getVelocityCppAd(PinocchioInterfaceCppAd& pinocchioInterfaceCppAd,
                                                                      const PinocchioStateInputMapping<ad_scalar_t>&
                                                                      mapping,
                                                                      const ad_vector_t& state,
                                                                      const ad_vector_t& input)
    {
        // 速度需要 q 和 v；v 的来源可能同时依赖 OCS2 state 与 input，具体由 mapping 决定。
        const pinocchio::ReferenceFrame rf = pinocchio::ReferenceFrame::LOCAL_WORLD_ALIGNED;
        const auto& model = pinocchioInterfaceCppAd.getModel();
        auto& data = pinocchioInterfaceCppAd.getData();
        const ad_vector_t q = mapping.getPinocchioJointPosition(state);
        const ad_vector_t v = mapping.getPinocchioJointVelocity(state, input);

        forwardKinematics(model, data, q, v);

        ad_vector_t velocities(3 * endEffectorFrameIds_.size());
        for (int i = 0; i < endEffectorFrameIds_.size(); i++)
        {
            const size_t frameId = endEffectorFrameIds_[i];
            velocities.segment<3>(3 * i) = getFrameVelocity(model, data, frameId, rf).linear();
        }
        return velocities;
    }

    auto PinocchioEndEffectorKinematicsCppAd::getVelocity(const vector_t& state,
                                                          const vector_t& input) const -> std::vector<vector3_t>
    {
        // 速度函数的独立变量为拼接向量 [state; input]。
        vector_t stateInput(state.rows() + input.rows());
        stateInput << state, input;
        const vector_t velocityValues = velocityCppAdInterfacePtr_->getFunctionValue(stateInput);

        std::vector<vector3_t> velocities;
        for (int i = 0; i < endEffectorIds_.size(); i++)
        {
            velocities.emplace_back(velocityValues.segment<3>(3 * i));
        }
        return velocities;
    }

    std::vector<VectorFunctionLinearApproximation> PinocchioEndEffectorKinematicsCppAd::getVelocityLinearApproximation(
        const vector_t& state, const vector_t& input) const
    {
        // 总 Jacobian 列按 [state columns | input columns] 排列，下面拆回 dfdx 和 dfdu。
        vector_t stateInput(state.rows() + input.rows());
        stateInput << state, input;
        const vector_t velocityValues = velocityCppAdInterfacePtr_->getFunctionValue(stateInput);
        const matrix_t velocityJacobian = velocityCppAdInterfacePtr_->getJacobian(stateInput);

        std::vector<VectorFunctionLinearApproximation> velocities;
        for (int i = 0; i < endEffectorIds_.size(); i++)
        {
            VectorFunctionLinearApproximation vel;
            vel.f = velocityValues.segment<3>(3 * i);
            vel.dfdx = velocityJacobian.block(3 * i, 0, 3, state.rows());
            vel.dfdu = velocityJacobian.block(3 * i, state.rows(), 3, input.rows());
            velocities.emplace_back(std::move(vel));
        }
        return velocities;
    }

    auto PinocchioEndEffectorKinematicsCppAd::getOrientationError(const vector_t& state,
                                                                  const std::vector<quaternion_t>&
                                                                  referenceOrientations) const
        -> std::vector<vector3_t>
    {
        // 参考姿态是函数参数而非自变量，对 state 求导时视其为常量。
        vector_t params(4 * endEffectorIds_.size());
        for (int i = 0; i < endEffectorIds_.size(); i++)
        {
            params.segment<4>(4 * i) = referenceOrientations[i].coeffs();
        }

        const vector_t errorValues = orientationErrorCppAdInterfacePtr_->getFunctionValue(state, params);

        std::vector<vector3_t> errors;
        for (int i = 0; i < endEffectorIds_.size(); i++)
        {
            errors.emplace_back(errorValues.segment<3>(3 * i));
        }
        return errors;
    }

    std::vector<VectorFunctionLinearApproximation>
    PinocchioEndEffectorKinematicsCppAd::getOrientationErrorLinearApproximation(
        const vector_t& state, const std::vector<quaternion_t>& referenceOrientations) const
    {
        vector_t params(4 * endEffectorIds_.size());
        for (int i = 0; i < endEffectorIds_.size(); i++)
        {
            params.segment<4>(4 * i) = referenceOrientations[i].coeffs();
        }

        const vector_t errorValues = orientationErrorCppAdInterfacePtr_->getFunctionValue(state, params);
        const matrix_t errorJacobian = orientationErrorCppAdInterfacePtr_->getJacobian(state, params);

        std::vector<VectorFunctionLinearApproximation> errors;
        for (int i = 0; i < endEffectorIds_.size(); i++)
        {
            VectorFunctionLinearApproximation err;
            err.f = errorValues.segment<3>(3 * i);
            err.dfdx = errorJacobian.block(3 * i, 0, 3, state.rows());
            errors.emplace_back(std::move(err));
        }
        return errors;
    }

    ad_vector_t PinocchioEndEffectorKinematicsCppAd::getOrientationErrorCppAd(
        PinocchioInterfaceCppAd& pinocchioInterfaceCppAd,
        const PinocchioStateInputMapping<ad_scalar_t>& mapping,
        const ad_vector_t& state, const ad_vector_t& params)
    {
        using ad_quaternion_t = Eigen::Quaternion<ad_scalar_t>;

        const auto& model = pinocchioInterfaceCppAd.getModel();
        auto& data = pinocchioInterfaceCppAd.getData();
        const ad_vector_t q = mapping.getPinocchioJointPosition(state);

        forwardKinematics(model, data, q);
        updateFramePlacements(model, data);

        ad_vector_t errors(3 * endEffectorFrameIds_.size());
        for (int i = 0; i < endEffectorFrameIds_.size(); i++)
        {
            const size_t frameId = endEffectorFrameIds_[i];
            const ad_quaternion_t eeOrientation = matrixToQuaternion(data.oMf[frameId].rotation());
            ad_quaternion_t eeReferenceOrientation;
            eeReferenceOrientation.coeffs() = params.segment<4>(4 * i);
            // 每个末端输出三维最小旋转误差，按 [ee0; ee1; ...] 拼接。
            errors.segment<3>(3 * i) = quaternionDistance(eeOrientation, eeReferenceOrientation);
        }
        return errors;
    }
} // namespace ocs2
