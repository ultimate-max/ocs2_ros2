/******************************************************************************
Copyright (c) 2020, Farbod Farshidian. All rights reserved.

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

// URDF 的文件/XML/解析树入口，统一构造可缓存 URDF 文本的 PinocchioInterface。
#include <pinocchio/fwd.hpp>
#include <pinocchio/multibody/model.hpp>
#include <pinocchio/parsers/urdf.hpp>
#include <urdf_parser/urdf_parser.h>

#include <fstream>
#include <sstream>

#include "ocs2_pinocchio_interface/urdf.h"

namespace ocs2
{
    namespace
    {
        // Read the entire URDF file into a string so it can be cached inside
        // PinocchioInterface and later replayed into pinocchio::urdf::buildGeom
        // without having to re-serialise the parsed urdf::ModelInterface (which
        // is impossible on urdfdom >= 5.0 since urdf::exportURDF was removed).
        std::string readFileToString(const std::string& path)
        {
            /*
             * Pinocchio 的 buildModel 可以直接接受解析后的 urdfTree；但 OCS2 还要
             * 保存原始 XML，用于之后构建几何模型或重新创建接口。因此这里返回完整
             * 文本，而不是只返回文件流或临时的 URDF 对象。
             */
            std::ifstream file(path);
            if (!file.is_open())
            {
                throw std::invalid_argument("Failed to open URDF file: " + path);
            }
            std::stringstream buffer;
            buffer << file.rdbuf();
            return buffer.str();
        }
    } // namespace

    PinocchioInterface getPinocchioInterfaceFromUrdfFile(const std::string& urdfFile)
    {
        // 文件重载仅负责读取，实际解析逻辑收敛到 XML 重载。
        return getPinocchioInterfaceFromUrdfString(readFileToString(urdfFile));
    }

    PinocchioInterface getPinocchioInterfaceFromUrdfFile(const std::string& urdfFile,
                                                         const PinocchioInterface::JointModel& rootJoint)
    {
        // rootJoint 由调用者决定，例如 JointModelFreeFlyer() 表示悬浮基机器人。
        return getPinocchioInterfaceFromUrdfString(readFileToString(urdfFile), rootJoint);
    }

    PinocchioInterface getPinocchioInterfaceFromUrdfString(const std::string& xmlString)
    {
        // 无 root joint 时构建固定基座模型；解析失败在此转换为明确异常。
        urdf::ModelInterfaceSharedPtr urdfTree = urdf::parseURDF(xmlString);
        if (urdfTree == nullptr)
        {
            throw std::invalid_argument("The XML stream does not contain a valid URDF model.");
        }
        // model 保存拓扑、关节维度、惯量等“常量”；运行时的 q/v/位姿缓存放在 Data 中。
        pinocchio::ModelTpl<scalar_t> model;
        pinocchio::urdf::buildModel(urdfTree, model);
        return PinocchioInterface(model, urdfTree, xmlString);
    }

    PinocchioInterface getPinocchioInterfaceFromUrdfString(const std::string& xmlString,
                                                           const PinocchioInterface::JointModel& rootJoint)
    {
        // 指定 rootJoint（如 free-flyer）时 nq/nv 会额外包含浮基自由度。
        urdf::ModelInterfaceSharedPtr urdfTree = urdf::parseURDF(xmlString);
        if (urdfTree == nullptr)
        {
            throw std::invalid_argument("The XML stream does not contain a valid URDF model.");
        }
        pinocchio::ModelTpl<scalar_t> model;
        pinocchio::urdf::buildModel(urdfTree, rootJoint, model);
        return PinocchioInterface(model, urdfTree, xmlString);
    }

    PinocchioInterface getPinocchioInterfaceFromUrdfModel(const std::shared_ptr<urdf::ModelInterface>& urdfTree)
    {
        // 本重载适用于调用方已经解析过 XML 的情形；由于没有 XML 文本，接口无法缓存它。
        pinocchio::ModelTpl<scalar_t> model;
        pinocchio::urdf::buildModel(urdfTree, model);
        return PinocchioInterface(model, urdfTree);
    }

    PinocchioInterface getPinocchioInterfaceFromUrdfModel(const std::shared_ptr<urdf::ModelInterface>& urdfTree,
                                                          const PinocchioInterface::JointModel& rootJoint)
    {
        pinocchio::ModelTpl<scalar_t> model;
        pinocchio::urdf::buildModel(urdfTree, rootJoint, model);
        return PinocchioInterface(model, urdfTree);
    }
} // namespace ocs2
