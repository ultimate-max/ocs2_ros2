/*
 * 把 Boost INFO 的 frame declaration 读成运行时结构。
 *
 * 字段名写死：root / left_front / right_front / left_hind / right_hind / collisions。
 * 腿下标 0..3 就是 OCS2 足序，改顺序等于把 LF 和 RF 的关节装反。
 *
 * collisions.collisionSpheres 是 (link 名, 半径) 对；collisionOffsets 是 N×3 矩阵，
 * 第 i 行对应第 i 个球在该 link 下的偏移。
 */

#include "ocs2_anymal_models/FrameDeclaration.h"

#include <ocs2_core/misc/LoadData.h>
#include <ocs2_core/misc/LoadStdVectorOfPair.h>

namespace anymal {

std::vector<std::string> getJointNames(const FrameDeclaration& frameDeclaration) {
  // legs 的循环顺序就是固定 OCS2 足序，不能改为 URDF 遍历顺序。
  std::vector<std::string> jointNames;
  for (const auto& leg : frameDeclaration.legs) {
    jointNames.insert(jointNames.end(), leg.joints.begin(), leg.joints.end());
  }
  return jointNames;
}

LimbFrames limbFramesFromFile(const std::string& file, const std::string& field) {
  // field 对应单腿字段，包含 root、tip 与从髋到膝的关节名称。
  LimbFrames frames;
  ocs2::loadData::loadCppDataType(file, field + ".root", frames.root);
  ocs2::loadData::loadCppDataType(file, field + ".tip", frames.tip);
  ocs2::loadData::loadStdVector(file, field + ".joints", frames.joints, false);
  return frames;
}

FrameDeclaration frameDeclarationFromFile(const std::string& file) {
  FrameDeclaration decl;
  ocs2::loadData::loadCppDataType(file, "root", decl.root);
  // 下标必须是 OCS2 足序：0=LF, 1=RF, 2=LH, 3=RH。
  decl.legs[0] = limbFramesFromFile(file, "left_front");
  decl.legs[1] = limbFramesFromFile(file, "right_front");
  decl.legs[2] = limbFramesFromFile(file, "left_hind");
  decl.legs[3] = limbFramesFromFile(file, "right_hind");

  std::vector<std::pair<std::string, ocs2::scalar_t>> collisionSpheres;
  ocs2::loadData::loadStdVectorOfPair(file, "collisions.collisionSpheres", collisionSpheres, false);

  ocs2::matrix_t offsets(collisionSpheres.size(), 3);
  ocs2::loadData::loadEigenMatrix(file, "collisions.collisionOffsets", offsets);

  decl.collisions.reserve(collisionSpheres.size());
  for (int i = 0; i < collisionSpheres.size(); ++i) {
    CollisionDeclaration collisionDeclaration;
    collisionDeclaration.link = collisionSpheres[i].first;
    collisionDeclaration.radius = collisionSpheres[i].second;
    collisionDeclaration.offset = offsets.row(i).transpose();
    decl.collisions.push_back(std::move(collisionDeclaration));
  }

  return decl;
}

}  // namespace anymal
