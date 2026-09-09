//
// Created by rgrandia on 05.10.21.
//
// 离线动作 CSV 解码器。
//
// 把录制好的四足运动文件读成 MPC 能跟踪的两样东西：
//   1. ocs2::TargetTrajectories  —— 时间、状态、输入采样
//   2. Gait                      —— 由接触标志推出来的周期步态
//
// 支持两种表头：
//   - 关节空间（readMotion）：状态末尾是 12 个关节角 + 12 个关节速度
//   - 笛卡尔（readCartesianMotion）：状态末尾是四足的世界系位置/速度
//
// CSV 第一行必须和 expected header 逐列完全一致，否则抛异常。
// 这是有意的：列数对但顺序错，会把状态装到错误的位置上，很难排查。
//

#pragma once

#include <ocs2_core/reference/TargetTrajectories.h>
#include <ocs2_switched_model_interface/core/SwitchedModel.h>
#include <ocs2_switched_model_interface/logic/Gait.h>

namespace switched_model {

/**
 * 一份已解析的 CSV：第一行表头 + 后续每行一个 vector_t。
 *
 * 约定：
 * - header[i] 对应 data[*][i]
 * - 所有数据列都按浮点数解析（接触标志也写成 0.0 / 1.0）
 */
struct CsvData {
  std::vector<std::string> header;
  std::vector<vector_t> data;
};

/**
 * 读 CSV 文件。
 * @param fileName 绝对路径
 * @return 表头和数值矩阵。文件打不开会抛 std::runtime_error。
 *
 * 实现细节：会去掉 Python / Windows 写入的回车符，并容忍逗号后的空格。
 */
CsvData readCsv(const std::string& fileName);

/**
 * 把关节空间 CSV 转成 (TargetTrajectories, Gait)。
 *
 * 期望表头（顺序不可改）见下方英文列表。列含义：
 * - time：秒，整段动作的局部时间，不一定从 0 开始
 * - contactflag_*：>0.5 视为着地。顺序 LF, RF, LH, RH
 * - base_positionInWorld_*：机身在世界系的位置
 * - base_quaternion_*：机身到世界的四元数，wxyz
 * - base_*velocityInBase_*：机体系线速度 / 角速度
 * - jointAngle_* / jointVelocity_*：12 关节，每腿 HAA-HFE-KFE
 * - contactForcesInWorld_*：世界系接触力，随后会旋到机体系写入 input
 *
 * 输出状态（24 维，与 SwitchedModel 一致）：
 *   [eulerXYZ, p_world, ω_base, v_base, q_joint]
 * 输出输入（24 维）：
 *   [λ_base (4×3), q̇_joint]
 *
 * 步态提取规则：
 * - gait.duration = 最后时刻 - 第一时刻
 * - 接触模式变化时，把 (t - t0) / duration 记入 eventPhases
 * - 模式没变且与上一个保留点间隔 < dt 的行会被丢掉（dt < 0 表示全保留）
 *
 * 四元数会转成连续的 XYZ Euler：相邻采样的 yaw 不会在 ±π 处跳变。
 *
 * Expects the following header:
 * time, contactflag_LF, contactflag_RF, contactflag_LH, contactflag_RH, base_positionInWorld_x, base_positionInWorld_y,
 * base_positionInWorld_z, base_quaternion_w, base_quaternion_x, base_quaternion_y, base_quaternion_z,  base_linearvelocityInBase_x,
 * base_linearvelocityInBase_y, base_linearvelocityInBase_z, base_angularvelocityInBase_x, base_angularvelocityInBase_y,
 * base_angularvelocityInBase_z, jointAngle_LF_HAA, jointAngle_LF_HFE, jointAngle_LF_KFE, jointAngle_RF_HAA, jointAngle_RF_HFE,
 * jointAngle_RF_KFE, jointAngle_LH_HAA, jointAngle_LH_HFE, jointAngle_LH_KFE, jointAngle_RH_HAA, jointAngle_RH_HFE, jointAngle_RH_KFE,
 * jointVelocity_LF_HAA, jointVelocity_LF_HFE, jointVelocity_LF_KFE, jointVelocity_RF_HAA, jointVelocity_RF_HFE, jointVelocity_RF_KFE,
 * jointVelocity_LH_HAA, jointVelocity_LH_HFE, jointVelocity_LH_KFE, jointVelocity_RH_HAA, jointVelocity_RH_HFE, jointVelocity_RH_KFE,
 * contactForcesInWorld_LF_x, contactForcesInWorld_LF_y, contactForcesInWorld_LF_z, contactForcesInWorld_RF_x, contactForcesInWorld_RF_y,
 * contactForcesInWorld_RF_z, contactForcesInWorld_LH_x, contactForcesInWorld_LH_y, contactForcesInWorld_LH_z, contactForcesInWorld_RH_x,
 * contactForcesInWorld_RH_y, contactForcesInWorld_RH_z
 *
 * @param csvData : 已用 readCsv() 读入的数据
 * @param dt : 近似采样间隔。比这个更密、且接触模式未变的点会被丢掉。设为负数则保留全部点。
 * @return 参考运动和步态
 */
std::pair<ocs2::TargetTrajectories, Gait> readMotion(const CsvData& csvData, scalar_t dt = -1.0);

/** 校验关节空间 CSV 表头，列名或列数不对就抛异常。 */
void verifyHeader(const std::vector<std::string>& provided);

/**
 * 把笛卡尔 CSV 转成 (TargetTrajectories, Gait)。
 *
 * 与 readMotion() 的差别：12 个关节角/速度换成四足的世界系位置和速度。
 * 得到的状态维数变为
 *   12（机身） + 12（四足位置） + 12（四足速度） = 36
 * 输入只保留机体系接触力（12 维），没有关节速度。
 *
 * 这种格式给“足端笛卡尔跟踪”用，不是默认 switched-model 的 24 维关节状态。
 *
 * @param csvData : 已用 readCsv() 读入的数据
 * @param dt : 同 readMotion()
 * @return 参考运动和步态
 */
std::pair<ocs2::TargetTrajectories, Gait> readCartesianMotion(const CsvData& csvData, scalar_t dt = -1.0);

/** 校验笛卡尔 CSV 表头。 */
void verifyCartesianHeader(const std::vector<std::string>& provided);

/** 逐列比较 expected 与 provided，长度或名字不一致就抛异常。 */
void verifyHeaderImpl(const std::vector<std::string>& expected, const std::vector<std::string>& provided);

}  // namespace switched_model
