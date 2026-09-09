//
// Created by rgrandia on 18.02.20.
//
// loopshaping 增广系统的维数约定，全部写死。
//
// 机器人（“系统”）仍是 switched-model 的 24+24：
//   SYSTEM_STATE_DIM = 24 = [eulerXYZ, p_world, ω_base, v_base, q_joint12]
//   SYSTEM_INPUT_DIM = 24 = [λ_base 4×3, q̇_joint12]
//
// 在输入通道上串线性滤波器后，求解器看到的是增广状态：
//   STATE_DIM  = SYSTEM_STATE_DIM + FILTER_STATE_DIM = 48
//   INPUT_DIM  = 24   （增广输入维数与系统输入相同）
//
// FILTER_STATE_DIM / FILTER_INPUT_DIM 都是 24，与系统输入同维。
// 传递函数本身由 ocs2::LoopshapingDefinition 决定（ANYmal 从
// loopshaping.info 加载），本头文件只记录维数，方便定长 Eigen 类型。
//

#pragma once

#include <Eigen/Dense>

#include <ocs2_core/automatic_differentiation/CppAdInterface.h>

namespace switched_model_loopshaping {

static constexpr size_t STATE_DIM = 48;
static constexpr size_t INPUT_DIM = 24;
static constexpr size_t SYSTEM_STATE_DIM = 24;
static constexpr size_t SYSTEM_INPUT_DIM = 24;
static constexpr size_t FILTER_STATE_DIM = 24;
static constexpr size_t FILTER_INPUT_DIM = 24;

using scalar_t = ocs2::scalar_t;
using ad_scalar_t = ocs2::ad_scalar_t;
using scalar_array_t = ocs2::scalar_array_t;
using vector_t = ocs2::vector_t;
using vector_array_t = ocs2::vector_array_t;

template <typename SCALAR_T>
using filter_state_s_t = Eigen::Matrix<SCALAR_T, FILTER_STATE_DIM, 1>;
using filter_state_t = filter_state_s_t<scalar_t>;
using filter_state_ad_t = filter_state_s_t<ad_scalar_t>;

template <typename SCALAR_T>
using filter_input_s_t = Eigen::Matrix<SCALAR_T, FILTER_INPUT_DIM, 1>;
using filter_input_t = filter_input_s_t<scalar_t>;
using filter_input_ad_t = filter_input_s_t<ad_scalar_t>;

}  // namespace switched_model_loopshaping
