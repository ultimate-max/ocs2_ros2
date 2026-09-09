//
// DynamicsParametersSynchronizedModule.h
//
// 外力 / 外力矩的双缓冲：外部写 new，求解前拷到 active。
//

#pragma once

#include <ocs2_core/thread_support/Synchronized.h>
#include <ocs2_oc/synchronized_module/SolverSynchronizedModule.h>

#include "ocs2_switched_model_interface/dynamics/ComKinoDynamicsParameters.h"

namespace switched_model {

/**
 * 外力 / 外力矩参数的双缓冲。
 *
 * 外部线程写 getDynamicsParameters()；求解线程在 preSolverRun 里拷到
 * activeDynamicsParameters_，动力学模型读这一份。
 * getActiveDynamicsParameters() 在 MPC 运行时不是线程安全的。
 */
class DynamicsParametersSynchronizedModule : public ocs2::SolverSynchronizedModule {
 public:
  DynamicsParametersSynchronizedModule();

  void preSolverRun(scalar_t initTime, scalar_t finalTime, const vector_t& initState,
                    const ocs2::ReferenceManagerInterface& referenceManager) override;

  void postSolverRun(const ocs2::PrimalSolution& primalSolution) override{};

  // Write-able access to dynamics parameters
  /** 外部线程写入下一轮参数 */
  ocs2::Synchronized<ComKinoSystemDynamicsParameters<scalar_t>>& getDynamicsParameters() { return newDynamicsParameters_; }
  const ocs2::Synchronized<ComKinoSystemDynamicsParameters<scalar_t>>& getDynamicsParameters() const { return newDynamicsParameters_; }

  // Read-only access to active dynamics parameters (Not thread safe while MPC is running!)
  /** 本轮 MPC 正在用的参数。求解运行时不要从其它线程读。 */
  const ComKinoSystemDynamicsParameters<scalar_t>& getActiveDynamicsParameters() const { return activeDynamicsParameters_; }

 private:
  //! Parameters active in the current MPC optimization
  ComKinoSystemDynamicsParameters<scalar_t> activeDynamicsParameters_;
  //! Updated externally, becomes active in next MPC iteration
  ocs2::Synchronized<ComKinoSystemDynamicsParameters<scalar_t>> newDynamicsParameters_;
};

}  // namespace switched_model
