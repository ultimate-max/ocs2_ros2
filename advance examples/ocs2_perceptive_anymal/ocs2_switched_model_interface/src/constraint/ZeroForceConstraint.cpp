/*
 * 摆动腿零力：h = 该腿 3 维机体系接触力。未着地才激活。
 */

#include "ocs2_switched_model_interface/constraint/ZeroForceConstraint.h"

namespace switched_model {
    ZeroForceConstraint::ZeroForceConstraint(int legNumber, const SwitchedModelModeScheduleManager &modeScheduleManager)
        : StateInputConstraint(ocs2::ConstraintOrder::Linear),
          legStartIdx_(3 * legNumber),
          legNumber_(legNumber),
          modeScheduleManager_(&modeScheduleManager) {
    }

    ZeroForceConstraint *ZeroForceConstraint::clone() const {
        return new ZeroForceConstraint(*this);
    }

    bool ZeroForceConstraint::isActive(scalar_t time) const {
        // 接触标志为 false（摆动）时才要求力为零。
        return !modeScheduleManager_->getContactFlags(time)[legNumber_];
    }

    size_t ZeroForceConstraint::getNumConstraints(scalar_t time) const {
        return 3;
    };

    vector_t ZeroForceConstraint::getValue(scalar_t time, const vector_t &state, const vector_t &input,
                                           const ocs2::PreComputation &preComp) const {
        // input 前 12 维是四足机体系力，每腿 3 个数。
        return input.segment(legStartIdx_, 3);
    };

    VectorFunctionLinearApproximation ZeroForceConstraint::getLinearApproximation(
        scalar_t time, const vector_t &state, const vector_t &input,
        const ocs2::PreComputation &preComp) const {
        VectorFunctionLinearApproximation linearApproximation;
        linearApproximation.f = input.segment(legStartIdx_, 3);
        linearApproximation.dfdx.setZero(3, state.rows());
        linearApproximation.dfdu.setZero(3, input.rows());
        linearApproximation.dfdu.block<3, 3>(0, legStartIdx_).setIdentity();
        return linearApproximation;
    }
} // namespace switched_model
