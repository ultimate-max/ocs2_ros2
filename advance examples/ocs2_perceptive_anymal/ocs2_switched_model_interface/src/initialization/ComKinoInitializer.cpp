#include <ocs2_switched_model_interface/initialization/ComKinoInitializer.h>

#include <ocs2_switched_model_interface/core/SwitchedModel.h>

namespace switched_model {
    // 用当前接触模式把重力均分到着地腿；状态不往前积分。
    ComKinoInitializer::ComKinoInitializer(const com_model_t &comModel,
                                           const SwitchedModelModeScheduleManager &modeScheduleManager)
        : comModelPtr_(comModel.clone()), modeScheduleManagerPtr_(&modeScheduleManager) {
    }

    ComKinoInitializer::ComKinoInitializer(const ComKinoInitializer &rhs)
        : Initializer(rhs), comModelPtr_(rhs.comModelPtr_->clone()),
          modeScheduleManagerPtr_(rhs.modeScheduleManagerPtr_) {
    }

    ComKinoInitializer *ComKinoInitializer::clone() const {
        return new ComKinoInitializer(*this);
    }

    void ComKinoInitializer::compute(scalar_t time, const vector_t &state, scalar_t nextTime, vector_t &input,
                                     vector_t &nextState) {
        const comkino_state_t comkinoState = state;
        const auto basePose = getBasePose(comkinoState);
        const auto contactFlags = modeScheduleManagerPtr_->getContactFlags(time);

        // Initial guess
        // 着地腿均分重力，关节速度保持 0；状态原样作为 nextState
        input = weightCompensatingInputs(*comModelPtr_, contactFlags, getOrientation(basePose));

        nextState = state;
    }
} // namespace switched_model
