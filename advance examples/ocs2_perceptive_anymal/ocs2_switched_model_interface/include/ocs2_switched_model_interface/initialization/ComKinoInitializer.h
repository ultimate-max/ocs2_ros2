//
// ComKinoInitializer.h
//
// MPC 初始化器：第一次迭代用重量补偿当输入猜测，状态不往前积分。
//

#pragma once

#include <ocs2_core/initialization/Initializer.h>

#include "ocs2_switched_model_interface/core/ComModelBase.h"
#include "ocs2_switched_model_interface/core/SwitchedModel.h"
#include "ocs2_switched_model_interface/logic/SwitchedModelModeScheduleManager.h"

namespace switched_model {
    /**
     * MPC 初始化器：给第一次迭代猜一个输入。
     *
     * 输入 = 重量补偿（着地腿均分 mg，机体系）；nextState 直接复制当前状态。
     * 不积分动力学，只提供一个“能站住”的可行猜测。
     */
    class ComKinoInitializer : public ocs2::Initializer {
    public:
        using com_model_t = ComModelBase<scalar_t>;

        ComKinoInitializer(const com_model_t &comModel, const SwitchedModelModeScheduleManager &modeScheduleManager);

        ~ComKinoInitializer() override = default;

        ComKinoInitializer *clone() const override;

        /**
         * @param time      当前时刻，用来查接触标志
         * @param state     24 维状态
         * @param nextTime  下一节点时刻（本实现不用）
         * @param input     输出：重量补偿的 24 维输入
         * @param nextState 输出：等于 state
         */
        void compute(scalar_t time, const vector_t &state, scalar_t nextTime, vector_t &input,
                     vector_t &nextState) override;

    protected:
        ComKinoInitializer(const ComKinoInitializer &rhs);

    private:
        std::unique_ptr<com_model_t> comModelPtr_;
        const SwitchedModelModeScheduleManager *modeScheduleManagerPtr_;
    };
} // end of namespace switched_model
