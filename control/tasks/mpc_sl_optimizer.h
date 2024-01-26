/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef CONTROL_TASKS_MPC_SL_OPTIMIZER_H_
#define CONTROL_TASKS_MPC_SL_OPTIMIZER_H_

#include "common/truck_config/truck_config_provider.h"
#include "common/truck_state/truck_state_provider.h"
#include "control/common/dependency_injector.h"
#include "control/common/trajectory_analyzer.h"
#include "control/tasks/task.h"

namespace deepway {
namespace control {
class MpcSlOptimizer : public Task {
 public:
  MpcSlOptimizer(const pnc::TaskConfig& config,
                 const std::shared_ptr<DependencyInjector>& injector)
      : Task(config, injector){};
  ~MpcSlOptimizer(){};

  bool Execute(const LocalView& local_view,
               ControlCommand* const cmd) override {
    if (!config_.enable_mpc_sl_optimizer_task()) {
      ADEBUG << "skip mpc sl optimizer by config.";
      return true;
    } else {
      ADEBUG << "aaaaaaaaaaaaaaaaaaaaaaa;;;;;; ";
      return true;
    }
  };

  bool Init(const pnc::TaskConfig& config) override {
    ADEBUG << "MpcSlOptimizerConfig: " << config.ShortDebugString();
    config_ = config.mpc_sl_optimizer_config();
    return true;
  };
  void Reset() override{};

 private:
  MpcSlOptimizerConfig config_;
};

}  // namespace control
}  // namespace deepway

#endif  // CONTROL_TASKS_MPC_SL_OPTIMIZER_H_