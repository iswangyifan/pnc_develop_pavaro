
/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "control/tasks/mpc_sl_optimizer.h"

#include "common/logger/logger.h"
#include "control/common/control_gflags.h"

namespace deepway {
namespace control {

MpcSlOptimizer::MpcSlOptimizer(
    const pnc::TaskConfig& config,
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(config, injector) {}

MpcSlOptimizer::~MpcSlOptimizer() {}

bool MpcSlOptimizer::Execute(const LocalView& local_view,
                             ControlCommand* const cmd) {
  if (!config_.enable_mpc_sl_optimizer_task()) {
    ADEBUG << "skip mpc sl optimizer by config.";
    return true;
  } else {
    ADEBUG << "mpc sl optimizer execute ... ";
    return true;
  }
}
bool MpcSlOptimizer::Init(const pnc::TaskConfig& config) {
  ADEBUG << "MpcSlOptimizerConfig: " << config.ShortDebugString();
  config_ = config.mpc_sl_optimizer_config();
  return true;
}
void MpcSlOptimizer::Reset() {}

}  // namespace control
}  // namespace deepway
