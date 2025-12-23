/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/optimizers/trajectory_optimizer/trajectory_optimizer.h"

namespace deepway {
namespace planning {

TrajectoryOptimizer::TrajectoryOptimizer(
    const pnc::TaskConfig& config,
    const std::shared_ptr<PlanningInternal>& internal) 
    : Task(config, internal) {
  task_config_ = config_.trajectory_optimizer_config();
}

void TrajectoryOptimizer::Init(const pnc::TaskConfig& config) {
  config_ = config;
  task_config_ = config_.trajectory_optimizer_config();
}
  
void TrajectoryOptimizer::Reset() {

}

bool TrajectoryOptimizer::Process(Frame* const frame) {
  Task::Process(frame);
  ADEBUG << "TrajectoryOptimizer::Process: " << task_config_.test();
  return true;
}

}  // namespace planning
}  // namespace deepway