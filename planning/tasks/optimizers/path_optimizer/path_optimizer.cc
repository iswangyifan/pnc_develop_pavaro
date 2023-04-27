/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "planning/tasks/optimizers/path_optimizer/path_optimizer.h"

namespace deepway {
namespace planning {

PathOptimizer::PathOptimizer(
    const pnc::TaskConfig& config, const std::shared_ptr<PlanningInternal>& internal)
    : Task(config, internal) {}

void PathOptimizer::Init(const pnc::TaskConfig& config) {
  config_ = config;
}

void PathOptimizer::Reset() {
  
}

bool PathOptimizer::Process(
    ReferenceLineInfo* const reference_line_info, Frame* const frame) {
  Task::Process(reference_line_info, frame);
  return true;
}

} // namespace planning
} // namespace deepway
