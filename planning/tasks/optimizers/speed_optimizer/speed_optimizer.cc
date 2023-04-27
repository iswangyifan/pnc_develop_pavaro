/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "planning/tasks/optimizers/speed_optimizer/speed_optimizer.h"

namespace deepway {
namespace planning {

SpeedOptimizer::SpeedOptimizer(
    const pnc::TaskConfig& config, const std::shared_ptr<PlanningInternal>& internal)
    : Task(config, internal) {}

void SpeedOptimizer::Init(const pnc::TaskConfig& config) {
  config_ = config;
}

void SpeedOptimizer::Reset() {

}

bool SpeedOptimizer::Process(
    ReferenceLineInfo* const reference_line_info, Frame* const frame) {
  Task::Process(reference_line_info, frame);
  return true;
}

} // namespace planning
} // namespace deepway
