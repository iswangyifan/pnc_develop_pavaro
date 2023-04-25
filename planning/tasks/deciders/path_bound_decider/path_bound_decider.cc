/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "planning/tasks/deciders/path_bound_decider/path_bound_decider.h"

namespace deepway {
namespace planning {

PathBoundDecider::PathBoundDecider(
    const pnc::TaskConfig& config, const std::shared_ptr<PlanningInternal>& internal)
    : Task(config, internal) {}

void PathBoundDecider::Init(const pnc::TaskConfig& config) {
  config_ = config;
}

void PathBoundDecider::Reset() {

}

bool PathBoundDecider::Process(
    ReferenceLineInfo* const reference_line_info, Frame* const frame) {
  Task::Process(reference_line_info, frame);
  return true;
}

} // namespace planning
} // namespace deepway
