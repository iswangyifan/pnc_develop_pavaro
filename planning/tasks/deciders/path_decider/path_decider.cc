/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "planning/tasks/deciders/path_decider/path_decider.h"

namespace deepway {
namespace planning {

PathDecider::PathDecider(
    const pnc::TaskConfig& config, const std::shared_ptr<PlanningInternal>& internal)
    : Task(config, internal) {}

void PathDecider::Init(const pnc::TaskConfig& config) {
  config_ = config;
}

void PathDecider::Reset() {

}

bool PathDecider::Process(
    ReferenceLineInfo* const reference_line_info, Frame* const frame) {
  Task::Process(reference_line_info, frame);
  return true;
}

} // namespace planning
} // namespace deepway
