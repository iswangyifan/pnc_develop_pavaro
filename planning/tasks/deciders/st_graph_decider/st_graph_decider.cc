/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "planning/tasks/deciders/st_graph_decider/st_graph_decider.h"

namespace deepway {
namespace planning {

StGraphDecider::StGraphDecider(
    const pnc::TaskConfig& config, const std::shared_ptr<PlanningInternal>& internal)
    : Task(config, internal) {}

void StGraphDecider::Init(const pnc::TaskConfig& config) {
  config_ = config;
}

void StGraphDecider::Reset() {

}

bool StGraphDecider::Process(
    ReferenceLineInfo* const reference_line_info, Frame* const frame) {
  Task::Process(reference_line_info, frame);
  return true;
}

} // namespace planning
} // namespace deepway
