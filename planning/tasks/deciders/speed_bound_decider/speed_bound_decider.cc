/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "planning/tasks/deciders/speed_bound_decider/speed_bound_decider.h"

namespace deepway {
namespace planning {

SpeedBoundDecider::SpeedBoundDecider(
    const pnc::TaskConfig& config, const std::shared_ptr<PlanningInternal>& internal)
    : Task(config, internal) {}

void SpeedBoundDecider::Init(const pnc::TaskConfig& config) {
  config_ = config;
}

void SpeedBoundDecider::Reset() {

}

bool SpeedBoundDecider::Process(
    ReferenceLineInfo* const reference_line_info, Frame* frame) {

}

} // namespace planning
} // namespace deepway