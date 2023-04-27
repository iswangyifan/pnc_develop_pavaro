/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "planning/tasks/deciders/lateral_shift_decider/lateral_shift_decider.h"

namespace deepway {
namespace planning {

LateralShiftDecider::LateralShiftDecider(
    const pnc::TaskConfig& config, const std::shared_ptr<PlanningInternal>& internal)
    : Task(config, internal) {}

void LateralShiftDecider::Init(const pnc::TaskConfig& config) {
  config_ = config;
}

void LateralShiftDecider::Reset() {

}

bool LateralShiftDecider::Process(
    ReferenceLineInfo* const reference_line_info, Frame* const frame) {
  Task::Process(reference_line_info, frame);
  return true;
}

} // namespace planning
} // namespace deepway
