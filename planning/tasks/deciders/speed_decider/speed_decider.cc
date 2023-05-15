/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "planning/tasks/deciders/speed_decider/speed_decider.h"


namespace {
  const double kPlanningHorizon = 8.0;
  const double kDenseTimeResolution = 0.1;
} // namespace
namespace deepway {
namespace planning {


SpeedDecider::SpeedDecider(
    const pnc::TaskConfig& config, const std::shared_ptr<PlanningInternal>& internal)
    : Task(config, internal) {}

void SpeedDecider::Init(const pnc::TaskConfig& config) {
  config_ = config;
}

void SpeedDecider::Reset() {


}

bool SpeedDecider::Process(
  ReferenceLineInfo* const reference_line_info, Frame* frame) {

  return true;
}


} // namespace planning
} // namespace deepway