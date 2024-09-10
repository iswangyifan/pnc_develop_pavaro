/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#include "patterns/platoon/platoon_pattern.h"

#include "scenarios/lane_follow/lane_follow_scenario.h"
#include "scenarios/ramp/ramp_scenario.h"
#include "scenarios/emergency_stop/emergency_stop_scenario.h"
#include "scenarios/emergency_pull_over/emergency_pull_over_scenario.h"
#include "common/planning_gflags/planning_gflags.h"
#include "planning_scenario_config.pb.h"
#include "common/logger/logger.h"
#include "common/truck_state/truck_state_provider.h"
#include "scenarios/scenario_factory.h"

namespace deepway {
namespace planning {

PlatoonPattern::PlatoonPattern(const PatternConfig& config,
                 std::shared_ptr<PlanningInternal>& internal)
    : Pattern(config, internal) {}

bool PlatoonPattern::Init(std::shared_ptr<PlanningInternal>& internal) {
  internal_ = internal;
  return true;
}

Pattern::Status PlatoonPattern::Process(Frame* frame) {
  Scenario::Status status = current_scenario_->Process(frame);
  return StatusTrans(status);
}

} // namespace planning
} // namespace deepway