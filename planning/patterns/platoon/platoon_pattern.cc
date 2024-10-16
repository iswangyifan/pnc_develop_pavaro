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
#include "platoon/platoon_fsm.h"

namespace deepway {
namespace planning {

PlatoonPattern::PlatoonPattern(
    const PatternConfig& config,
    std::shared_ptr<PlanningInternal>& internal)
    : Pattern(config, internal) {
  default_scenario_type_ = pnc::ScenarioType::LANE_FOLLOW;
  current_scenario_ =
      ScenarioFactory::CreateScenario(default_scenario_type_, internal);
}

bool PlatoonPattern::Init(
    std::shared_ptr<PlanningInternal>& internal) {
  internal_ = internal;
  default_scenario_type_ = pnc::ScenarioType::LANE_FOLLOW;
  Pattern::Init(internal);
  current_scenario_ =
      ScenarioFactory::CreateScenario(default_scenario_type_, internal);
  return true;
}

Pattern::Status PlatoonPattern::Process(Frame* frame) {
  internal_->mutable_planning_status()->mutable_platooning_status()
                                     ->set_pattern_type(config_.pattern_type());
  internal_->mutable_planning_status()->mutable_platooning_status()
           ->set_platoon_mode(PatternFsm::Instance()->platoon_mode());

  pnc::ScenarioType scenario_type = current_scenario_->scenario_type();

  // calculate join platoon status








  if (current_scenario_->scenario_type() != scenario_type) {
    current_scenario_ =
        ScenarioFactory::CreateScenario(scenario_type, internal_);
  }

  Scenario::Status status = current_scenario_->Process(frame);
  return StatusTrans(status);
}

bool PlatoonPattern::CalculatePlatoonStates(const Frame* frame) {
  (void)frame;


  return true;
}

} // namespace planning
} // namespace deepway