/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "scenarios/scenario_manager.h"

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

bool ScenarioManager::Init(const std::shared_ptr<PlanningInternal>& internal) {
  internal_ = internal;
  // default_scenario_type_ = pnc::ScenarioType::LANE_FOLLOW;
  // current_scenario_ = ScenarioFactory::CreateScenario(default_scenario_type_, internal);
  return true;
}

void ScenarioManager::Update(const Frame& frame) {
  // default: LANE_FOLLOW
  *frame_ = frame;
  // pnc::ScenarioType scenario_type = current_scenario_->scenario_type();
 
  // // enter emergency pull over by rviz panel
  // // static bool transit_to_emergency_pull_over = false;
  // // if ((frame.PulloverSignalByPanel() &&
  // //      frame.LaneChangeByPanelTriggerStatus()) ||
  // //     transit_to_emergency_pull_over) {
  // //   scenario_type = pnc::ScenarioType::EMERGENCY_PULL_OVER;
  // //   transit_to_emergency_pull_over = true;
  // // }
  // // if (transit_to_emergency_pull_over && !frame.PulloverSignalByPanel()) {
  // //   scenario_type = pnc::ScenarioType::LANE_FOLLOW;
  // //   transit_to_emergency_pull_over = false;
  // // }

  // if ((current_scenario_->scenario_type() !=
  //          pnc::ScenarioType::EMERGENCY_PULL_OVER &&
  //      frame.GetHNPStatus() == pnc::HNPStatus::HNP_MRM_1)) {
  //   scenario_type = pnc::ScenarioType::EMERGENCY_PULL_OVER;
  // }
  // if (current_scenario_->scenario_type() ==
  //         pnc::ScenarioType::EMERGENCY_PULL_OVER &&
  //     frame.GetHNPStatus() != pnc::HNPStatus::HNP_MRM_1) {
  //   scenario_type = pnc::ScenarioType::LANE_FOLLOW;
  // }

  // if (current_scenario_->scenario_type() != pnc::ScenarioType::RAMP &&
  //     frame.DistToChangePoint() > 0.0 &&
  //     frame.DistToChangePoint() < FLAGS_ramp_in_distance_threshold) {
  //   scenario_type = pnc::ScenarioType::RAMP;
  // }
  // if (current_scenario_->scenario_type() == pnc::ScenarioType::RAMP &&
  //     frame.DistToChangePoint() < 0.0 ||
  //     frame.DistToChangePoint() > FLAGS_ramp_out_distance_threshold) {
  //   scenario_type = pnc::ScenarioType::LANE_FOLLOW;
  //   internal_->mutable_planning_status()->clear_path_point_to_pass_through();
  // }

  // ADEBUG << "Current scenario: "
  //        << pnc::ScenarioType_Name(current_scenario_->scenario_type());
  // UpdatePlanningInternal(scenario_type);
  // if (current_scenario_->scenario_type() != scenario_type) {
  //   current_scenario_ = ScenarioFactory::CreateScenario(scenario_type, internal_);
  // }
}

void ScenarioManager::UpdatePlanningInternal(
    const pnc::ScenarioType& scenario_type) {
  // Update emergency pull over status
  if (scenario_type != pnc::ScenarioType::EMERGENCY_PULL_OVER) {
    auto* pull_over_status = internal_->mutable_planning_status()
                                ->mutable_emergency_pull_over_status();
    pull_over_status->set_plan_pull_over_path(false);
  }
}

} // namespace planning
} // namespace deepway
