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
#include "common/logger.h"
#include "common/truck_state/truck_state_provider.h"
#include "scenarios/scenario_factory.h"

namespace deepway {
namespace planning {

bool ScenarioManager::Init(
    const std::shared_ptr<PlanningInternal>& internal) {
  internal_ = internal;
  return true;
}

void ScenarioManager::Update(const Frame* frame) {
  frame_ = frame;
}

bool ScenarioManager::IsPullOverStopping() const {
  if (current_scenario_ == nullptr ||
      current_scenario_->scenario_type() !=
          pnc::ScenarioType::EMERGENCY_PULL_OVER) {
    return false;
  }
  const auto stage = current_scenario_->current_stage_type();
  return stage == pnc::StageType::EMERGENCY_PULL_OVER_APPROACH ||
         stage == pnc::StageType::EMERGENCY_PULL_OVER_STANDBY;
}

void ScenarioManager::UpdatePlanningInternal(
    const pnc::ScenarioType& scenario_type) {
  if (scenario_type != pnc::ScenarioType::EMERGENCY_PULL_OVER) {
    auto* pull_over_status = internal_->mutable_planning_status()
                                 ->mutable_emergency_pull_over_status();
    pull_over_status->set_plan_pull_over_path(false);
  }

  if (frame_ == nullptr) {
    AERROR << "ScenarioManager frame_ is null, skip UpdatePlanningInternal";
    return;
  }

  // Update emergency pull over status
  const auto hnp_status = frame_->GetHNPStatus();
  if (hnp_status == pnc::HNPStatus::HNP_OFF ||
      hnp_status == pnc::HNPStatus::HNP_READY ||
      hnp_status == pnc::HNPStatus::HNP_REJECT) {
    auto* pull_over_status = internal_->mutable_planning_status()
                                 ->mutable_emergency_pull_over_status();
    pull_over_status->set_plan_pull_over_path(false);
  }
}

} // namespace planning
} // namespace deepway
