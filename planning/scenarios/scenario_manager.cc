/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "planning/scenarios/scenario_manager.h"

#include "planning/scenarios/lane_follow/lane_follow_scenario.h"
#include "planning/scenarios/road_change/road_change_scenario.h"
#include "planning/scenarios/emergency_stop/emergency_stop_scenario.h"
#include "planning/scenarios/emergency_pull_over/emergency_pull_over_scenario.h"
#include "planning/common/planning_gflags/planning_gflags.h"
#include "planning_scenario_config.pb.h"
#include "common/logger/logger.h"
#include "common/truck_state/truck_state_provider.h"

namespace deepway {
namespace planning {

bool ScenarioManager::Init(const std::shared_ptr<PlanningInternal>& internal) {
  internal_ = internal;
  RegisterScenarios();
  default_scenario_type_ = pnc::ScenarioType::LANE_FOLLOW;
  current_scenario_ = CreateScenario(default_scenario_type_);
  return true;
}

void ScenarioManager::Update(const Frame& frame) {
  Observe(frame);

  ScenarioDispatch(frame);
}

void ScenarioManager::Observe(const Frame& frame) {

}

void ScenarioManager::ScenarioDispatch(const Frame& frame) {
  // default: LANE_FOLLOW
  pnc::ScenarioType scenario_type = current_scenario_->scenario_type();

  // TODO(wsy): select MRM scenario from system function state machine
  // // test
  // static bool transit_to_emergency_pull_over = false;
  // if (pnc::TruckStateProvider::speed() > 5 || transit_to_emergency_pull_over) {
  //   scenario_type = pnc::ScenarioType::EMERGENCY_PULL_OVER;
  //   transit_to_emergency_pull_over = true;
  // }

  if (current_scenario_->scenario_type() != pnc::ScenarioType::ROAD_CHANGE &&
      frame.DistToChangePoint() < FLAGS_road_change_in_distance_threshold) {
    scenario_type = pnc::ScenarioType::ROAD_CHANGE;
  }
  if (current_scenario_->scenario_type() == pnc::ScenarioType::ROAD_CHANGE &&
      frame.DistToChangePoint() > FLAGS_road_change_out_distance_threshold) {
    scenario_type = pnc::ScenarioType::LANE_FOLLOW;
  }

  ADEBUG << "Current scenario: "
         << pnc::ScenarioType_Name(current_scenario_->scenario_type());
  UpdatePlanningInternal(frame, scenario_type);
  if (current_scenario_->scenario_type() != scenario_type) {
    current_scenario_ = CreateScenario(scenario_type);
  }
}

void ScenarioManager::UpdatePlanningInternal(
    const Frame& frame, const pnc::ScenarioType& scenario_type) {
  // Update emergency pull over status
  if (scenario_type != pnc::ScenarioType::EMERGENCY_PULL_OVER) {
    auto* pull_over_status = internal_->mutable_planning_status()
                                ->mutable_emergency_pull_over_status();
    pull_over_status->set_plan_pull_over_path(false);
  }
  
}

bool ScenarioManager::RegisterScenarios() {
  if (!Scenario::LoadConfig(FLAGS_scenario_lane_follow_config_file, 
                            &scenario_config_map_[pnc::ScenarioType::LANE_FOLLOW])) {
    AERROR << "Register Scenario LANE_FOLLOW ERROR.";
    return false;
  }
  if (!Scenario::LoadConfig(FLAGS_scenario_road_change_config_file, 
                            &scenario_config_map_[pnc::ScenarioType::ROAD_CHANGE])) {
    AERROR << "Register Scenario ROAD_CHANGE ERROR.";
    return false;
  }
  if (!Scenario::LoadConfig(
          FLAGS_scenario_emergency_pull_over_config_file,
          &scenario_config_map_[pnc::ScenarioType::EMERGENCY_PULL_OVER])) {
    AERROR << "Register Scenario EMERGENCY_PULL_OVER ERROR.";
    return false;
  }
  if (!Scenario::LoadConfig(
          FLAGS_scenario_emergency_stop_config_file,
          &scenario_config_map_[pnc::ScenarioType::EMERGENCY_STOP])) {
    AERROR << "Register Scenario EMERGENCY_STOP ERROR.";
    return false;
  }
  return true;
}

std::unique_ptr<Scenario> ScenarioManager::CreateScenario(
    const pnc::ScenarioType& scenario_type) {
  std::unique_ptr<Scenario> ptr;
  switch(scenario_type) {
    case pnc::ScenarioType::LANE_FOLLOW:
      ptr.reset(new LaneFollowScenario(scenario_config_map_[scenario_type], internal_));
      break;
    case pnc::ScenarioType::ROAD_CHANGE:
      ptr.reset(new RoadChangeScenario(scenario_config_map_[scenario_type], internal_));
      break;
    case pnc::ScenarioType::EMERGENCY_STOP:
      ptr.reset(new EmergencyStopScenario(scenario_config_map_[scenario_type],
                                          internal_));
      break;
    case pnc::ScenarioType::EMERGENCY_PULL_OVER:
      ptr.reset(new EmergencyPullOverScenario(scenario_config_map_[scenario_type],
                                          internal_));
      break;
    default:
      return nullptr;
  }

  if (ptr != nullptr) {
    ptr->Init();
  }

  return ptr;
}

} // namespace planning
} // namespace deepway
