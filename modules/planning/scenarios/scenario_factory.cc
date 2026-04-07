/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "scenarios/scenario_factory.h"

#include "scenarios/lane_follow/lane_follow_scenario.h"
#include "scenarios/ramp/ramp_scenario.h"
#include "scenarios/emergency_stop/emergency_stop_scenario.h"
#include "scenarios/emergency_pull_over/emergency_pull_over_scenario.h"
#include "scenarios/platoon/platoon_scenario.h"
#include "scenarios/interactive/interactive_scenario.h"
#include "scenarios/vehicle_follow/vehicle_follow_scenario.h"
#include "scenarios/platoon_toll_gate/platoon_toll_gate_scenario.h"
#include "common/planning_gflags/planning_gflags.h"
#include "common/logger/logger.h"
#include "common/truck_state/truck_state_provider.h"

namespace deepway {
namespace planning {

std::unordered_map<pnc::ScenarioType, pnc::ScenarioConfig, std::hash<int>> 
    ScenarioFactory::scenario_config_map_;
std::unordered_map<pnc::ScenarioType, std::shared_ptr<Scenario>> 
    ScenarioFactory::scenario_map_;

bool ScenarioFactory::Init() {
  return RegisterScenarios();
}

std::unique_ptr<Scenario> ScenarioFactory::CreateScenario(
    const pnc::ScenarioType& scenario_type,
    std::shared_ptr<PlanningInternal>& internal) {
  std::unique_ptr<Scenario> ptr;
  switch(scenario_type) {
    case pnc::ScenarioType::LANE_FOLLOW:
      ptr.reset(new LaneFollowScenario(scenario_config_map_[scenario_type], internal));
      break;
    case pnc::ScenarioType::RAMP:
      ptr.reset(new RampScenario(scenario_config_map_[scenario_type], internal));
      break;
    case pnc::ScenarioType::EMERGENCY_STOP:
      ptr.reset(new EmergencyStopScenario(scenario_config_map_[scenario_type],
                                          internal));
      break;
    case pnc::ScenarioType::EMERGENCY_PULL_OVER:
      ptr.reset(new EmergencyPullOverScenario(
          scenario_config_map_[scenario_type], internal));
      break;
    case pnc::ScenarioType::PLATOON:
      ptr.reset(
          new PlatoonScenario(scenario_config_map_[scenario_type], internal));
      break;
    case pnc::ScenarioType::VEHICLE_FOLLOW:
      ptr.reset(
          new VehicleFollowScenario(scenario_config_map_[scenario_type], internal));
      break;
    case pnc::ScenarioType::PLATOON_TOLL_GATE:
      ptr.reset(
          new PlatoonTollGateScenario(scenario_config_map_[scenario_type], internal));
      break;
    case pnc::ScenarioType::INTERACTIVE:
      ptr.reset(new InteractivaScenario(scenario_config_map_[scenario_type],
                                        internal));
      break;
    default:
      return nullptr;
  }

  if (ptr != nullptr) {
    ptr->Init();
  }

  return ptr;
}

bool ScenarioFactory::RegisterScenarios() {
  if (!Scenario::LoadConfig(FLAGS_scenario_lane_follow_config_file, 
                            &scenario_config_map_[pnc::ScenarioType::LANE_FOLLOW])) {
    AERROR << "Register Scenario LANE_FOLLOW ERROR.";
    return false;
  }
  if (!Scenario::LoadConfig(FLAGS_scenario_ramp_config_file, 
                            &scenario_config_map_[pnc::ScenarioType::RAMP])) {
    AERROR << "Register Scenario RAMP ERROR.";
    return false;
  }
  if (!Scenario::LoadConfig(FLAGS_scenario_platoon_config_file,
                            &scenario_config_map_[pnc::ScenarioType::PLATOON])) {
    AERROR << "Register Scenario PLATOON ERROR.";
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
  if (!Scenario::LoadConfig(
          FLAGS_scenario_vehicle_follow_config_file,
          &scenario_config_map_[pnc::ScenarioType::VEHICLE_FOLLOW])) {
    AERROR << "Register Scenario VEHICLE_FOLLOW ERROR.";
    return false;
  }
  if (!Scenario::LoadConfig(
          FLAGS_scenario_adaptive_cruise_config_file,
          &scenario_config_map_[pnc::ScenarioType::ADAPTIVE_CRUISE])) {
    AERROR << "Register Scenario ADAPTIVE_CRUISE ERROR.";
    return false;
  }
  if (!Scenario::LoadConfig(
          FLAGS_scenario_integrated_cruise_config_file,
          &scenario_config_map_[pnc::ScenarioType::INTEGRATED_CRUISE])) {
    AERROR << "Register Scenario INTEGRATED_CRUISE ERROR.";
    return false;
  }
  if (!Scenario::LoadConfig(
          FLAGS_scenario_platoon_toll_gate_config_file,
          &scenario_config_map_[pnc::ScenarioType::PLATOON_TOLL_GATE])) {
    AERROR << "Register Scenario PLATOON_TOLL_GATE ERROR.";
    return false;
  }
  if (!Scenario::LoadConfig(
          FLAGS_scenario_interactive_config_file,
          &scenario_config_map_[pnc::ScenarioType::INTERACTIVE])) {
    AERROR << "Register Scenario INTERACTIVE ERROR.";
    return false;
  }
  return true;
}

} // namespace planning
} // namespace deepway