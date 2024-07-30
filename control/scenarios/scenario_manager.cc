/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "scenarios/scenario_manager.h"

#include "common/control_gflags.h"
#include "scenarios/lane_follow_scenario.h"

namespace deepway {
namespace control {

// load configs of different scenarios and store in table config_map_
bool ScenarioManager::RegisterScenarios() {
  ADEBUG << "scenario_lane_follow_config_file: "
         << FLAGS_control_scenario_lane_follow_config_file;
  auto ret = Scenario::LoadConfig(
      FLAGS_control_scenario_lane_follow_config_file,
      &config_map_[pnc::ScenarioType::CONTROL_LANE_FOLLOW]);
  if (!ret) {
    AERROR << "register CONTROL_LANE_FOLLOW Failed.";
    return false;
  }

  // auto ret2 =
  //     Scenario::LoadConfig(FLAGS_scenario_algin_config_file,
  //                          &config_map_[pnc::ScenarioType::CONTROL_ALIGN]);
  // if (!ret2) {
  //   AERROR << "[ScenarioManager] register CONTROL_ALIGN Failed.";
  //   return false;
  // }

  // other scenario register.

  return true;
}

// create different scenarios
std::unique_ptr<Scenario> ScenarioManager::CreateScenario(
    const pnc::ScenarioType &scenario_type) {
  std::unique_ptr<Scenario> ptr;
  switch (scenario_type) {
    case pnc::ScenarioType::CONTROL_LANE_FOLLOW: {
      ptr.reset(
          new LaneFollowScenario(config_map_[scenario_type], injector_));  //
      break;
    }
    default:
      return nullptr;
  }

  if (ptr != nullptr) {
    if (!ptr->Init()) {
      AERROR << "scenario init Failed!";
      return nullptr;
    }
  }

  return ptr;
}

bool ScenarioManager::Init(
    const ControlConfig &control_config,
    const std::shared_ptr<DependencyInjector> &injector) {
  control_config_ = control_config;
  injector_ = injector;
  // ADEBUG << "before RegisterScenarios";
  if (!RegisterScenarios()) {
    AERROR << "RegisterScenarios Failed!";
    return false;
  }

  default_scenario_type_ = pnc::ScenarioType::CONTROL_LANE_FOLLOW;
  // ADEBUG << "before CreateScenario";
  current_scenario_ = CreateScenario(default_scenario_type_);
  return true;
}

void ScenarioManager::Update(const LocalView &local_view) {
  ScenarioDispatch(local_view);
}

// select diffrent scenarios from default scenraio type
void ScenarioManager::ScenarioDispatch(const LocalView &local_view) {
  auto scenario_type = default_scenario_type_;
  // change to other scenario type
  if (local_view.trajectory != nullptr) {
    // ---------------
  }

  // UpdatePlanningContext(frame, scenario_type);
  if (current_scenario_->scenario_type() != scenario_type) {
    current_scenario_ = CreateScenario(scenario_type);
  }
}

// pnc::ScenarioType ScenarioManager::SelectAlignScenario(
//     const LocalView &local_view) {
//   pnc::ScenarioType type = default_scenario_type_;
//   return type;
// }

}  // namespace control
}  // namespace deepway