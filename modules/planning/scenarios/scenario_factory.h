/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_SENARIAO_SCENARIO_FACTORY_H_
#define PLANNING_SENARIAO_SCENARIO_FACTORY_H_

#include <memory>
#include <unordered_map>

#include "scenarios/scenario.h"

#include "planning_config.pb.h"
#include "scenario_config.pb.h"

namespace deepway {
namespace planning {

class ScenarioFactory {
 public:
  static bool Init();

  static std::unique_ptr<Scenario> CreateScenario(
      const pnc::ScenarioType& scenario_type,
      std::shared_ptr<PlanningInternal>& internal);

 private:
  static bool RegisterScenarios();

 private:
  static std::unordered_map<pnc::ScenarioType, pnc::ScenarioConfig, std::hash<int>> 
      scenario_config_map_;
  static std::unordered_map<pnc::ScenarioType, std::shared_ptr<Scenario>> 
      scenario_map_;
};


} // namespace planning
} // namespace deepway

#endif // PLANNING_SENARIAO_SCENARIO_FACTORY_H_