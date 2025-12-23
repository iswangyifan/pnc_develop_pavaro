/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_SCENARIOS_INTEGRATED_CRUISE_INTEGRATED_CRUISE_SCENARIO_H_
#define PLANNING_SCENARIOS_INTEGRATED_CRUISE_INTEGRATED_CRUISE_SCENARIO_H_

#include "scenarios/scenario.h"

namespace deepway {
namespace planning {

class IntegratedCruiseScenario : public Scenario {
 public:
  IntegratedCruiseScenario(const pnc::ScenarioConfig& config,
                        std::shared_ptr<PlanningInternal>& internal)
      : Scenario(config, internal) {}

  std::unique_ptr<Stage> CreateStage(
      const pnc::StageConfig& stage_config,
      std::shared_ptr<PlanningInternal>& internal) override;
};

} // namespace planning  
} // namespace deepway

#endif // PLANNING_SCENARIOS_INTEGRATED_CRUISE_INTEGRATED_CRUISE_SCENARIO_H_