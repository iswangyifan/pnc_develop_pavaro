/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#pragma once

#include "planning/scenarios/scenario.h"

namespace deepway {
namespace planning {

class RoadChangeScenario : public Scenario {
 public:
  RoadChangeScenario(const pnc::ScenarioConfig& config,
                     std::shared_ptr<PlanningInternal>& internal)
      : Scenario(config, internal) {}
  
  std::unique_ptr<Stage> CreateStage(
      const pnc::StageConfig& stage_config, 
      std::shared_ptr<PlanningInternal>& internal) override;
};

} // namespace planning
} // namespace deepway
