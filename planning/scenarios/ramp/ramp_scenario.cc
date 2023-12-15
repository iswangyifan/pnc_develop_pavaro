/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "planning/scenarios/ramp/ramp_scenario.h"

#include "planning/scenarios/ramp/ramp_stage.h"
#include "common/logger/logger.h"

namespace deepway {
namespace planning {

std::unique_ptr<Stage> RampScenario::CreateStage(
    const pnc::StageConfig& stage_config, 
    std::shared_ptr<PlanningInternal>& internal) {
  std::unique_ptr<Stage> stage_ptr = nullptr;
  pnc::StageType stage_type = stage_config.stage_type();
  switch (stage_type) {
    case pnc::StageType::RAMP_DEFAULT_STAGE: {
      stage_ptr = std::unique_ptr<Stage>(new RampStage(stage_config, internal));
      break;
    }
    default: {
      stage_ptr = nullptr;
      break;
    }
  }
  return stage_ptr;
}

} // namespace planning
} // namespace deepway