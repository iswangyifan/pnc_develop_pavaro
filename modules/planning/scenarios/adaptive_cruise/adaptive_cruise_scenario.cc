/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "scenarios/adaptive_cruise/adaptive_cruise_scenario.h"

#include "scenarios/adaptive_cruise/adaptive_cruise_stage.h"
#include "common/logger/logger.h"

namespace deepway {
namespace planning {

std::unique_ptr<Stage> AdaptiveCruiseScenario::CreateStage(
    const pnc::StageConfig& stage_config, 
    std::shared_ptr<PlanningInternal>& internal) {
  std::unique_ptr<Stage> stage_ptr = nullptr;
  pnc::StageType stage_type = stage_config.stage_type();
  switch (stage_type) {
    case pnc::StageType::ADAPTIVE_CRUISE_STAGE: {
      stage_ptr = std::unique_ptr<Stage>(
          new AdaptiveCruiseStage(stage_config, internal));
      break;
    }
    default: {
      stage_ptr = nullptr;
      break;
    }
  }
  return stage_ptr;
}

}  // namespace planning
}  // namespace deepway