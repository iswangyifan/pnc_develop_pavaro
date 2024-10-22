/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "scenarios/platoon/platoon_scenario.h"

#include "scenarios/platoon/platoon_follow_stage.h"
#include "scenarios/platoon/platoon_autonomous_follow_stage.h"
#include "common/logger/logger.h"

namespace deepway {
namespace planning {

std::unique_ptr<Stage> PlatoonScenario::CreateStage(
    const pnc::StageConfig& stage_config, 
    std::shared_ptr<PlanningInternal>& internal) {
  std::unique_ptr<Stage> stage_ptr = nullptr;
  pnc::StageType stage_type = stage_config.stage_type();
  switch (stage_type) {
    case pnc::StageType::PLATOON_FOLLOW_STAGE: {
      stage_ptr = std::unique_ptr<Stage>(
          new PlatoonFollowStage(stage_config, internal));
      break;
    }
    case pnc::StageType::PLATOON_AUTONOMOUS_FOLLOW_STAGE: {
      stage_ptr = std::unique_ptr<Stage>(
          new PlatoonAutonomousFollowStage(stage_config, internal));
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