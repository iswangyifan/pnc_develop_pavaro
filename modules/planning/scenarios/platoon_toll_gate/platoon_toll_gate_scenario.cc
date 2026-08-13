/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "scenarios/platoon_toll_gate/platoon_toll_gate_scenario.h"

#include "scenarios/platoon_toll_gate/toll_gate_creep_stage.h"
#include "scenarios/platoon_toll_gate/toll_gate_stop_stage.h"
#include "common/logger.h"

namespace deepway {
namespace planning {

PlatoonTollGateScenario::PlatoonTollGateScenario(
    const pnc::ScenarioConfig& config,
    std::shared_ptr<PlanningInternal>& internal)
    : Scenario(config, internal) {
  // 进入收费站场景时清空上一个收费站遗留的停车墙位置与通行状态
  internal_->mutable_planning_status()->clear_platoon_toll_gate_status();
}

std::unique_ptr<Stage> PlatoonTollGateScenario::CreateStage(
    const pnc::StageConfig& stage_config, 
    std::shared_ptr<PlanningInternal>& internal) {
  std::unique_ptr<Stage> stage_ptr = nullptr;
  pnc::StageType stage_type = stage_config.stage_type();
  switch (stage_type) {
    case pnc::StageType::TOLL_GATE_CREEP_STAGE: {
      stage_ptr = std::unique_ptr<Stage>(
          new TollGateCreepStage(stage_config, internal));
      break;
    }
    case pnc::StageType::TOLL_GATE_STOP_STAGE: {
      stage_ptr = std::unique_ptr<Stage>(
          new TollGateStopStage(stage_config, internal));
      break;
    }
    default: {
      stage_ptr = nullptr;
      break;
    }
  }
  if (stage_ptr) {
    stage_ptr->SetScenarioConfig(&config_);
  }
  return stage_ptr;
}

} // namespace planning
} // namespace deepway