/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_SCENARIOS_EMERGENCY_PULL_OVER_EMERGENCY_PULL_OVER_SCENARIO_H_
#define PLANNING_SCENARIOS_EMERGENCY_PULL_OVER_EMERGENCY_PULL_OVER_SCENARIO_H_

#include "scenarios/scenario.h"

namespace deepway {
namespace planning {

class EmergencyPullOverScenario : public Scenario {
 public:
  EmergencyPullOverScenario(const pnc::ScenarioConfig& config,
                     std::shared_ptr<PlanningInternal>& internal)
      : Scenario(config, internal) {}
  
  std::unique_ptr<Stage> CreateStage(
      const pnc::StageConfig& stage_config, 
      std::shared_ptr<PlanningInternal>& internal) override;

  // 自车偏离当前车道太远或驶出道路时用领航车线，否则用当前车道
  static std::shared_ptr<ReferenceLineInfo> SelectReferenceLineInfo(
      Frame* const frame);

  // 自车离参考线超 3.5 m，或牵引车超出道路边界
  static bool IsEgoOffReferenceLine(
      const ReferenceLineInfo& reference_line_info, const Frame& frame);
};

} // namespace planning
} // namespace deepway

#endif // PLANNING_SCENARIOS_EMERGENCY_PULL_OVER_EMERGENCY_PULL_OVER_SCENARIO_H_