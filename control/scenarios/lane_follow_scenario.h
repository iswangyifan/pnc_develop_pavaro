/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef CONTROL_SCENARIOS_LANE_FOLLOW_SCENARIO_H_
#define CONTROL_SCENARIOS_LANE_FOLLOW_SCENARIO_H_

#include "common/logger/logger.h"
#include "control/scenarios/scenario.h"


namespace deepway {
namespace control {

class LaneFollowScenario : public Scenario {
 public:
  LaneFollowScenario(const pnc::ScenarioConfig& config,
                     const std::shared_ptr<DependencyInjector>& injector)
      : Scenario(config, injector) {
    // AINFO << "LaneFollowScenario : public Scenario";
  }

  bool Process(const LocalView& local_view, ControlCommand* cmd) override;
  bool Reset() override;
};

}  // namespace control
}  // namespace deepway

#endif  // CONTROL_SCENARIOS_LANE_FOLLOW_SCENARIO_H_