/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_SCENARIOS_SCENARIO_MANAGER_H_
#define PLANNING_SCENARIOS_SCENARIO_MANAGER_H_

#include <memory>
#include <string>
#include <unordered_map>

#include "scenarios/scenario.h"
#include "common/frame/frame.h"
#include "common/planning_internal/planning_internal.h"
#include "scenario_config.pb.h"


namespace deepway {
namespace planning {

class ScenarioManager {
 public:
  ScenarioManager() = default;

  ~ScenarioManager() = default;

  virtual bool Init(
      const std::shared_ptr<PlanningInternal>& interval);

  virtual void Update(const Frame* frame);

  Scenario* current_scenario() {
    return current_scenario_.get();
  }
  
 protected:
  void UpdatePlanningInternal(
      const pnc::ScenarioType& scenario_type);

  // 靠边已到 APPROACH/STANDBY，MRM 升级也继续停完，不切急停回车道中心
  bool IsPullOverStopping() const;

 protected:
  pnc::ScenarioType default_scenario_type_;
  std::unique_ptr<Scenario> current_scenario_;
  std::shared_ptr<PlanningInternal> internal_;
  const Frame* frame_ = nullptr;
};

} // namespace planning
} // namespace deepway

#endif // PLANNING_SCENARIOS_SCENARIO_MANAGER_H_