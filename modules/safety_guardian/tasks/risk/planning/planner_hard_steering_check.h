/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_RISK_PLANNING_PLANNER_HARD_STEERING_CHECK_H_
#define SAFETY_GUARDIAN_TASKS_RISK_PLANNING_PLANNER_HARD_STEERING_CHECK_H_

#include "common/config/safety_guardian_config.h"
#include "common/types/ego_state.h"
#include "tasks/risk/planning/planning_monitor_check.h"

namespace deepway {
namespace safety_guardian {

class PlannerHardSteeringCheck {
 public:
  PlannerHardSteeringCheck() = default;

  void Reset();
  PlanningMonitorCheckResult Check(double timestamp_sec,
                                   const EgoState& ego_state,
                                   const ChassisState& chassis_state,
                                   const PlanningMonitorConfig& config);

 private:
  double continuous_risk_sec_ = 0.0;
  double last_timestamp_sec_ = 0.0;
  bool has_last_timestamp_ = false;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_RISK_PLANNING_PLANNER_HARD_STEERING_CHECK_H_
