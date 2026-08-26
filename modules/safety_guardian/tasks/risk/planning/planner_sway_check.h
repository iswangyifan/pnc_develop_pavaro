/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_RISK_PLANNING_PLANNER_SWAY_CHECK_H_
#define SAFETY_GUARDIAN_TASKS_RISK_PLANNING_PLANNER_SWAY_CHECK_H_

#include <vector>

#include "common/config/safety_guardian_config.h"
#include "common/types/ego_state.h"
#include "tasks/risk/planning/planning_monitor_check.h"

namespace deepway {
namespace safety_guardian {

class PlannerSwayCheck {
 public:
  PlannerSwayCheck() = default;

  void Reset();
  PlanningMonitorCheckResult Check(double timestamp_sec,
                                   const ChassisState& chassis_state,
                                   const PlanningMonitorConfig& config);

 private:
  bool KeepActiveWithHold(bool is_active, double timestamp_sec);

  struct SwayEvent {
    double timestamp_sec = 0.0;
  };

  std::vector<SwayEvent> sway_events_;
  double last_left_exceed_time_sec_ = 0.0;
  double last_right_exceed_time_sec_ = 0.0;
  int current_sway_state_ = 0;
  double active_sway_start_time_ms_ = 0.0;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_RISK_PLANNING_PLANNER_SWAY_CHECK_H_
