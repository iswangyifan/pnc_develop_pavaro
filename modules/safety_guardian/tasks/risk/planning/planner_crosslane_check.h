/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_RISK_PLANNING_PLANNER_CROSSLANE_CHECK_H_
#define SAFETY_GUARDIAN_TASKS_RISK_PLANNING_PLANNER_CROSSLANE_CHECK_H_

#include <vector>

#include "common/config/safety_guardian_config.h"
#include "common/world/world_model.h"
#include "tasks/risk/planning/planning_monitor_check.h"

namespace deepway {
namespace safety_guardian {

class PlannerCrosslaneCheck {
 public:
  PlannerCrosslaneCheck() = default;

  void Reset();
  PlanningMonitorCheckResult Check(double timestamp_sec,
                                   const WorldModel& world_model,
                                   const PlanningMonitorConfig& config,
                                   double ego_half_width_m);

 private:
  std::vector<double> cross_lane_history_sec_;
  double continuous_crossing_sec_ = 0.0;
  double last_timestamp_sec_ = 0.0;
  bool has_last_timestamp_ = false;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_RISK_PLANNING_PLANNER_CROSSLANE_CHECK_H_
