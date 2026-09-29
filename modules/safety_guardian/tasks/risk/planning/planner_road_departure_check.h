/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_RISK_PLANNING_PLANNER_ROAD_DEPARTURE_CHECK_H_
#define SAFETY_GUARDIAN_TASKS_RISK_PLANNING_PLANNER_ROAD_DEPARTURE_CHECK_H_

#include <cstddef>

#include "common/config/safety_guardian_config.h"
#include "common/frame/frame.h"
#include "tasks/risk/planning/planning_monitor_check.h"

namespace deepway {
namespace safety_guardian {

class PlannerRoadDepartureCheck {
 public:
  PlannerRoadDepartureCheck() = default;

  void Reset();
  PlanningMonitorCheckResult Check(const Frame& frame,
                                   const PlanningMonitorConfig& config,
                                   double ego_half_width_m);

 private:
  bool EvaluateLaneBoundary(const Frame& frame,
                            const PlanningMonitorConfig& config,
                            double ego_half_width_m, std::string* side,
                            double* exceed_m) const;
  bool EvaluateFreespace(const Frame& frame,
                         const PlanningMonitorConfig& config,
                         double ego_half_width_m, std::string* side,
                         double* exceed_m) const;
  bool EvaluateOccGuardrail(const Frame& frame,
                            const PlanningMonitorConfig& config,
                            double ego_half_width_m, std::string* side,
                            double* exceed_m) const;

  std::size_t consecutive_hit_frames_ = 0;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_RISK_PLANNING_PLANNER_ROAD_DEPARTURE_CHECK_H_
