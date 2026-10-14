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
  // Predict future road departure from the yaw-rate predicted trajectory.
  // For each future sample the body corners (tractor, plus trailer on the
  // matching lateral side) are tested against physical lane boundaries
  // (ROAD_BOUNDARY / CURB / GUARDRAIL lane lines). OCC guardrail
  // (type=3/sub_type=28) polylines are only consulted when
  // config.road_departure_predicted_occ_guardrail_enabled is true (default
  // off, to avoid OCC-noise-driven ELKA). Freespace is intentionally NOT
  // used here.
  // Reports the earliest TTC where departure is detected, together with the
  // detector that fired ("predicted_lane_boundary" or
  // "predicted_occ_guardrail").
  bool EvaluatePredictedDeparture(const Frame& frame,
                                  const PlanningMonitorConfig& config,
                                  double ego_half_width_m, std::string* side,
                                  double* exceed_m, double* ttc_sec,
                                  std::string* source) const;

  std::size_t consecutive_hit_frames_ = 0;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_RISK_PLANNING_PLANNER_ROAD_DEPARTURE_CHECK_H_
