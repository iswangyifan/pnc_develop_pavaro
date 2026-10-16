/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_RISK_PLANNING_PLANNER_SWAY_CHECK_H_
#define SAFETY_GUARDIAN_TASKS_RISK_PLANNING_PLANNER_SWAY_CHECK_H_

#include <deque>
#include <vector>

#include "common/config/safety_guardian_config.h"
#include "common/types/ego_state.h"
#include "tasks/risk/planning/planning_monitor_check.h"

namespace deepway {
namespace safety_guardian {

// Optional per-frame context for sway gates (intent / curvature).
struct PlannerSwayContext {
  // Lane-change prepare/active or exclusive turn signal → clear & suppress.
  bool lane_change_intent_active = false;
  // Path curvature near ego (1/m). NaN if unknown.
  double path_kappa = 0.0;
  bool path_kappa_valid = false;
  double wheelbase_m = 5.0;
  double steering_ratio = 18.0;
};

// Detects ego sway as repeated left/right handwheel half-cycles with soft
// filtered-ay confirmation, peak-to-peak amplitude, and curve suppress.
class PlannerSwayCheck {
 public:
  PlannerSwayCheck() = default;

  void Reset();
  PlanningMonitorCheckResult Check(
      double timestamp_sec, const ChassisState& chassis_state,
      const PlanningMonitorConfig& config,
      const EgoState* ego_state = nullptr,
      const PlannerSwayContext* context = nullptr);

 private:
  void ClearCountingState();

  struct SwayEvent {
    double timestamp_sec = 0.0;
  };

  struct SteerSample {
    double timestamp_sec = 0.0;
    double steer_angle_deg = 0.0;
  };

  std::vector<SwayEvent> sway_events_;
  std::deque<SteerSample> steer_samples_;
  double last_left_exceed_time_sec_ = 0.0;
  double last_right_exceed_time_sec_ = 0.0;
  int current_sway_state_ = 0;
  double filtered_ay_mps2_ = 0.0;
  bool has_filtered_ay_ = false;
  // After |steer| > reset threshold: ignore half-cycles until this time.
  double suppress_until_sec_ = 0.0;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_RISK_PLANNING_PLANNER_SWAY_CHECK_H_
