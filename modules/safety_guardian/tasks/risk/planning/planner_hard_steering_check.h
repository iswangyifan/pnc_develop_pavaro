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

// Path curvature used to explain curve tracking and to widen the rate cap.
struct HardSteeringContext {
  double path_kappa = 0.0;
  bool path_kappa_valid = false;
  double wheelbase_m = 5.0;
  double steering_ratio = 18.0;
};

class PlannerHardSteeringCheck {
 public:
  PlannerHardSteeringCheck() = default;

  void Reset();
  // speed_mps is chassis speed when chassis is present, else localization.
  PlanningMonitorCheckResult Check(double timestamp_sec, double speed_mps,
                                   const ChassisState& chassis_state,
                                   const PlanningMonitorConfig& config,
                                   const HardSteeringContext* context);

 private:
  double angle_continuous_sec_ = 0.0;
  double rate_continuous_sec_ = 0.0;
  double last_timestamp_sec_ = 0.0;
  bool has_last_timestamp_ = false;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_RISK_PLANNING_PLANNER_HARD_STEERING_CHECK_H_
