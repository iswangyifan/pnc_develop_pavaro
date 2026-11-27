/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_RISK_DYNAMICS_INSUFFICIENT_BRAKING_CHECK_H_
#define SAFETY_GUARDIAN_TASKS_RISK_DYNAMICS_INSUFFICIENT_BRAKING_CHECK_H_

#include <cstddef>

#include "common/config/safety_guardian_config.h"
#include "common/types/ego_state.h"
#include "tasks/risk/dynamics/dynamics_monitor_check.h"

namespace deepway {
namespace safety_guardian {

// Insufficient braking (WARNING only): brake tracking of a_cmd vs localization
// longitudinal ax.
class InsufficientBrakingCheck {
 public:
  InsufficientBrakingCheck() = default;

  void Reset();
  DynamicsMonitorCheckResult Check(
      const ChassisState& chassis_state, bool ego_ax_valid,
      double ego_acceleration_mps2, bool control_decelerate_valid,
      double control_decelerate_mps2, bool sg_decelerate_valid,
      double sg_decelerate_mps2, const DynamicsMonitorConfig& config);

 private:
  std::size_t tracking_risk_count_ = 0;
  // Previous frame had braking intent (a_cmd <= intent gate); rising edge
  // starts the tracking grace window.
  bool tracking_had_intent_ = false;
  // Elapsed time in the current intent-onset grace window (seconds).
  double tracking_grace_elapsed_sec_ = 0.0;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_RISK_DYNAMICS_INSUFFICIENT_BRAKING_CHECK_H_
