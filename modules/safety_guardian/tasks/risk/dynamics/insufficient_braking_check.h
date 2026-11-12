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

// A∨C∨D insufficient braking (WARNING only):
//   A: brake tracking (a_cmd vs localization longitudinal ax)
//   C: only when (control_clamped - ebs) / control_clamped > ratio
//      (ebs much lighter); reverse gap does not alert; skip if either
//      mass is 0; re-alert once per mass_diff_alarm_interval_sec while
//      the ratio stays high
//   D: chassis ebs_fault
class InsufficientBrakingCheck {
 public:
  InsufficientBrakingCheck() = default;

  void Reset();
  DynamicsMonitorCheckResult Check(
      const ChassisState& chassis_state, bool ego_ax_valid,
      double ego_acceleration_mps2, double control_mass_kg, bool control_valid,
      bool control_decelerate_valid, double control_decelerate_mps2,
      bool sg_decelerate_valid, double sg_decelerate_mps2,
      const DynamicsMonitorConfig& config);

 private:
  bool mass_warmup_done_ = false;
  std::size_t mass_warmup_count_ = 0;
  std::size_t tracking_risk_count_ = 0;
  std::size_t mass_risk_count_ = 0;
  // Remaining suppress window after a C mass_diff alert (seconds).
  double mass_alarm_cooldown_sec_ = 0.0;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_RISK_DYNAMICS_INSUFFICIENT_BRAKING_CHECK_H_
