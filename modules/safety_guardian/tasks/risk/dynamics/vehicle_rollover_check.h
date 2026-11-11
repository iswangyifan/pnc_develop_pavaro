/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_RISK_DYNAMICS_VEHICLE_ROLLOVER_CHECK_H_
#define SAFETY_GUARDIAN_TASKS_RISK_DYNAMICS_VEHICLE_ROLLOVER_CHECK_H_

#include <cstddef>

#include "common/config/safety_guardian_config.h"
#include "common/debug/dynamics_monitor_debug.h"
#include "common/types/ego_state.h"
#include "tasks/risk/dynamics/dynamics_monitor_check.h"
#include "tasks/risk/dynamics/dynamics_monitor_util.h"

namespace deepway {
namespace safety_guardian {

class VehicleRolloverCheck {
 public:
  VehicleRolloverCheck() = default;

  void Reset();
  // Prefer control mass when valid; else EBS mass; else empty-load CoM height.
  DynamicsMonitorCheckResult Check(
      double timestamp_sec, const EgoState& ego_state, bool control_valid,
      double control_mass_kg, double ebs_mass_kg,
      const DynamicsMonitorConfig& config,
      DynamicsRolloverExtrasDebug* extras = nullptr);

 private:
  double continuous_risk_sec_ = 0.0;
  std::size_t consecutive_hit_frames_ = 0;
  DynamicsFrameClock clock_;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_RISK_DYNAMICS_VEHICLE_ROLLOVER_CHECK_H_
