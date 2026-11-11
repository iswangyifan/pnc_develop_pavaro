/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_RISK_DYNAMICS_VEHICLE_DRIFTING_CHECK_H_
#define SAFETY_GUARDIAN_TASKS_RISK_DYNAMICS_VEHICLE_DRIFTING_CHECK_H_

#include "common/config/safety_guardian_config.h"
#include "common/debug/dynamics_monitor_debug.h"
#include "common/types/ego_state.h"
#include "tasks/risk/dynamics/dynamics_monitor_check.h"
#include "tasks/risk/dynamics/dynamics_monitor_util.h"

namespace deepway {
namespace safety_guardian {

class VehicleDriftingCheck {
 public:
  VehicleDriftingCheck() = default;

  void Reset();
  DynamicsMonitorCheckResult Check(
      double timestamp_sec, const EgoState& ego_state,
      const ChassisState& chassis_state, const DynamicsMonitorConfig& config,
      DynamicsDriftingExtrasDebug* extras = nullptr);

 private:
  double continuous_risk_sec_ = 0.0;
  DynamicsFrameClock clock_;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_RISK_DYNAMICS_VEHICLE_DRIFTING_CHECK_H_
