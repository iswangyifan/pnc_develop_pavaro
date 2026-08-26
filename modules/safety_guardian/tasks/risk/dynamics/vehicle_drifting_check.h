/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_RISK_DYNAMICS_VEHICLE_DRIFTING_CHECK_H_
#define SAFETY_GUARDIAN_TASKS_RISK_DYNAMICS_VEHICLE_DRIFTING_CHECK_H_

#include "common/config/safety_guardian_config.h"
#include "common/types/ego_state.h"
#include "tasks/risk/dynamics/dynamics_monitor_check.h"

namespace deepway {
namespace safety_guardian {

class VehicleDriftingCheck {
 public:
  VehicleDriftingCheck() = default;

  void Reset();
  DynamicsMonitorCheckResult Check(double timestamp_sec,
                                   const EgoState& ego_state,
                                   const ChassisState& chassis_state,
                                   const DynamicsMonitorConfig& config);

 private:
  double continuous_risk_sec_ = 0.0;
  double last_timestamp_sec_ = 0.0;
  bool has_last_timestamp_ = false;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_RISK_DYNAMICS_VEHICLE_DRIFTING_CHECK_H_
