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

class InsufficientBrakingCheck {
 public:
  InsufficientBrakingCheck() = default;

  void Reset();
  DynamicsMonitorCheckResult Check(const ChassisState& chassis_state,
                                   double control_mass_kg, bool control_valid,
                                   const DynamicsMonitorConfig& config);

 private:
  bool warmup_done_ = false;
  std::size_t warmup_count_ = 0;
  std::size_t risk_count_ = 0;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_RISK_DYNAMICS_INSUFFICIENT_BRAKING_CHECK_H_
