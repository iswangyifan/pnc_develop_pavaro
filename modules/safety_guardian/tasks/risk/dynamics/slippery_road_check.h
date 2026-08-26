/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_RISK_DYNAMICS_SLIPPERY_ROAD_CHECK_H_
#define SAFETY_GUARDIAN_TASKS_RISK_DYNAMICS_SLIPPERY_ROAD_CHECK_H_

#include <cstddef>

#include "common/config/safety_guardian_config.h"
#include "common/types/ego_state.h"
#include "tasks/risk/dynamics/dynamics_monitor_check.h"

namespace deepway {
namespace safety_guardian {

class SlipperyRoadCheck {
 public:
  SlipperyRoadCheck() = default;

  void Reset();
  DynamicsMonitorCheckResult Check(const ChassisState& chassis_state,
                                   const DynamicsMonitorConfig& config);

 private:
  std::size_t front_left_slip_count_ = 0;
  std::size_t front_right_slip_count_ = 0;
  std::size_t rear_left_slip_count_ = 0;
  std::size_t rear_right_slip_count_ = 0;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_RISK_DYNAMICS_SLIPPERY_ROAD_CHECK_H_
