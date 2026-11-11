/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_RISK_DYNAMICS_SLIPPERY_ROAD_CHECK_H_
#define SAFETY_GUARDIAN_TASKS_RISK_DYNAMICS_SLIPPERY_ROAD_CHECK_H_

#include <array>
#include <cstddef>

#include "common/config/safety_guardian_config.h"
#include "common/debug/dynamics_monitor_debug.h"
#include "common/types/ego_state.h"
#include "tasks/risk/dynamics/dynamics_monitor_check.h"
#include "tasks/risk/dynamics/dynamics_monitor_util.h"

namespace deepway {
namespace safety_guardian {

class SlipperyRoadCheck {
 public:
  static constexpr std::size_t kWheelCount = 4;

  SlipperyRoadCheck() = default;

  void Reset();
  DynamicsMonitorCheckResult Check(
      double timestamp_sec, const ChassisState& chassis_state,
      const DynamicsMonitorConfig& config,
      DynamicsSlipperyExtrasDebug* extras = nullptr);

 private:
  void ClearSlipCounts();

  std::array<std::size_t, kWheelCount> slip_counts_{};
  double wiper_high_speed_sec_ = 0.0;
  DynamicsFrameClock clock_;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_RISK_DYNAMICS_SLIPPERY_ROAD_CHECK_H_
