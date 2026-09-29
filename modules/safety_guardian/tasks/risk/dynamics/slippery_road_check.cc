/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/dynamics/slippery_road_check.h"

#include <algorithm>
#include <cmath>
#include <sstream>

namespace deepway {
namespace safety_guardian {
namespace {

void UpdateSlipCounter(bool valid, double slip_rate, double threshold,
                       std::size_t* counter) {
  if (counter == nullptr) {
    return;
  }
  if (valid && std::isfinite(slip_rate) && slip_rate > threshold) {
    ++(*counter);
  } else {
    *counter = 0;
  }
}

}  // namespace

void SlipperyRoadCheck::Reset() {
  front_left_slip_count_ = 0;
  front_right_slip_count_ = 0;
  rear_left_slip_count_ = 0;
  rear_right_slip_count_ = 0;
}

DynamicsMonitorCheckResult SlipperyRoadCheck::Check(
    const ChassisState& chassis_state, const DynamicsMonitorConfig& config) {
  DynamicsMonitorCheckResult result;
  result.target_id = "slippery_road";
  if (!config.slippery_road_enabled || !chassis_state.valid ||
      !std::isfinite(chassis_state.speed_mps)) {
    result.info = config.slippery_road_enabled ? "skip=invalid_chassis"
                                               : "skip=disabled";
    Reset();
    return result;
  }

  if (chassis_state.speed_mps <= config.slip_rate_min_speed_mps) {
    std::ostringstream stream;
    stream << "skip=low_speed vehicle_speed_mps=" << chassis_state.speed_mps;
    result.info = stream.str();
    Reset();
    return result;
  }
  const double vehicle_speed_kph = chassis_state.speed_mps * 3.6;
  const double denominator = std::max(vehicle_speed_kph, 1.0e-3);
  const double front_left_slip =
      (vehicle_speed_kph - chassis_state.front_left_wheel_speed_kph) /
      denominator;
  const double front_right_slip =
      (vehicle_speed_kph - chassis_state.front_right_wheel_speed_kph) /
      denominator;
  const double rear_left_slip =
      (vehicle_speed_kph - chassis_state.rear_left_wheel_speed_kph) /
      denominator;
  const double rear_right_slip =
      (vehicle_speed_kph - chassis_state.rear_right_wheel_speed_kph) /
      denominator;

  UpdateSlipCounter(chassis_state.front_left_wheel_speed_valid,
                    front_left_slip, config.front_left_slip_rate_threshold,
                    &front_left_slip_count_);
  UpdateSlipCounter(chassis_state.front_right_wheel_speed_valid,
                    front_right_slip, config.front_right_slip_rate_threshold,
                    &front_right_slip_count_);
  UpdateSlipCounter(chassis_state.rear_left_wheel_speed_valid, rear_left_slip,
                    config.rear_left_slip_rate_threshold,
                    &rear_left_slip_count_);
  UpdateSlipCounter(chassis_state.rear_right_wheel_speed_valid,
                    rear_right_slip, config.rear_right_slip_rate_threshold,
                    &rear_right_slip_count_);

  const bool front_left_trigger =
      front_left_slip_count_ > config.front_left_slip_count_threshold;
  const bool front_right_trigger =
      front_right_slip_count_ > config.front_right_slip_count_threshold;
  std::ostringstream info;
  info << "vehicle_speed_kph=" << vehicle_speed_kph
       << " fl_slip=" << front_left_slip << " fr_slip=" << front_right_slip
       << " rl_slip=" << rear_left_slip << " rr_slip=" << rear_right_slip
       << " fl_cnt=" << front_left_slip_count_
       << " fr_cnt=" << front_right_slip_count_
       << " rl_cnt=" << rear_left_slip_count_
       << " rr_cnt=" << rear_right_slip_count_;
  result.info = info.str();
  if (!front_left_trigger && !front_right_trigger) {
    return result;
  }

  result.triggered = true;
  result.code = "SLIPPERY_ROAD";
  result.metric_name = "max_front_wheel_slip_rate";
  result.metric = std::max(front_left_slip, front_right_slip);
  result.metric_unit = "ratio";
  result.reason = result.info;
  return result;
}

}  // namespace safety_guardian
}  // namespace deepway
