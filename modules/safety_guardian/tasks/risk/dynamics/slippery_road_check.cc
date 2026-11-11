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

enum WheelCorner : std::size_t {
  kFrontLeft = 0,
  kFrontRight = 1,
  kRearLeft = 2,
  kRearRight = 3,
};

struct WheelSample {
  bool valid = false;
  double speed_kph = 0.0;
  double rate_threshold = 0.0;
  std::size_t count_threshold = 0;
};

struct SlipGate {
  double rate = 0.0;
  std::size_t count = 0;
};

SlipGate ActiveSlipGate(bool wiper_boost, double nominal_rate,
                        std::size_t nominal_count,
                        const DynamicsMonitorConfig& config) {
  if (wiper_boost) {
    return {config.slippery_boost_slip_rate_threshold,
            config.slippery_boost_slip_count_threshold};
  }
  return {nominal_rate, nominal_count};
}

// Proto wheel valid bits are often unset even when speeds are populated.
// Treat a finite speed reading as usable so lockup (0 kph) still counts.
bool WheelSpeedUsable(bool flag_valid, double speed_kph) {
  return flag_valid || std::isfinite(speed_kph);
}

void UpdateAbsSlipCount(bool usable, double slip_rate, double threshold,
                        std::size_t* counter) {
  if (counter == nullptr) {
    return;
  }
  if (usable && std::isfinite(slip_rate) && std::fabs(slip_rate) > threshold) {
    ++(*counter);
  } else {
    *counter = 0;
  }
}

void FillSlipperyExtras(DynamicsSlipperyExtrasDebug* extras,
                        double vehicle_speed_kph, const double slips[4],
                        const std::array<std::size_t, 4>& counts,
                        double rate_thr, std::size_t count_thr,
                        bool wiper_boost, double wiper_high_sec) {
  if (extras == nullptr) {
    return;
  }
  extras->vehicle_speed_kph = vehicle_speed_kph;
  extras->fl_slip = slips[kFrontLeft];
  extras->fr_slip = slips[kFrontRight];
  extras->rl_slip = slips[kRearLeft];
  extras->rr_slip = slips[kRearRight];
  extras->fl_cnt = counts[kFrontLeft];
  extras->fr_cnt = counts[kFrontRight];
  extras->rl_cnt = counts[kRearLeft];
  extras->rr_cnt = counts[kRearRight];
  extras->rate_thr = rate_thr;
  extras->count_thr = count_thr;
  extras->wiper_boost = wiper_boost;
  extras->wiper_high_sec = wiper_high_sec;
}

}  // namespace

void SlipperyRoadCheck::ClearSlipCounts() { slip_counts_.fill(0); }

void SlipperyRoadCheck::Reset() {
  ClearSlipCounts();
  wiper_high_speed_sec_ = 0.0;
  clock_.Reset();
}

DynamicsMonitorCheckResult SlipperyRoadCheck::Check(
    double timestamp_sec, const ChassisState& chassis_state,
    const DynamicsMonitorConfig& config,
    DynamicsSlipperyExtrasDebug* extras) {
  DynamicsMonitorCheckResult result;
  result.target_id = "slippery_road";
  const double zero_slips[kWheelCount] = {};

  if (!config.slippery_road_enabled || !chassis_state.valid ||
      !std::isfinite(chassis_state.speed_mps)) {
    result.info = config.slippery_road_enabled ? "skip=invalid_chassis"
                                               : "skip=disabled";
    Reset();
    FillSlipperyExtras(extras, 0.0, zero_slips, slip_counts_, 0.0, 0, false,
                       0.0);
    return result;
  }

  const double dt = clock_.Advance(timestamp_sec, config);
  const bool wiper_high =
      chassis_state.wiper_valid &&
      chassis_state.wiper == config.slippery_wiper_status_code;
  wiper_high_speed_sec_ = wiper_high ? wiper_high_speed_sec_ + dt : 0.0;
  const bool wiper_boost =
      wiper_high_speed_sec_ >= config.slippery_wiper_boost_hold_sec &&
      config.slippery_wiper_boost_hold_sec >= 0.0;

  if (chassis_state.speed_mps <= config.slip_rate_min_speed_mps) {
    std::ostringstream info;
    info << "skip=low_speed vehicle_speed_mps=" << chassis_state.speed_mps
         << " wiper_boost=" << Yn(wiper_boost);
    result.info = info.str();
    ClearSlipCounts();
    FillSlipperyExtras(extras, chassis_state.speed_mps * 3.6, zero_slips,
                       slip_counts_, 0.0, 0, wiper_boost, wiper_high_speed_sec_);
    return result;
  }

  const SlipGate gate =
      ActiveSlipGate(wiper_boost, config.slip_rate_threshold,
                     config.slip_count_threshold, config);

  const WheelSample wheels[kWheelCount] = {
      {WheelSpeedUsable(chassis_state.front_left_wheel_speed_valid,
                        chassis_state.front_left_wheel_speed_kph),
       chassis_state.front_left_wheel_speed_kph, gate.rate, gate.count},
      {WheelSpeedUsable(chassis_state.front_right_wheel_speed_valid,
                        chassis_state.front_right_wheel_speed_kph),
       chassis_state.front_right_wheel_speed_kph, gate.rate, gate.count},
      {WheelSpeedUsable(chassis_state.rear_left_wheel_speed_valid,
                        chassis_state.rear_left_wheel_speed_kph),
       chassis_state.rear_left_wheel_speed_kph, gate.rate, gate.count},
      {WheelSpeedUsable(chassis_state.rear_right_wheel_speed_valid,
                        chassis_state.rear_right_wheel_speed_kph),
       chassis_state.rear_right_wheel_speed_kph, gate.rate, gate.count},
  };

  const double vehicle_speed_kph = chassis_state.speed_mps * 3.6;
  const double denom = std::max(vehicle_speed_kph, 1.0e-3);
  double slips[kWheelCount] = {};
  bool any_triggered = false;
  double max_abs_slip = 0.0;

  for (std::size_t i = 0; i < kWheelCount; ++i) {
    slips[i] = (vehicle_speed_kph - wheels[i].speed_kph) / denom;
    UpdateAbsSlipCount(wheels[i].valid, slips[i], wheels[i].rate_threshold,
                       &slip_counts_[i]);
    any_triggered =
        any_triggered || (slip_counts_[i] > wheels[i].count_threshold);
    max_abs_slip = std::max(max_abs_slip, std::fabs(slips[i]));
  }

  std::ostringstream info;
  info << "vehicle_speed_kph=" << vehicle_speed_kph
       << " fl_slip=" << slips[kFrontLeft] << " fr_slip=" << slips[kFrontRight]
       << " rl_slip=" << slips[kRearLeft] << " rr_slip=" << slips[kRearRight]
       << " fl_cnt=" << slip_counts_[kFrontLeft]
       << " fr_cnt=" << slip_counts_[kFrontRight]
       << " rl_cnt=" << slip_counts_[kRearLeft]
       << " rr_cnt=" << slip_counts_[kRearRight] << " rate_thr=" << gate.rate
       << " count_thr=" << gate.count << " wiper=" << chassis_state.wiper
       << " wiper_valid=" << Yn(chassis_state.wiper_valid)
       << " wiper_high_sec=" << wiper_high_speed_sec_
       << " wiper_boost=" << Yn(wiper_boost);
  result.info = info.str();
  FillSlipperyExtras(extras, vehicle_speed_kph, slips, slip_counts_, gate.rate,
                     gate.count, wiper_boost, wiper_high_speed_sec_);

  if (any_triggered) {
    FillTriggeredResult(&result, "SLIPPERY_ROAD", "max_abs_wheel_slip_rate",
                        max_abs_slip, "ratio", 0.0);
  }
  return result;
}

}  // namespace safety_guardian
}  // namespace deepway
