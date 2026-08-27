/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/dynamics/vehicle_drifting_check.h"

#include <cmath>
#include <sstream>

namespace deepway {
namespace safety_guardian {
namespace {

constexpr double kRadToDeg = 180.0 / M_PI;

double DeltaTime(double timestamp_sec, double nominal_period_sec,
                 double max_delta_time_sec, double* last_timestamp_sec,
                 bool* has_last_timestamp) {
  double delta_time_sec = nominal_period_sec;
  if (last_timestamp_sec != nullptr && has_last_timestamp != nullptr &&
      *has_last_timestamp) {
    const double measured_delta = timestamp_sec - *last_timestamp_sec;
    if (std::isfinite(measured_delta) && measured_delta > 0.0 &&
        measured_delta <= max_delta_time_sec) {
      delta_time_sec = measured_delta;
    }
  }
  if (last_timestamp_sec != nullptr) {
    *last_timestamp_sec = timestamp_sec;
  }
  if (has_last_timestamp != nullptr) {
    *has_last_timestamp = true;
  }
  return delta_time_sec;
}

}  // namespace

void VehicleDriftingCheck::Reset() {
  continuous_risk_sec_ = 0.0;
  last_timestamp_sec_ = 0.0;
  has_last_timestamp_ = false;
}

DynamicsMonitorCheckResult VehicleDriftingCheck::Check(
    double timestamp_sec, const EgoState& ego_state,
    const ChassisState& chassis_state,
    const DynamicsMonitorConfig& config) {
  DynamicsMonitorCheckResult result;
  result.target_id = "vehicle_drifting";
  if (!config.vehicle_drifting_enabled || !ego_state.valid ||
      !chassis_state.valid) {
    continuous_risk_sec_ = 0.0;
    return result;
  }

  if (ego_state.speed_mps * 3.6 <= config.drifting_speed_threshold_kph ||
      std::fabs(ego_state.lateral_acceleration_mps2) <
          config.drifting_lat_accel_gate_mps2 ||
      !chassis_state.steer_angle_valid ||
      !std::isfinite(chassis_state.steer_angle_rad) ||
      !std::isfinite(ego_state.yaw_rate)) {
    continuous_risk_sec_ = 0.0;
    return result;
  }

  if (chassis_state.steer_angle_speed_valid &&
      std::fabs(chassis_state.steer_angle_speed_radps) * kRadToDeg >
          config.drifting_max_steer_rate_degps) {
    continuous_risk_sec_ = 0.0;
    return result;
  }

  const double delta_time_sec =
      DeltaTime(timestamp_sec, config.dynamics_nominal_period_sec,
                config.dynamics_max_delta_time_sec, &last_timestamp_sec_,
                &has_last_timestamp_);
  const double front_delta =
      chassis_state.steer_angle_rad / config.drifting_steer_ratio;
  const double yaw_rate_reference =
      ego_state.speed_mps * front_delta /
      (config.drifting_wheel_base_m *
       (1.0 + config.drifting_understeer_coefficient *
                  ego_state.speed_mps * ego_state.speed_mps));
  const double yaw_rate_error = ego_state.yaw_rate - yaw_rate_reference;
  if (yaw_rate_error > config.vehicle_yaw_rate_threshold) {
    continuous_risk_sec_ += delta_time_sec;
  } else {
    continuous_risk_sec_ = 0.0;
  }

  if (continuous_risk_sec_ > config.vehicle_drifting_timer_sec) {
    result.triggered = true;
    result.code = "VEHICLE_DRIFTING";
    result.metric_name = "yaw_rate_error";
    result.metric = yaw_rate_error;
    result.metric_unit = "rad/s";
    result.duration_sec = continuous_risk_sec_;
    std::ostringstream stream;
    stream << "dynamics monitor drifting: yaw_rate_error=" << yaw_rate_error
           << " yaw_rate=" << ego_state.yaw_rate
           << " yaw_rate_reference=" << yaw_rate_reference
           << " lateral_accel_mps2=" << ego_state.lateral_acceleration_mps2
           << " continuous_sec=" << continuous_risk_sec_;
    result.reason = stream.str();
  }
  return result;
}

}  // namespace safety_guardian
}  // namespace deepway
