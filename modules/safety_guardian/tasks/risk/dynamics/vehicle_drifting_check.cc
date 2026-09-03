/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/dynamics/vehicle_drifting_check.h"

#include <cmath>
#include <sstream>

namespace deepway {
namespace safety_guardian {
namespace {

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
    result.info = config.vehicle_drifting_enabled ? "skip=invalid_input"
                                                  : "skip=disabled";
    continuous_risk_sec_ = 0.0;
    return result;
  }

  if (!chassis_state.steer_angle_valid ||
      !std::isfinite(chassis_state.steer_angle_rad) ||
      !std::isfinite(ego_state.yaw_rate) ||
      !std::isfinite(ego_state.lateral_acceleration_mps2) ||
      !std::isfinite(ego_state.speed_mps)) {
    result.info = "skip=invalid_steer_or_yaw";
    continuous_risk_sec_ = 0.0;
    return result;
  }

  const double speed_kph = ego_state.speed_mps * 3.6;
  const bool speed_ok = speed_kph > config.drifting_speed_threshold_kph;
  const double abs_ay = std::fabs(ego_state.lateral_acceleration_mps2);
  const bool ay_ok = abs_ay > config.drifting_lat_accel_gate_mps2;

  // Chassis steer_angle_speed is treated as deg/s by EAES / old monitor.
  const double steer_rate_degps =
      chassis_state.steer_angle_speed_valid
          ? std::fabs(chassis_state.steer_angle_speed_radps)
          : 0.0;
  const bool steer_rate_ok =
      !chassis_state.steer_angle_speed_valid ||
      steer_rate_degps <= config.drifting_max_steer_rate_degps;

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
  const double abs_err = std::fabs(yaw_rate_error);
  const bool abs_err_ok = abs_err > config.drifting_yaw_rate_threshold;
  const bool same_sign =
      ego_state.yaw_rate * yaw_rate_reference >= 0.0;
  const bool understeer =
      same_sign &&
      std::fabs(ego_state.yaw_rate) + 1.0e-6 < std::fabs(yaw_rate_reference);
  const bool yaw_err_ok = abs_err_ok && !understeer;
  const bool raw_hit =
      speed_ok && ay_ok && steer_rate_ok && yaw_err_ok;

  if (raw_hit) {
    continuous_risk_sec_ += delta_time_sec;
  } else {
    continuous_risk_sec_ = 0.0;
  }

  std::ostringstream info;
  info << "speed_ok=" << speed_ok << " ay_ok=" << ay_ok
       << " steer_rate_ok=" << steer_rate_ok << " abs_err_ok=" << abs_err_ok
       << " understeer=" << understeer << " yaw_err_ok=" << yaw_err_ok
       << " spd_kph=" << speed_kph << " ay=" << ego_state.lateral_acceleration_mps2
       << " yaw=" << ego_state.yaw_rate << " yaw_ref=" << yaw_rate_reference
       << " yaw_err=" << yaw_rate_error << " abs_err=" << abs_err
       << " steer=" << chassis_state.steer_angle_rad
       << " steer_rate_dps=" << steer_rate_degps
       << " continuous_sec=" << continuous_risk_sec_;
  result.info = info.str();

  if (continuous_risk_sec_ > config.drifting_timer_sec) {
    result.triggered = true;
    result.code = "VEHICLE_DRIFTING";
    result.metric_name = "yaw_rate_error";
    result.metric = yaw_rate_error;
    result.metric_unit = "rad/s";
    result.duration_sec = continuous_risk_sec_;
    result.reason = result.info;
  }
  return result;
}

}  // namespace safety_guardian
}  // namespace deepway
