/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/dynamics/vehicle_drifting_check.h"

#include <cmath>
#include <sstream>

namespace deepway {
namespace safety_guardian {
namespace {

bool HasValidDriftingInputs(const EgoState& ego, const ChassisState& chassis,
                            const DynamicsMonitorConfig& config) {
  return chassis.steer_angle_valid &&
         std::isfinite(chassis.steer_angle_rad) &&
         std::isfinite(ego.yaw_rate) &&
         std::isfinite(ego.lateral_acceleration_mps2) &&
         std::isfinite(ego.speed_mps) && config.drifting_steer_ratio > 0.0 &&
         config.drifting_wheel_base_m > 0.0;
}

double BicycleYawRateReference(double speed_mps, double steer_angle_rad,
                               const DynamicsMonitorConfig& config) {
  const double front_delta = steer_angle_rad / config.drifting_steer_ratio;
  const double understeer =
      1.0 +
      config.drifting_understeer_coefficient * speed_mps * speed_mps;
  return speed_mps * front_delta / (config.drifting_wheel_base_m * understeer);
}

bool IsUndersteer(double yaw_rate, double yaw_ref) {
  const bool same_sign = yaw_rate * yaw_ref >= 0.0;
  return same_sign && std::fabs(yaw_rate) + 1.0e-6 < std::fabs(yaw_ref);
}

void FillDriftingExtras(DynamicsDriftingExtrasDebug* extras, double yaw_ref,
                        double yaw_err, bool understeer, bool speed_ok,
                        bool ay_ok, bool steer_rate_ok, bool yaw_err_ok,
                        double continuous_sec) {
  if (extras == nullptr) {
    return;
  }
  extras->yaw_ref = yaw_ref;
  extras->yaw_err = yaw_err;
  extras->understeer = understeer;
  extras->speed_ok = speed_ok;
  extras->ay_ok = ay_ok;
  extras->steer_rate_ok = steer_rate_ok;
  extras->yaw_err_ok = yaw_err_ok;
  extras->continuous_sec = continuous_sec;
}

}  // namespace

void VehicleDriftingCheck::Reset() {
  continuous_risk_sec_ = 0.0;
  clock_.Reset();
}

DynamicsMonitorCheckResult VehicleDriftingCheck::Check(
    double timestamp_sec, const EgoState& ego_state,
    const ChassisState& chassis_state, const DynamicsMonitorConfig& config,
    DynamicsDriftingExtrasDebug* extras) {
  DynamicsMonitorCheckResult result;
  result.target_id = "vehicle_drifting";

  if (!config.vehicle_drifting_enabled || !ego_state.valid ||
      !chassis_state.valid) {
    result.info = config.vehicle_drifting_enabled ? "skip=invalid_input"
                                                  : "skip=disabled";
    continuous_risk_sec_ = 0.0;
    FillDriftingExtras(extras, 0.0, 0.0, false, false, false, false, false,
                       0.0);
    return result;
  }
  if (!HasValidDriftingInputs(ego_state, chassis_state, config)) {
    result.info = "skip=invalid_steer_or_yaw";
    continuous_risk_sec_ = 0.0;
    FillDriftingExtras(extras, 0.0, 0.0, false, false, false, false, false,
                       0.0);
    return result;
  }

  const double speed_kph = ego_state.speed_mps * 3.6;
  const bool speed_ok = speed_kph > config.drifting_speed_threshold_kph;
  const bool ay_ok = std::fabs(ego_state.lateral_acceleration_mps2) >
                     config.drifting_lat_accel_gate_mps2;

  const double steer_rate_radps =
      chassis_state.steer_angle_speed_valid
          ? std::fabs(chassis_state.steer_angle_speed_radps)
          : 0.0;
  const bool steer_rate_ok =
      !chassis_state.steer_angle_speed_valid ||
      steer_rate_radps <= config.drifting_max_steer_rate_radps;

  const double yaw_ref = BicycleYawRateReference(
      ego_state.speed_mps, chassis_state.steer_angle_rad, config);
  const double yaw_err = ego_state.yaw_rate - yaw_ref;
  const double abs_err = std::fabs(yaw_err);
  const bool understeer = IsUndersteer(ego_state.yaw_rate, yaw_ref);
  const bool yaw_err_ok =
      abs_err > config.drifting_yaw_rate_threshold && !understeer;
  const bool raw_hit = speed_ok && ay_ok && steer_rate_ok && yaw_err_ok;

  const double dt = clock_.Advance(timestamp_sec, config);
  continuous_risk_sec_ = raw_hit ? continuous_risk_sec_ + dt : 0.0;

  std::ostringstream info;
  info << "speed_ok=" << speed_ok << " ay_ok=" << ay_ok
       << " steer_rate_ok=" << steer_rate_ok
       << " abs_err_ok=" << (abs_err > config.drifting_yaw_rate_threshold)
       << " understeer=" << understeer << " yaw_err_ok=" << yaw_err_ok
       << " spd_kph=" << speed_kph
       << " ay=" << ego_state.lateral_acceleration_mps2
       << " yaw=" << ego_state.yaw_rate << " yaw_ref=" << yaw_ref
       << " yaw_err=" << yaw_err << " abs_err=" << abs_err
       << " steer=" << chassis_state.steer_angle_rad
       << " steer_rate_radps=" << steer_rate_radps
       << " continuous_sec=" << continuous_risk_sec_;
  result.info = info.str();
  FillDriftingExtras(extras, yaw_ref, yaw_err, understeer, speed_ok, ay_ok,
                     steer_rate_ok, yaw_err_ok, continuous_risk_sec_);

  if (continuous_risk_sec_ > config.drifting_timer_sec) {
    FillTriggeredResult(&result, "VEHICLE_DRIFTING", "yaw_rate_error", yaw_err,
                        "rad/s", continuous_risk_sec_);
  }
  return result;
}

}  // namespace safety_guardian
}  // namespace deepway
