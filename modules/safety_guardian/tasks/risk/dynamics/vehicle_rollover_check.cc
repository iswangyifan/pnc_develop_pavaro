/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/dynamics/vehicle_rollover_check.h"

#include <algorithm>
#include <cmath>
#include <sstream>

#include "common/logger.h"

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

// Quasi-static load transfer ratio: |LTR|->1 means one-side unload / rollover.
double LoadTransferRatio(const EgoState& ego_state,
                         const DynamicsMonitorConfig& config) {
  if (config.rollover_track_width_m <= 0.0 || config.gravity_mps2 <= 0.0) {
    return 0.0;
  }
  return 2.0 * ego_state.lateral_acceleration_mps2 *
         config.rollover_center_of_mass_height_m /
         (config.rollover_track_width_m * config.gravity_mps2);
}

bool IsTurningWithLargeLatAccel(const EgoState& ego_state,
                                const DynamicsMonitorConfig& config) {
  if (!std::isfinite(ego_state.yaw_rate) ||
      !std::isfinite(ego_state.speed_mps) ||
      !std::isfinite(ego_state.lateral_acceleration_mps2)) {
    return false;
  }
  if (std::fabs(ego_state.speed_mps) < config.rollover_warning_min_speed_mps) {
    return false;
  }
  if (std::fabs(ego_state.yaw_rate) <
      config.rollover_warning_min_yaw_rate_radps) {
    return false;
  }
  return std::fabs(ego_state.lateral_acceleration_mps2) >
         config.rollover_warning_lat_accel_mps2;
}

}  // namespace

void VehicleRolloverCheck::Reset() {
  continuous_risk_sec_ = 0.0;
  last_timestamp_sec_ = 0.0;
  has_last_timestamp_ = false;
  consecutive_warning_frames_ = 0;
}

DynamicsMonitorCheckResult VehicleRolloverCheck::Check(
    double timestamp_sec, const EgoState& ego_state,
    const DynamicsMonitorConfig& config) {
  DynamicsMonitorCheckResult result;
  result.target_id = "vehicle_rollover";
  if (!ego_state.valid || !std::isfinite(ego_state.lateral_acceleration_mps2)) {
    continuous_risk_sec_ = 0.0;
    consecutive_warning_frames_ = 0;
    return result;
  }

  const double ltr = LoadTransferRatio(ego_state, config);

  if (config.rollover_warning_enabled) {
    const bool raw_hit = IsTurningWithLargeLatAccel(ego_state, config);
    const std::size_t required = std::max<std::size_t>(
        1, config.rollover_warning_consecutive_frames);
    if (raw_hit) {
      ++consecutive_warning_frames_;
    } else {
      consecutive_warning_frames_ = 0;
    }
    result.warning_active = consecutive_warning_frames_ >= required;
    if (result.warning_active && consecutive_warning_frames_ == required) {
      AINFO << "rollover warning active lat_accel_mps2="
            << ego_state.lateral_acceleration_mps2 << " ltr=" << ltr
            << " yaw_rate=" << ego_state.yaw_rate
            << " consecutive_frames=" << consecutive_warning_frames_;
    }
  } else {
    consecutive_warning_frames_ = 0;
  }

  if (!config.vehicle_rollover_enabled) {
    continuous_risk_sec_ = 0.0;
    return result;
  }

  const double delta_time_sec =
      DeltaTime(timestamp_sec, config.dynamics_nominal_period_sec,
                config.dynamics_max_delta_time_sec, &last_timestamp_sec_,
                &has_last_timestamp_);
  if (std::fabs(ltr) > config.vehicle_ltr_threshold) {
    continuous_risk_sec_ += delta_time_sec;
  } else {
    continuous_risk_sec_ = 0.0;
  }

  if (continuous_risk_sec_ > config.vehicle_rollover_timer_sec) {
    result.triggered = true;
    result.code = "VEHICLE_ROLLOVER";
    result.metric_name = "load_transfer_ratio";
    result.metric = std::fabs(ltr);
    result.metric_unit = "ratio";
    result.duration_sec = continuous_risk_sec_;
    std::ostringstream stream;
    stream << "dynamics monitor rollover: ltr=" << ltr
           << " lateral_accel_mps2=" << ego_state.lateral_acceleration_mps2
           << " continuous_sec=" << continuous_risk_sec_;
    result.reason = stream.str();
  }
  return result;
}

}  // namespace safety_guardian
}  // namespace deepway
