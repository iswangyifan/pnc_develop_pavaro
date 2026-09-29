/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/dynamics/insufficient_braking_check.h"

#include <algorithm>
#include <cmath>
#include <sstream>

namespace deepway {
namespace safety_guardian {
namespace {

double NominalPeriodSec(const DynamicsMonitorConfig& config) {
  if (config.dynamics_nominal_period_sec > 0.0) {
    return config.dynamics_nominal_period_sec;
  }
  return 0.1;
}

double ClampControlMass(double control_mass_kg,
                        const DynamicsMonitorConfig& config) {
  return std::min(std::max(control_mass_kg, config.control_mass_min_kg),
                  config.control_mass_max_kg);
}

}  // namespace

void InsufficientBrakingCheck::Reset() {
  warmup_done_ = false;
  warmup_count_ = 0;
  risk_count_ = 0;
}

DynamicsMonitorCheckResult InsufficientBrakingCheck::Check(
    const ChassisState& chassis_state, double control_mass_kg,
    bool control_valid, const DynamicsMonitorConfig& config) {
  DynamicsMonitorCheckResult result;
  result.target_id = "insufficient_braking";
  if (!config.insufficient_braking_enabled) {
    result.info = "skip=disabled";
    Reset();
    return result;
  }

  const double period_sec = NominalPeriodSec(config);
  if (!warmup_done_) {
    ++warmup_count_;
    if (warmup_count_ * period_sec <
        config.vehicle_mass_estimated_skip_timer_sec) {
      std::ostringstream info;
      info << "skip=warmup warmup_sec=" << warmup_count_ * period_sec;
      result.info = info.str();
      return result;
    }
    warmup_done_ = true;
  }

  if (!control_valid || !chassis_state.valid) {
    result.info = !control_valid ? "skip=no_control" : "skip=invalid_chassis";
    return result;
  }
  if (!std::isfinite(chassis_state.speed_mps) ||
      chassis_state.speed_mps <= config.insufficient_braking_min_speed_mps) {
    risk_count_ = 0;
    result.info = "skip=low_speed";
    return result;
  }

  const double control_mass = ClampControlMass(control_mass_kg, config);
  const double ebs_mass = chassis_state.ebs_vehicle_mass_kg;
  const double mass_diff = control_mass - ebs_mass;
  if (mass_diff > config.vehicle_mass_diff_threshold_kg) {
    ++risk_count_;
  } else {
    risk_count_ = 0;
  }

  result.duration_sec = risk_count_ * period_sec;
  std::ostringstream info;
  info << "control_mass_kg=" << control_mass << " ebs_mass_kg=" << ebs_mass
       << " mass_diff_kg=" << mass_diff << " risk_count=" << risk_count_
       << " risk_sec=" << result.duration_sec;
  result.info = info.str();
  if (risk_count_ * period_sec <= config.insufficient_braking_skip_timer_sec) {
    return result;
  }

  result.triggered = true;
  result.code = "INSUFFICIENT_BRAKING_CAPACITY";
  result.metric_name = "control_minus_ebs_mass";
  result.metric = mass_diff;
  result.metric_unit = "kg";
  result.reason = result.info;
  return result;
}

}  // namespace safety_guardian
}  // namespace deepway
