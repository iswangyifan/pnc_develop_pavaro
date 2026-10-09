/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/builders/ego_capability_limits_task.h"

#include <algorithm>
#include <cmath>

namespace deepway {
namespace safety_guardian {
namespace {

double NonNegative(double value) { return std::max(0.0, value); }

double PositiveOrDefault(double value, double default_value) {
  return value > 0.0 && std::isfinite(value) ? value : default_value;
}

// Signed max brake (m/s^2). Prefer negative; legacy positive magnitude is
// negated. Non-finite / zero falls back to default_value.
double SignedMaxBrakeDecelOrDefault(double value, double default_value) {
  if (!std::isfinite(value) || value == 0.0) {
    return default_value;
  }
  return value < 0.0 ? value : -std::fabs(value);
}

}  // namespace

EgoCapabilityLimitsTask::EgoCapabilityLimitsTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "EgoCapabilityLimitsTask";
}

bool EgoCapabilityLimitsTask::Init() { return true; }

void EgoCapabilityLimitsTask::Reset() {}

bool EgoCapabilityLimitsTask::Execute(Frame* frame, GuardianOutput* output) {
  (void)output;
  if (frame == nullptr || injector_ == nullptr) {
    return false;
  }

  const auto& config = injector_->internal()->config().ego_capability_limits;
  auto* ego_model = frame->mutable_ego_model();
  auto* limits = &ego_model->capability_limits;
  *limits = EgoCapabilityLimits{};

  double fallback_speed_mps = 0.0;
  if (ego_model->HasChassis()) {
    fallback_speed_mps = ego_model->Chassis().speed_mps;
  } else if (ego_model->HasState()) {
    fallback_speed_mps = ego_model->State().speed_mps;
  }
  const double speed_mps = ego_model->SpeedMpsOr(fallback_speed_mps);
  limits->speed_mps =
      std::isfinite(speed_mps) ? NonNegative(speed_mps) : 0.0;
  limits->max_brake_deceleration_mps2 = SignedMaxBrakeDecelOrDefault(
      config.max_brake_deceleration_mps2,
      limits->max_brake_deceleration_mps2);
  limits->min_allowed_decelerate_mps2 = limits->max_brake_deceleration_mps2;
  limits->max_allowed_decelerate_mps2 = 0.0;
  limits->max_lateral_acceleration_mps2 =
      PositiveOrDefault(config.max_lateral_acceleration_mps2,
                        limits->max_lateral_acceleration_mps2);
  limits->max_abs_steering_deg =
      PositiveOrDefault(config.max_abs_steering_deg,
                        limits->max_abs_steering_deg);
  limits->max_abs_steering_rate_degps =
      PositiveOrDefault(config.max_abs_steering_rate_degps,
                        limits->max_abs_steering_rate_degps);
  limits->brake_reaction_time_sec =
      NonNegative(config.brake_reaction_time_sec);
  limits->minimum_stop_distance_m =
      NonNegative(config.minimum_stop_distance_m);
  const double brake_mag = MaxBrakeDecelMagnitudeMps2(*limits);
  limits->hard_stop_distance_m =
      limits->minimum_stop_distance_m +
      limits->speed_mps * limits->brake_reaction_time_sec +
      limits->speed_mps * limits->speed_mps / (2.0 * brake_mag);
  limits->valid =
      std::isfinite(limits->hard_stop_distance_m) && brake_mag > 0.0;
  ego_model->has_capability_limits = limits->valid;
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
