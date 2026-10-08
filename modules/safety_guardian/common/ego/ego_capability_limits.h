/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_EGO_EGO_CAPABILITY_LIMITS_H_
#define SAFETY_GUARDIAN_COMMON_EGO_EGO_CAPABILITY_LIMITS_H_

#include <cmath>

namespace deepway {
namespace safety_guardian {

struct EgoCapabilityLimits {
  bool valid = false;
  double speed_mps = 0.0;
  // Signed max brake accel (m/s^2), typically negative. Same as
  // min_allowed_decelerate_mps2 after EgoCapabilityLimitsTask.
  double max_brake_deceleration_mps2 = -5.0;
  double min_allowed_decelerate_mps2 = -5.0;
  double max_allowed_decelerate_mps2 = 0.0;
  double max_lateral_acceleration_mps2 = 3.0;
  double max_abs_steering_deg = 900.0;
  double max_abs_steering_rate_degps = 550.0;
  double brake_reaction_time_sec = 0.3;
  double minimum_stop_distance_m = 1.0;
  double hard_stop_distance_m = 1.0;
};

inline double SignedMaxBrakeDecelMps2(const EgoCapabilityLimits& limits,
                                     double fallback = -5.0) {
  if (!std::isfinite(limits.max_brake_deceleration_mps2) ||
      limits.max_brake_deceleration_mps2 == 0.0) {
    return fallback;
  }
  const double value = limits.max_brake_deceleration_mps2;
  return value < 0.0 ? value : -value;
}

inline double MaxBrakeDecelMagnitudeMps2(const EgoCapabilityLimits& limits,
                                        double fallback = 5.0) {
  return std::fabs(SignedMaxBrakeDecelMps2(limits, -fallback));
}

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_EGO_EGO_CAPABILITY_LIMITS_H_
