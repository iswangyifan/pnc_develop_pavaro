/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_EGO_EGO_CAPABILITY_LIMITS_H_
#define SAFETY_GUARDIAN_COMMON_EGO_EGO_CAPABILITY_LIMITS_H_

namespace deepway {
namespace safety_guardian {

struct EgoCapabilityLimits {
  bool valid = false;
  double speed_mps = 0.0;
  double max_brake_deceleration_mps2 = 5.0;
  double min_allowed_decelerate_mps2 = -5.0;
  double max_allowed_decelerate_mps2 = 0.0;
  double max_lateral_acceleration_mps2 = 3.0;
  double max_abs_steering_deg = 900.0;
  double max_abs_steering_rate_degps = 550.0;
  double brake_reaction_time_sec = 0.3;
  double minimum_stop_distance_m = 1.0;
  double hard_stop_distance_m = 1.0;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_EGO_EGO_CAPABILITY_LIMITS_H_
