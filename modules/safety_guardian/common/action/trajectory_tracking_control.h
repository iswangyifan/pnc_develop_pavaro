/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_ACTION_TRAJECTORY_TRACKING_CONTROL_H_
#define SAFETY_GUARDIAN_COMMON_ACTION_TRAJECTORY_TRACKING_CONTROL_H_

#include <cstddef>
#include <cstdint>
#include <string>

namespace deepway {
namespace safety_guardian {

struct TrajectoryTrackingControl {
  bool evaluated = false;
  bool tracking_valid = false;

  uint64_t trajectory_id = 0;
  double timestamp_sec = 0.0;
  std::size_t nearest_point_index = 0;
  std::size_t target_point_index = 0;

  double lookahead_m = 0.0;
  double cross_track_error_m = 0.0;
  double heading_error_rad = 0.0;
  double target_x = 0.0;
  double target_y = 0.0;
  double target_heading = 0.0;
  double target_curvature = 0.0;

  double feedforward_steering_deg = 0.0;
  double feedback_steering_deg = 0.0;
  double requested_steering_deg = 0.0;
  double limited_steering_deg = 0.0;
  double steering_rate_degps = 0.0;
  bool steering_clamped = false;
  bool steering_rate_clamped = false;

  std::string rejection_reason;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_ACTION_TRAJECTORY_TRACKING_CONTROL_H_
