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
  double speed_mps = 0.0;
  double speed_kph = 0.0;
  double yaw_rate_radps = 0.0;
  double measured_steer_deg = 0.0;
  double vehicle_mass_kg = 0.0;

  double cross_track_error_m = 0.0;  // Measured error, never clipped for debug.
  // Clipped input to Stanley position term, in meters.
  double lateral_error_input_m = 0.0;
  double lateral_error_input_limit_m = -1.0;  // -1: optional limit disabled
  double heading_error_rad = 0.0;
  double heading_error_deg = 0.0;
  double preview_heading_error_rad = 0.0;
  double preview_heading_error_deg = 0.0;
  double heading_error_combine_rad = 0.0;
  double heading_error_combine_deg = 0.0;
  double preview_time_sec = 0.0;
  double lat_err_k = 0.0;
  double heading_err_gain = 0.0;
  double target_x = 0.0;
  double target_y = 0.0;
  double target_heading = 0.0;
  double target_curvature = 0.0;
  double curvature_feedforward_preview_time_sec = 0.0;
  double curvature_feedforward_kappa = 0.0;
  double curvature_feedforward_wheelbase_m = 0.0;

  double lateral_integral_deg = 0.0;
  // Legacy field name: this is the limited heading feedback, not curvature FF.
  double feedforward_steering_deg = 0.0;
  double heading_steering_raw_deg = 0.0;
  double heading_steering_limit_deg = -1.0;  // -1: optional limit disabled
  double curvature_feedforward_steering_deg = 0.0;
  double feedback_steering_deg = 0.0;
  double stanley_steering_deg = 0.0;
  double yaw_rate_error = 0.0;
  double yaw_rate_kp = 0.0;
  double yaw_rate_err_gain = 0.0;
  double yaw_rate_pid_output = 0.0;
  double yaw_rate_feedback_raw_deg = 0.0;
  double yaw_rate_feedback_deg = 0.0;
  double yaw_rate_blend_weight = 0.0;
  double steer_d_term_deg = 0.0;
  double steer_d_term_raw_deg = 0.0;
  double steer_d_term_limit_deg = -1.0;
  double steering_offset_deg = 0.0;
  double requested_steering_deg = 0.0;
  double max_abs_steer_deg = 0.0;
  double max_steer_rate_degps = 0.0;
  double rate_limit_origin_deg = 0.0;
  double limited_steering_deg = 0.0;
  double steering_rate_degps = 0.0;
  bool steering_clamped = false;
  bool steering_rate_clamped = false;
  bool stop_flg = false;
  bool activation_seeded = false;

  std::string rejection_reason;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_ACTION_TRAJECTORY_TRACKING_CONTROL_H_
