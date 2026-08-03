/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/deciders/eudm/controller/cacc.h"

#include <algorithm>
#include <cmath>

namespace deepway {
namespace planning {

void CACCController::Init(const CACCParameters& params) {
  params_ = params;
  is_initialized_ = true;
}

double CACCController::ComputeAcceleration(double ego_velocity,
                                           double lead_velocity,
                                           double ego_s, double lead_s,
                                           double lead_acceleration) {
  if (!is_initialized_) {
    return 0.0;
  }

  // Calculate gap and desired gap
  double s_gap = lead_s - ego_s;
  if (s_gap <= 0.0) {
    return -params_.kP * 10.0;  // Emergency braking if gap is negative
  }

  double s_desired = params_.min_safe_distance +
                     ego_velocity * params_.desired_time_gap;

  // Position error feedback
  double s_error = s_desired - s_gap;
  s_error = std::clamp(s_error, -15.0, 60.0);
  double a_position = -params_.kP * s_error;

  // Velocity error feedback with gap-based blending
  const double kGapBlendStart = 1.5 * s_desired;
  const double kGapBlendEnd = 2.5 * s_desired;
  double gap_ratio = std::clamp(
      (s_gap - kGapBlendStart) / (kGapBlendEnd - kGapBlendStart + 1e-6),
      0.0, 1.0);
  double v_target = (1.0 - gap_ratio) * std::min(lead_velocity, params_.desired_velocity) +
                    gap_ratio * params_.desired_velocity;
  double v_error = ego_velocity - v_target;
  double a_velocity = -params_.kV * v_error;

  // Acceleration feedforward (fades out when gap is large)
  double s_delta = 20.0;
  double dist_factor = (s_gap <= s_desired)
                           ? 1.0
                           : std::max(0.0, 1.0 - (s_gap - s_desired) / s_delta);
  double a_feedforward = dist_factor * params_.kA * lead_acceleration;

  return a_position + a_velocity + a_feedforward;
}

}  // namespace planning
}  // namespace deepway