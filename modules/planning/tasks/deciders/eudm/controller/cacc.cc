/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/deciders/eudm/controller/cacc.h"

#include <algorithm>
#include <cmath>

#include "common/logger/logger.h"

namespace deepway {
namespace planning {

void CACCController::Init(const CACCParameters& params) {
  params_ = params;
  is_initialized_ = true;
}

// double CACCController::ComputeAcceleration(double ego_velocity,
//                                            double lead_velocity,
//                                            double ego_s, double lead_s,
//                                            double lead_acceleration) {
//   if (!is_initialized_) {
//     return 0.0;
//   }

//   // Calculate gap and desired gap
//   double s_gap = lead_s - ego_s;
//   if (s_gap <= 0.0) {
//     return -params_.kP * 10.0;  // Emergency braking if gap is negative
//   }

//   double s_desired = params_.min_safe_distance +
//                      ego_velocity * params_.desired_time_gap;

//   // Position error feedback
//   double s_error = s_desired - s_gap;
//   s_error = std::clamp(s_error, -15.0, 60.0);
//   double a_position = -params_.kP * s_error;

//   // Velocity error feedback with gap-based blending
//   const double kGapBlendStart = 1.5 * s_desired;
//   const double kGapBlendEnd = 2.5 * s_desired;
//   double gap_ratio = std::clamp(
//       (s_gap - kGapBlendStart) / (kGapBlendEnd - kGapBlendStart + 1e-6),
//       0.0, 1.0);
//   double v_target = (1.0 - gap_ratio) * std::min(lead_velocity, params_.desired_velocity) +
//                     gap_ratio * params_.desired_velocity;
//   double v_error = ego_velocity - v_target;
//   double a_velocity = -params_.kV * v_error;

//   // Acceleration feedforward (fades out when gap is large)
//   double s_delta = 20.0;
//   double dist_factor = (s_gap <= s_desired)
//                            ? 1.0
//                            : std::max(0.0, 1.0 - (s_gap - s_desired) / s_delta);
//   double a_feedforward = dist_factor * params_.kA * lead_acceleration;

//   return a_position + a_velocity + a_feedforward;
// }
double CACCController::ComputeAcceleration(double v_ego, double v_obs,
                                             double s_ego, double s_obs,
                                             double s_desired, double a_obs,
                                             double v_ref) {
  double kP = 0.1;
  const double kV = 0.4;
  const double kA = 0.9;

  double s_gap = s_obs - s_ego;

  double effective_s_desired = s_desired;
  double transition_factor = 1.0;
//   if (params.leading_vehicle &&
//       params.leading_vehicle->is_lead_vehicle() == false) {
//     const double kMinGapBuffer = 1.0;  // 最小缓冲距离
//     double v_rel = v_ego - v_obs;
//     transition_factor = std::clamp((v_rel + 3.0) / 3.0, 0.0, 1.0);
//     double s_target_min = s_gap + kMinGapBuffer;
//     effective_s_desired = s_target_min * (1.0 - transition_factor) +
//                           s_desired * transition_factor;
//   }

  if ( v_ego < 0.5 && v_obs > 0.1 && a_obs > 0.0) {
    effective_s_desired = std::min(effective_s_desired, s_gap + 0.5);
  }

  double s_error = effective_s_desired - s_gap;
  s_error = std::clamp(s_error, -15.0, 60.0);
  double a_position = -kP * s_error;

  const double kGapBlendStart = 1.5 * s_desired;
  const double kGapBlendEnd = 2.5 * s_desired;
  double kEpsilon = 1.0e-6;
  double gap_ratio = std::clamp(
      (s_gap - kGapBlendStart) / (kGapBlendEnd - kGapBlendStart + kEpsilon),
      0.0, 1.0);
  double v_target = (1.0 - gap_ratio) * std::min(v_obs, v_ref) +
                    gap_ratio * v_ref;

  double v_error = v_ego - v_target;
  double a_velocity = -kV * v_error;

  auto CalcDistFactor = [s_desired](double s_gap) {
    const double s_delta = 20.0;
    return s_gap <= s_desired
               ? 1.0
               : std::max(0.0, 1.0 - (s_gap - s_desired) / s_delta);
  };

  double a_feedforward = CalcDistFactor(s_gap) * kA * a_obs;

  double a_desired = a_position + a_velocity + a_feedforward;

  AINFO << "[CACC] s_error=" << s_error << " v_error=" << v_error
        << " a_position=" << a_position << " a_velocity=" << a_velocity
        << " a_feedforward=" << a_feedforward << " a_desired=" << a_desired;

  return a_desired;
}

}  // namespace planning
}  // namespace deepway