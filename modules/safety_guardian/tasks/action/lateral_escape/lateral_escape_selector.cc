/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/action/lateral_escape/lateral_escape_selector.h"

#include <algorithm>
#include <cmath>

namespace deepway {
namespace safety_guardian {
namespace {

constexpr double kEpsilon = 1.0e-9;

bool IsFinite(double value) { return std::isfinite(value); }

}  // namespace

bool IsBetterLateralEscapeOption(const LateralEscapeOption& candidate,
                                 const LateralEscapeOption& selected) {
  if (candidate.valid != selected.valid) {
    return candidate.valid;
  }
  if (candidate.drivable != selected.drivable) {
    return candidate.drivable;
  }
  if (selected.blocked_reason.empty() &&
      !candidate.blocked_reason.empty()) {
    return true;
  }
  const bool candidate_clearance_finite = IsFinite(candidate.clearance_m);
  const bool selected_clearance_finite = IsFinite(selected.clearance_m);
  if (candidate_clearance_finite != selected_clearance_finite) {
    return candidate_clearance_finite;
  }
  if (std::fabs(candidate.lateral_shift_m - selected.lateral_shift_m) >
      kEpsilon) {
    return candidate.lateral_shift_m < selected.lateral_shift_m;
  }
  if (candidate_clearance_finite &&
      std::fabs(candidate.clearance_m - selected.clearance_m) > kEpsilon) {
    return candidate.clearance_m > selected.clearance_m;
  }
  return false;
}

LateralEscapeOption SelectLateralEscapeOption(
    const LateralEscapeOption& left,
    const LateralEscapeOption& right,
    const LateralEscapeConfig& config) {
  if (left.valid && !right.valid) {
    return left;
  }
  if (!left.valid && right.valid) {
    return right;
  }
  if (!left.valid && !right.valid) {
    return LateralEscapeOption{};
  }
  const double clearance_delta = left.clearance_m - right.clearance_m;
  const double min_delta =
      std::max(0.0, config.minimum_side_clearance_delta_m);
  if (std::fabs(clearance_delta) < min_delta) {
    if (std::fabs(left.lateral_shift_m - right.lateral_shift_m) > kEpsilon) {
      return left.lateral_shift_m < right.lateral_shift_m ? left : right;
    }
    return left;
  }
  return clearance_delta > 0.0 ? left : right;
}

void FillLateralEscapeSideDebug(const LateralEscapeOption& option,
                                LateralEscapeSideDebug* debug) {
  if (debug == nullptr) {
    return;
  }
  debug->candidate_id =
      LateralEscapeCandidateId(option.direction, option.lateral_shift_m);
  debug->direction = LateralEscapeDirectionName(option.direction);
  debug->selected = false;
  debug->evaluated = true;
  debug->drivable = option.drivable;
  debug->valid = option.valid;
  debug->dynamics_valid = option.dynamics_valid;
  debug->trailer_trajectory_valid =
      option.trailer_trajectory_valid;
  debug->lateral_shift_m = option.lateral_shift_m;
  debug->obstacle_clearance_m = option.clearance_m;
  debug->restricted_line_clearance_m = option.restricted_line_clearance_m;
  debug->max_abs_curvature = option.max_abs_curvature;
  debug->max_lateral_acceleration_mps2 =
      option.max_lateral_acceleration_mps2;
  debug->max_abs_steering_feedforward_deg =
      option.max_abs_steering_feedforward_deg;
  debug->max_abs_steering_rate_degps =
      option.max_abs_steering_rate_degps;
  debug->max_abs_articulation_angle_deg =
      option.max_abs_articulation_angle_deg;
  debug->max_abs_articulation_rate_degps =
      option.max_abs_articulation_rate_degps;
  debug->trailer_obstacle_clearance_m =
      option.trailer_obstacle_clearance_m;
  debug->trailer_restricted_line_clearance_m =
      option.trailer_restricted_line_clearance_m;
  debug->blocked_reason = option.blocked_reason;
  debug->avoidance_path = option.avoidance_path;
  if (debug->blocked_reason.empty() && !option.valid) {
    if (!option.drivable) {
      debug->blocked_reason = "not drivable";
    } else if (std::isnan(option.clearance_m)) {
      debug->blocked_reason = "obstacle/OCC clearance unavailable";
    } else if (option.clearance_m <= kEpsilon) {
      debug->blocked_reason = "obstacle/OCC overlap";
    } else if (!IsFinite(option.clearance_m)) {
      debug->blocked_reason = "obstacle/OCC clearance unavailable";
    } else {
      debug->blocked_reason = "obstacle/OCC clearance too small";
    }
  }
}

}  // namespace safety_guardian
}  // namespace deepway
