/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/action/lateral_escape/lateral_escape_tracker.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include "common/geometry/geometry2d.h"

namespace deepway {
namespace safety_guardian {
namespace {

namespace geom = ::deepway::safety_guardian::geometry;

constexpr double kPi = 3.14159265358979323846;
constexpr double kRadToDeg = 180.0 / kPi;

double PositiveOr(double value, double fallback) {
  return std::isfinite(value) && value > geom::kEpsilon ? value : fallback;
}

double Clamp(double value, double lower, double upper) {
  return std::max(lower, std::min(value, upper));
}

std::size_t FindNearestPoint(
    const EgoState& ego,
    const std::vector<ResponseTrajectoryPoint>& trajectory) {
  std::size_t nearest_index = 0;
  double nearest_distance_square = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < trajectory.size(); ++i) {
    const double dx = ego.loc_x - trajectory[i].x;
    const double dy = ego.loc_y - trajectory[i].y;
    const double distance_square = dx * dx + dy * dy;
    if (distance_square < nearest_distance_square) {
      nearest_distance_square = distance_square;
      nearest_index = i;
    }
  }
  return nearest_index;
}

std::size_t FindLookaheadPoint(
    std::size_t nearest_index,
    double lookahead_m,
    const std::vector<ResponseTrajectoryPoint>& trajectory) {
  double accumulated_distance_m = 0.0;
  for (std::size_t i = nearest_index + 1; i < trajectory.size(); ++i) {
    accumulated_distance_m +=
        std::hypot(trajectory[i].x - trajectory[i - 1].x,
                   trajectory[i].y - trajectory[i - 1].y);
    if (accumulated_distance_m >= lookahead_m) {
      return i;
    }
  }
  return trajectory.size() - 1;
}

}  // namespace

TrajectoryTrackingControl LateralEscapeTracker::Evaluate(
    const Frame& frame,
    const SelectedTrajectory& plan,
    const LateralEscapeConfig& escape_config) {
  TrajectoryTrackingControl control;
  control.timestamp_sec = frame.timestamp_sec();
  control.trajectory_id = plan.trajectory_id;

  if (!plan.valid) {
    Reset();
    control.rejection_reason = "no valid selected trajectory";
    return control;
  }
  control.evaluated = true;
  if (plan.points.size() < 2) {
    Reset();
    control.rejection_reason = "insufficient maneuver trajectory";
    return control;
  }

  if (!frame.ego_model().HasState()) {
    Reset();
    control.rejection_reason = "ego localization unavailable";
    return control;
  }
  if (frame.ego_model().HasChassis() &&
      frame.ego_model().Chassis().steer_fault) {
    Reset();
    control.rejection_reason = "steering system fault";
    return control;
  }

  const auto& limits = frame.ego_model().CapabilityLimitsOr(
      frame.ego_model().capability_limits);
  const EgoState& ego = frame.ego_model().State();
  const double speed_mps =
      std::max(0.0, frame.ego_model().SpeedMpsOr(ego.speed_mps));
  const double min_lookahead_m =
      PositiveOr(escape_config.controller_min_lookahead_m, 4.0);
  const double max_lookahead_m = std::max(
      min_lookahead_m,
      PositiveOr(escape_config.controller_max_lookahead_m, 12.0));
  control.lookahead_m = Clamp(
      min_lookahead_m +
          speed_mps *
              std::max(0.0, escape_config.controller_lookahead_time_sec),
      min_lookahead_m, max_lookahead_m);

  control.nearest_point_index =
      FindNearestPoint(ego, plan.points);
  const auto& nearest = plan.points[control.nearest_point_index];
  const double ego_from_nearest_x = ego.loc_x - nearest.x;
  const double ego_from_nearest_y = ego.loc_y - nearest.y;
  control.cross_track_error_m =
      -std::sin(nearest.theta) * ego_from_nearest_x +
      std::cos(nearest.theta) * ego_from_nearest_y;
  control.heading_error_rad =
      geom::NormalizeAngle(nearest.theta - ego.loc_heading);

  const double max_cross_track_error_m = PositiveOr(
      escape_config.controller_max_cross_track_error_m, 2.0);
  const double max_heading_error_rad =
      PositiveOr(escape_config.controller_max_heading_error_deg, 25.0) /
      kRadToDeg;
  if (std::fabs(control.cross_track_error_m) >
      max_cross_track_error_m) {
    Reset();
    control.rejection_reason = "cross-track error exceeds controller limit";
    return control;
  }
  if (std::fabs(control.heading_error_rad) >
      max_heading_error_rad) {
    Reset();
    control.rejection_reason = "heading error exceeds controller limit";
    return control;
  }

  control.target_point_index = FindLookaheadPoint(
      control.nearest_point_index, control.lookahead_m, plan.points);
  const auto& target = plan.points[control.target_point_index];
  control.target_x = target.x;
  control.target_y = target.y;
  control.target_heading = target.theta;
  control.target_curvature = target.curvature;

  const double target_dx = target.x - ego.loc_x;
  const double target_dy = target.y - ego.loc_y;
  const double target_distance_m =
      std::max(geom::kEpsilon, std::hypot(target_dx, target_dy));
  const double target_bearing =
      std::atan2(target_dy, target_dx);
  const double alpha =
      geom::NormalizeAngle(target_bearing - ego.loc_heading);
  const double pursuit_curvature =
      2.0 * std::sin(alpha) / target_distance_m;
  const double wheel_base_m =
      PositiveOr(escape_config.tractor_wheel_base_m, 5.0);
  const double steering_ratio =
      PositiveOr(escape_config.steering_ratio, 18.0);
  const double pursuit_steering_deg =
      std::atan(wheel_base_m * pursuit_curvature) *
      steering_ratio * kRadToDeg;
  control.feedforward_steering_deg =
      target.steering_feedforward;
  const double feedback_gain = Clamp(
      escape_config.controller_tracking_feedback_gain, 0.0, 1.0);
  control.feedback_steering_deg =
      feedback_gain *
      (pursuit_steering_deg - control.feedforward_steering_deg);
  control.requested_steering_deg =
      control.feedforward_steering_deg +
      control.feedback_steering_deg;

  const double max_abs_steering_deg =
      PositiveOr(limits.max_abs_steering_deg, 540.0);
  control.limited_steering_deg = Clamp(
      control.requested_steering_deg, -max_abs_steering_deg,
      max_abs_steering_deg);
  control.steering_clamped =
      std::fabs(control.limited_steering_deg -
                control.requested_steering_deg) >
      geom::kEpsilon;

  if (has_previous_command_) {
    const double delta_time_sec =
        frame.timestamp_sec() - previous_timestamp_sec_;
    if (delta_time_sec > geom::kEpsilon &&
        delta_time_sec <= 1.0) {
      const double max_rate_degps =
          PositiveOr(limits.max_abs_steering_rate_degps, 495.0);
      const double max_delta_deg =
          max_rate_degps * delta_time_sec;
      const double rate_limited_steering_deg = Clamp(
          control.limited_steering_deg,
          previous_steering_deg_ - max_delta_deg,
          previous_steering_deg_ + max_delta_deg);
      control.steering_rate_degps =
          (rate_limited_steering_deg - previous_steering_deg_) /
          delta_time_sec;
      control.steering_rate_clamped =
          std::fabs(rate_limited_steering_deg -
                    control.limited_steering_deg) >
          geom::kEpsilon;
      control.limited_steering_deg = rate_limited_steering_deg;
    }
  }

  control.tracking_valid = true;
  control.rejection_reason = "tracking valid";
  has_previous_command_ = true;
  previous_timestamp_sec_ = frame.timestamp_sec();
  previous_steering_deg_ = control.limited_steering_deg;
  return control;
}

void LateralEscapeTracker::Reset() {
  has_previous_command_ = false;
  previous_timestamp_sec_ = 0.0;
  previous_steering_deg_ = 0.0;
}

}  // namespace safety_guardian
}  // namespace deepway
