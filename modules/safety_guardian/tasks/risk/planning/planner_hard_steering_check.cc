/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/planning/planner_hard_steering_check.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>
#include <utility>
#include <vector>

namespace deepway {
namespace safety_guardian {
namespace {

constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;
// Empty-table fallbacks match the low-speed end of SteerAngleOptimizer.
constexpr double kFallbackSteerAngleDeg = 900.0;
constexpr double kFallbackSteerRateDps = 550.0;

double DeltaTime(double timestamp_sec, double nominal_period_sec,
                 double max_delta_time_sec, double* last_timestamp_sec,
                 bool* has_last_timestamp) {
  double delta_time_sec = nominal_period_sec;
  if (last_timestamp_sec != nullptr && has_last_timestamp != nullptr &&
      *has_last_timestamp) {
    const double measured_delta = timestamp_sec - *last_timestamp_sec;
    if (std::isfinite(measured_delta) && measured_delta > 0.0 &&
        measured_delta <= max_delta_time_sec) {
      delta_time_sec = measured_delta;
    }
  }
  if (last_timestamp_sec != nullptr) {
    *last_timestamp_sec = timestamp_sec;
  }
  if (has_last_timestamp != nullptr) {
    *has_last_timestamp = true;
  }
  return delta_time_sec;
}

double InterpolateLookup(const std::vector<double>& xs,
                         const std::vector<double>& ys, const double x,
                         const double fallback) {
  const int n = static_cast<int>(std::min(xs.size(), ys.size()));
  std::vector<std::pair<double, double>> pts;
  pts.reserve(static_cast<size_t>(n));
  for (int i = 0; i < n; ++i) {
    if (std::isfinite(xs[static_cast<size_t>(i)]) &&
        std::isfinite(ys[static_cast<size_t>(i)])) {
      pts.emplace_back(xs[static_cast<size_t>(i)], ys[static_cast<size_t>(i)]);
    }
  }
  if (pts.empty()) {
    return fallback;
  }
  std::sort(pts.begin(), pts.end(),
            [](const auto& a, const auto& b) { return a.first < b.first; });
  if (x <= pts.front().first) {
    return pts.front().second;
  }
  if (x >= pts.back().first) {
    return pts.back().second;
  }
  for (size_t i = 1; i < pts.size(); ++i) {
    if (x <= pts[i].first) {
      const double x0 = pts[i - 1].first;
      const double y0 = pts[i - 1].second;
      const double x1 = pts[i].first;
      const double y1 = pts[i].second;
      const double dx = x1 - x0;
      const double t = dx > 1.0e-9 ? (x - x0) / dx : 0.0;
      return y0 + t * (y1 - y0);
    }
  }
  return pts.back().second;
}

double CurvatureFeedforwardSteerDeg(const double kappa, const double wheelbase_m,
                                    const double steering_ratio) {
  if (!std::isfinite(kappa) || !std::isfinite(wheelbase_m) ||
      !std::isfinite(steering_ratio) || wheelbase_m <= 1.0e-3 ||
      steering_ratio <= 1.0e-3) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  return std::atan(wheelbase_m * kappa) * steering_ratio * kRadToDeg;
}

}  // namespace

void PlannerHardSteeringCheck::Reset() {
  angle_continuous_sec_ = 0.0;
  rate_continuous_sec_ = 0.0;
  last_timestamp_sec_ = 0.0;
  has_last_timestamp_ = false;
}

PlanningMonitorCheckResult PlannerHardSteeringCheck::Check(
    double timestamp_sec, double speed_mps, const ChassisState& chassis_state,
    const PlanningMonitorConfig& config, const HardSteeringContext* context) {
  PlanningMonitorCheckResult result;
  result.target_id = "planner_hard_steering";
  if (!config.hard_steering_enabled) {
    angle_continuous_sec_ = 0.0;
    rate_continuous_sec_ = 0.0;
    return result;
  }
  if (!chassis_state.steer_angle_valid ||
      !chassis_state.steer_angle_speed_valid || !std::isfinite(speed_mps) ||
      !std::isfinite(chassis_state.steer_angle_rad) ||
      !std::isfinite(chassis_state.steer_angle_speed_radps)) {
    angle_continuous_sec_ = 0.0;
    rate_continuous_sec_ = 0.0;
    return result;
  }

  if (speed_mps <= config.hard_steering_min_ego_speed_mps) {
    angle_continuous_sec_ = 0.0;
    rate_continuous_sec_ = 0.0;
    return result;
  }

  const double margin =
      std::isfinite(config.hard_steering_limit_margin) &&
              config.hard_steering_limit_margin > 0.0
          ? config.hard_steering_limit_margin
          : 1.0;
  const double curve_scale =
      std::isfinite(config.hard_steering_curve_rate_scale) &&
              config.hard_steering_curve_rate_scale >= 1.0
          ? config.hard_steering_curve_rate_scale
          : 1.0;
  const double speed_kph = speed_mps * 3.6;
  const double steer_angle_deg = chassis_state.steer_angle_rad * kRadToDeg;
  // Chassis proto documents steer_angle_speed as rad/s (same as angle in rad).
  const double steer_rate_dps =
      chassis_state.steer_angle_speed_radps * kRadToDeg;

  const bool kappa_valid =
      context != nullptr && context->path_kappa_valid &&
      std::isfinite(context->path_kappa);
  const double path_kappa = kappa_valid ? context->path_kappa : 0.0;
  double feedforward_deg = std::numeric_limits<double>::quiet_NaN();
  double angle_measure_deg = std::fabs(steer_angle_deg);
  if (kappa_valid) {
    feedforward_deg = CurvatureFeedforwardSteerDeg(
        path_kappa, context->wheelbase_m, context->steering_ratio);
    if (std::isfinite(feedforward_deg)) {
      angle_measure_deg = std::fabs(steer_angle_deg - feedforward_deg);
    }
  }

  const double angle_limit_deg =
      InterpolateLookup(config.hard_steering_speed_steer_angle_limit_x,
                        config.hard_steering_speed_steer_angle_limit_y,
                        speed_kph, kFallbackSteerAngleDeg) *
      margin;
  double rate_limit_dps =
      InterpolateLookup(config.hard_steering_speed_steer_rate_limit_x,
                        config.hard_steering_speed_steer_rate_limit_y,
                        speed_kph, kFallbackSteerRateDps) *
      margin;
  const bool curve_rate_boost =
      kappa_valid &&
      std::fabs(path_kappa) > config.hard_steering_curve_kappa_on;
  if (curve_rate_boost) {
    rate_limit_dps *= curve_scale;
  }

  const bool angle_exceeded = angle_measure_deg > angle_limit_deg;
  const bool rate_exceeded = std::fabs(steer_rate_dps) > rate_limit_dps;
  const double delta_time_sec = DeltaTime(
      timestamp_sec, config.hard_steering_nominal_period_sec,
      config.hard_steering_max_delta_time_sec, &last_timestamp_sec_,
      &has_last_timestamp_);
  if (angle_exceeded) {
    angle_continuous_sec_ += delta_time_sec;
  } else {
    angle_continuous_sec_ = 0.0;
  }
  if (rate_exceeded) {
    rate_continuous_sec_ += delta_time_sec;
  } else {
    rate_continuous_sec_ = 0.0;
  }

  const bool angle_ready =
      angle_continuous_sec_ + 1.0e-9 >= config.hard_steering_timer_sec;
  const bool rate_ready =
      rate_continuous_sec_ + 1.0e-9 >= config.hard_steering_timer_sec;
  if (!angle_ready && !rate_ready) {
    return result;
  }

  result.triggered = true;
  result.code = "VEHICLE_HARD_STEERING";
  if (rate_ready) {
    result.metric_name = "steer_rate";
    result.metric = steer_rate_dps;
    result.metric_unit = "deg/s";
  } else {
    result.metric_name = "steer_angle";
    result.metric = steer_angle_deg;
    result.metric_unit = "deg";
  }
  result.duration_sec =
      std::max(angle_ready ? angle_continuous_sec_ : 0.0,
               rate_ready ? rate_continuous_sec_ : 0.0);
  std::ostringstream stream;
  stream << "planning monitor hard steering: spd_kph=" << speed_kph
         << " kappa=" << path_kappa << " steer_deg=" << steer_angle_deg
         << " ff_deg=" << feedforward_deg
         << " angle_residual_deg=" << angle_measure_deg
         << " steer_rate_dps=" << steer_rate_dps
         << " rate_lim=" << rate_limit_dps << " angle_lim=" << angle_limit_deg
         << " rate_ex=" << rate_exceeded << " angle_ex=" << angle_exceeded
         << " curve_rate_boost=" << curve_rate_boost
         << " angle_sec=" << angle_continuous_sec_
         << " rate_sec=" << rate_continuous_sec_;
  result.reason = stream.str();
  return result;
}

}  // namespace safety_guardian
}  // namespace deepway
