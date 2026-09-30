/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/planning/planner_hard_steering_check.h"

#include <algorithm>
#include <cmath>
#include <sstream>
#include <utility>
#include <vector>

namespace deepway {
namespace safety_guardian {
namespace {

constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;
constexpr double kDefaultSteerRatio = 24.85;
constexpr double kDefaultWheelBaseM = 5.9;
constexpr double kDefaultMaxSteerAngleDeg = 900.0;
constexpr double kDefaultMaxSteerRateDps = 200.0;
constexpr double kKappaMinSpeedMps = 0.5;
constexpr double kAngleKinematicMargin = 1.35;
constexpr double kAngleStraightDeadbandDeg = 40.0;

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

double DefaultSteerRateLimitDps(const double speed_kph,
                                const double max_rate_dps) {
  const std::vector<std::pair<double, double>> table = {
      {0.0, 1.00},  {10.0, 1.00}, {20.0, 1.00}, {30.0, 0.75},
      {40.0, 0.70}, {50.0, 0.45}, {70.0, 0.35}, {90.0, 0.275},
      {110.0, 0.225}};
  if (speed_kph <= table.front().first) {
    return max_rate_dps * table.front().second;
  }
  if (speed_kph >= table.back().first) {
    return max_rate_dps * table.back().second;
  }
  for (size_t i = 1; i < table.size(); ++i) {
    if (speed_kph <= table[i].first) {
      const double x0 = table[i - 1].first;
      const double y0 = table[i - 1].second;
      const double x1 = table[i].first;
      const double y1 = table[i].second;
      const double t = (x1 - x0) > 1.0e-9 ? (speed_kph - x0) / (x1 - x0) : 0.0;
      return max_rate_dps * (y0 + t * (y1 - y0));
    }
  }
  return max_rate_dps * table.back().second;
}

double DefaultSteerAngleLimitDeg(const double abs_kappa,
                                 const double wheel_base_m,
                                 const double steer_ratio,
                                 const double max_steer_deg) {
  const double kinematic_sw_deg =
      std::atan(wheel_base_m * abs_kappa) * steer_ratio * kRadToDeg;
  return std::min(max_steer_deg,
                  kinematic_sw_deg * kAngleKinematicMargin +
                      kAngleStraightDeadbandDeg);
}

}  // namespace

void PlannerHardSteeringCheck::Reset() {
  continuous_risk_sec_ = 0.0;
  last_timestamp_sec_ = 0.0;
  has_last_timestamp_ = false;
}

PlanningMonitorCheckResult PlannerHardSteeringCheck::Check(
    double timestamp_sec, const EgoState& ego_state,
    const ChassisState& chassis_state, const PlanningMonitorConfig& config) {
  PlanningMonitorCheckResult result;
  result.target_id = "planner_hard_steering";
  if (!config.hard_steering_enabled) {
    continuous_risk_sec_ = 0.0;
    return result;
  }
  if (!ego_state.valid || !chassis_state.steer_angle_valid ||
      !chassis_state.steer_angle_speed_valid ||
      !std::isfinite(ego_state.speed_mps) ||
      !std::isfinite(ego_state.yaw_rate) ||
      !std::isfinite(chassis_state.steer_angle_rad) ||
      !std::isfinite(chassis_state.steer_angle_speed_radps)) {
    continuous_risk_sec_ = 0.0;
    return result;
  }

  if (ego_state.speed_mps <= config.hard_steering_min_ego_speed_mps) {
    continuous_risk_sec_ = 0.0;
    return result;
  }

  const double speed_kph = ego_state.speed_mps * 3.6;

  const double steer_angle_deg = chassis_state.steer_angle_rad * kRadToDeg;
  // Chassis steer_angle_speed is treated as deg/s by EAES / old monitor.
  const double steer_rate_dps = chassis_state.steer_angle_speed_radps;
  const double abs_speed =
      std::max(std::fabs(ego_state.speed_mps), kKappaMinSpeedMps);
  const double abs_kappa = std::fabs(ego_state.yaw_rate) / abs_speed;
  const double rate_limit_dps = InterpolateLookup(
      config.hard_steering_speed_steer_rate_limit_x,
      config.hard_steering_speed_steer_rate_limit_y, speed_kph,
      DefaultSteerRateLimitDps(speed_kph, kDefaultMaxSteerRateDps));
  const double angle_limit_deg = InterpolateLookup(
      config.hard_steering_kappa_steer_angle_limit_x,
      config.hard_steering_kappa_steer_angle_limit_y, abs_kappa,
      DefaultSteerAngleLimitDeg(abs_kappa, kDefaultWheelBaseM,
                                kDefaultSteerRatio, kDefaultMaxSteerAngleDeg));

  const bool rate_exceeded = std::fabs(steer_rate_dps) > rate_limit_dps;
  const bool angle_exceeded = std::fabs(steer_angle_deg) > angle_limit_deg;
  const bool raw_hit = rate_exceeded && angle_exceeded;
  const double delta_time_sec = DeltaTime(
      timestamp_sec, config.hard_steering_nominal_period_sec,
      config.hard_steering_max_delta_time_sec, &last_timestamp_sec_,
      &has_last_timestamp_);
  if (raw_hit) {
    continuous_risk_sec_ += delta_time_sec;
  } else {
    continuous_risk_sec_ = 0.0;
  }

  if (continuous_risk_sec_ + 1.0e-9 < config.hard_steering_timer_sec) {
    return result;
  }

  result.triggered = true;
  result.code = "VEHICLE_HARD_STEERING";
  result.metric_name = "steer_rate";
  result.metric = steer_rate_dps;
  result.metric_unit = "deg/s";
  result.duration_sec = continuous_risk_sec_;
  std::ostringstream stream;
  stream << "planning monitor hard steering: spd_kph=" << speed_kph
         << " kappa=" << abs_kappa << " steer_deg=" << steer_angle_deg
         << " steer_rate_dps=" << steer_rate_dps
         << " rate_lim=" << rate_limit_dps << " angle_lim=" << angle_limit_deg
         << " rate_ex=" << rate_exceeded << " angle_ex=" << angle_exceeded
         << " continuous_sec=" << continuous_risk_sec_;
  result.reason = stream.str();
  return result;
}

}  // namespace safety_guardian
}  // namespace deepway
