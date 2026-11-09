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
// Empty-table fallbacks match the low-speed end of each guardian table.
constexpr double kFallbackResidualDeg = 120.0;
constexpr double kFallbackSteerRateDps = 550.0;
constexpr double kReadyEps = 1.0e-9;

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

// Exceeded → add Δt; otherwise reset continuous timer to 0.
void AccumulateOrReset(bool exceeded, double delta_time_sec,
                       double* continuous_sec) {
  if (continuous_sec == nullptr) {
    return;
  }
  if (exceeded) {
    *continuous_sec += delta_time_sec;
  } else {
    *continuous_sec = 0.0;
  }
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

double LookupScale(const std::vector<double>& xs, const std::vector<double>& ys,
                   const double abs_kappa) {
  const double scale = InterpolateLookup(xs, ys, abs_kappa, 1.0);
  if (!std::isfinite(scale) || scale < 1.0) {
    return 1.0;
  }
  return scale;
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

void PlannerHardSteeringCheck::ClearTimers() {
  angle_continuous_sec_ = 0.0;
  rate_continuous_sec_ = 0.0;
}

void PlannerHardSteeringCheck::Reset() {
  ClearTimers();
  last_timestamp_sec_ = 0.0;
  has_last_timestamp_ = false;
  curve_suppress_.Reset();
}

bool PlannerHardSteeringCheck::PassesInputGate(
    double speed_mps, const ChassisState& chassis_state,
    const PlanningMonitorConfig& config) {
  if (!config.hard_steering_enabled) {
    ClearTimers();
    return false;
  }
  if (!chassis_state.steer_angle_valid ||
      !chassis_state.steer_angle_speed_valid || !std::isfinite(speed_mps) ||
      !std::isfinite(chassis_state.steer_angle_rad) ||
      !std::isfinite(chassis_state.steer_angle_speed_radps)) {
    ClearTimers();
    return false;
  }
  if (speed_mps <= config.hard_steering_min_ego_speed_mps) {
    ClearTimers();
    return false;
  }
  return true;
}

PlannerHardSteeringCheck::FrameMeasures
PlannerHardSteeringCheck::ResolveMeasures(
    double speed_mps, const ChassisState& chassis_state,
    const PlanningMonitorConfig& config,
    const HardSteeringContext* context) const {
  FrameMeasures m;
  m.feedforward_deg = std::numeric_limits<double>::quiet_NaN();
  m.angle_measure_deg = std::numeric_limits<double>::quiet_NaN();
  m.angle_limit_deg = std::numeric_limits<double>::quiet_NaN();

  const double margin =
      std::isfinite(config.hard_steering_limit_margin) &&
              config.hard_steering_limit_margin > 0.0
          ? config.hard_steering_limit_margin
          : 1.0;
  m.speed_kph = speed_mps * 3.6;
  m.steer_angle_deg = chassis_state.steer_angle_rad * kRadToDeg;
  // Chassis proto: steer_angle_speed is rad/s (same unit family as angle).
  m.steer_rate_dps = chassis_state.steer_angle_speed_radps * kRadToDeg;

  // Peak path κ: κ limit scales (and curve suppress upstream). Near ff_kappa:
  // residual feedforward only, so a distant sharp bend does not inflate ff.
  const bool peak_kappa_valid = context != nullptr &&
                                context->path_kappa_valid &&
                                std::isfinite(context->path_kappa);
  m.path_kappa = peak_kappa_valid ? context->path_kappa : 0.0;
  const double abs_peak_kappa =
      peak_kappa_valid ? std::fabs(m.path_kappa) : 0.0;
  m.rate_scale =
      peak_kappa_valid ? LookupScale(config.hard_steering_kappa_limit_scale_x,
                                     config.hard_steering_kappa_rate_scale_y,
                                     abs_peak_kappa)
                       : 1.0;
  m.residual_scale =
      peak_kappa_valid
          ? LookupScale(config.hard_steering_kappa_limit_scale_x,
                        config.hard_steering_kappa_residual_scale_y,
                        abs_peak_kappa)
          : 1.0;

  m.ff_kappa_valid = context != nullptr && context->ff_kappa_valid &&
                     std::isfinite(context->ff_kappa);
  m.ff_kappa = m.ff_kappa_valid ? context->ff_kappa : 0.0;
  if (m.ff_kappa_valid) {
    m.feedforward_deg = CurvatureFeedforwardSteerDeg(
        m.ff_kappa, context->wheelbase_m, context->steering_ratio);
  }

  // Angle gate: residual vs near-horizon curvature feedforward. No feedforward
  // → angle gate off; only the rate gate runs.
  const bool use_residual = std::isfinite(m.feedforward_deg);
  if (use_residual) {
    m.angle_measure_deg = std::fabs(m.steer_angle_deg - m.feedforward_deg);
    m.angle_limit_deg =
        InterpolateLookup(config.hard_steering_speed_steer_residual_limit_x,
                          config.hard_steering_speed_steer_residual_limit_y,
                          m.speed_kph, kFallbackResidualDeg) *
        margin * m.residual_scale;
    m.angle_exceeded = m.angle_measure_deg > m.angle_limit_deg;
  }

  m.rate_limit_dps =
      InterpolateLookup(config.hard_steering_speed_steer_rate_limit_x,
                        config.hard_steering_speed_steer_rate_limit_y,
                        m.speed_kph, kFallbackSteerRateDps) *
      margin * m.rate_scale;
  m.rate_exceeded = std::fabs(m.steer_rate_dps) > m.rate_limit_dps;
  return m;
}

void PlannerHardSteeringCheck::AccumulateTimers(
    double timestamp_sec, const PlanningMonitorConfig& config,
    bool angle_exceeded, bool rate_exceeded) {
  const double delta_time_sec = DeltaTime(
      timestamp_sec, config.hard_steering_nominal_period_sec,
      config.hard_steering_max_delta_time_sec, &last_timestamp_sec_,
      &has_last_timestamp_);
  AccumulateOrReset(angle_exceeded, delta_time_sec, &angle_continuous_sec_);
  AccumulateOrReset(rate_exceeded, delta_time_sec, &rate_continuous_sec_);
}

void PlannerHardSteeringCheck::FillResult(
    const FrameMeasures& measures, const PlanningMonitorConfig& config,
    PlanningMonitorCheckResult* result) const {
  const bool angle_ready =
      angle_continuous_sec_ + kReadyEps >= config.hard_steering_timer_sec;
  const bool rate_ready =
      rate_continuous_sec_ + kReadyEps >= config.hard_steering_timer_sec;
  if (!angle_ready && !rate_ready) {
    return;
  }

  result->triggered = true;
  result->code = "VEHICLE_HARD_STEERING";
  if (rate_ready) {
    result->metric_name = "steer_rate";
    result->metric = measures.steer_rate_dps;
    result->metric_unit = "deg/s";
  } else {
    result->metric_name = "steer_angle";
    result->metric = measures.steer_angle_deg;
    result->metric_unit = "deg";
  }
  result->duration_sec =
      std::max(angle_ready ? angle_continuous_sec_ : 0.0,
               rate_ready ? rate_continuous_sec_ : 0.0);
  std::ostringstream stream;
  stream << "planning monitor hard steering: spd_kph=" << measures.speed_kph
         << " kappa=" << measures.path_kappa
         << " ff_kappa=" << measures.ff_kappa
         << " ff_kappa_valid=" << measures.ff_kappa_valid
         << " steer_deg=" << measures.steer_angle_deg
         << " ff_deg=" << measures.feedforward_deg
         << " angle_residual_deg=" << measures.angle_measure_deg
         << " steer_rate_dps=" << measures.steer_rate_dps
         << " rate_lim=" << measures.rate_limit_dps
         << " angle_lim=" << measures.angle_limit_deg
         << " rate_ex=" << measures.rate_exceeded
         << " angle_ex=" << measures.angle_exceeded
         << " rate_scale=" << measures.rate_scale
         << " residual_scale=" << measures.residual_scale
         << " angle_sec=" << angle_continuous_sec_
         << " rate_sec=" << rate_continuous_sec_;
  result->reason = stream.str();
}

PlanningMonitorCheckResult PlannerHardSteeringCheck::Check(
    double timestamp_sec, double speed_mps, const ChassisState& chassis_state,
    const PlanningMonitorConfig& config, const HardSteeringContext* context) {
  PlanningMonitorCheckResult result;
  result.target_id = "planner_hard_steering";

  if (!PassesInputGate(speed_mps, chassis_state, config)) {
    return result;
  }

  // Advance the frame clock but clear exceed timers so the alarm cannot latch
  // across a suppress window (intent or sharp curve).
  const bool intent_active =
      context != nullptr && context->lane_change_intent_active;
  if (intent_active) {
    AccumulateTimers(timestamp_sec, config, false, false);
    return result;
  }

  // Sharp curve / U-turn: shared PlanningCurveSuppressGate with sway Type B/C.
  const bool kappa_valid = context != nullptr && context->path_kappa_valid;
  const double path_kappa = kappa_valid ? context->path_kappa : 0.0;
  if (curve_suppress_
          .Update(timestamp_sec, kappa_valid, path_kappa,
                  config.sway_type_b_curve_kappa_on,
                  config.sway_curve_suppress_hold_sec)
          .blocked) {
    AccumulateTimers(timestamp_sec, config, false, false);
    return result;
  }

  const FrameMeasures measures =
      ResolveMeasures(speed_mps, chassis_state, config, context);
  AccumulateTimers(timestamp_sec, config, measures.angle_exceeded,
                   measures.rate_exceeded);
  FillResult(measures, config, &result);
  return result;
}

}  // namespace safety_guardian
}  // namespace deepway
