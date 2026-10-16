/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/planning/planner_sway_check.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>

namespace deepway {
namespace safety_guardian {
namespace {

constexpr double kRadToDeg = 180.0 / M_PI;
constexpr double kEps = 1.0e-6;

double Clamp01(double value) {
  if (value < 0.0) {
    return 0.0;
  }
  if (value > 1.0) {
    return 1.0;
  }
  return value;
}

void UpdateFilteredAy(double raw_ay, double alpha, double* filtered_ay,
                      bool* has_filtered) {
  if (filtered_ay == nullptr || has_filtered == nullptr) {
    return;
  }
  const double a = Clamp01(alpha);
  if (!*has_filtered) {
    *filtered_ay = raw_ay;
    *has_filtered = true;
    return;
  }
  *filtered_ay = a * raw_ay + (1.0 - a) * (*filtered_ay);
}

// Soft ay veto (not AND-confirm): bag ay is noisy and often phase-lagged vs
// steer, so requiring |ay|>=thresh AND same-sign kills true sway half-cycles.
// Only veto when ay is clearly opposite and strong (curve-unwind overshoot).
// Missing / ~0 / weak ay → do not block (steer-only oscillation).
// Threshold <= 0 disables the veto entirely.
bool LatAccVetoesSteerSide(double steer_angle_deg, double filtered_ay,
                           bool has_filtered_ay,
                           const PlanningMonitorConfig& config) {
  if (config.sway_lat_acc_threshold_mps2 <= 0.0) {
    return false;
  }
  if (!has_filtered_ay || !std::isfinite(filtered_ay)) {
    return false;
  }
  if (std::fabs(filtered_ay) < config.sway_lat_acc_threshold_mps2) {
    return false;
  }
  return (steer_angle_deg > 0.0) != (filtered_ay > 0.0);
}

// Handwheel feedforward from path curvature: δ_hw = atan(L·κ)·i.
double CurvatureFeedforwardSteerDeg(double kappa, double wheelbase_m,
                                    double steering_ratio) {
  if (!std::isfinite(kappa) || !std::isfinite(wheelbase_m) ||
      !std::isfinite(steering_ratio) || wheelbase_m <= kEps ||
      steering_ratio <= kEps) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  return std::atan(wheelbase_m * kappa) * steering_ratio * kRadToDeg;
}

// True when measured handwheel is explained by path curvature (curve follow).
bool SteerExplainedByCurvature(double steer_angle_deg, double path_kappa,
                               bool path_kappa_valid, double wheelbase_m,
                               double steering_ratio,
                               const PlanningMonitorConfig& config) {
  if (!config.sway_curvature_explain_enabled || !path_kappa_valid) {
    return false;
  }
  const double ff_deg = CurvatureFeedforwardSteerDeg(path_kappa, wheelbase_m,
                                                     steering_ratio);
  if (!std::isfinite(ff_deg)) {
    return false;
  }
  const double min_ff = std::max(0.0, config.sway_curvature_min_ff_deg);
  if (std::fabs(ff_deg) + kEps < min_ff) {
    return false;
  }
  const double margin = std::max(0.0, config.sway_curvature_explain_margin_deg);
  return std::fabs(steer_angle_deg - ff_deg) <= margin + kEps;
}

}  // namespace

void PlannerSwayCheck::ClearCountingState() {
  sway_events_.clear();
  steer_samples_.clear();
  last_left_exceed_time_sec_ = 0.0;
  last_right_exceed_time_sec_ = 0.0;
  current_sway_state_ = 0;
}

void PlannerSwayCheck::Reset() {
  ClearCountingState();
  filtered_ay_mps2_ = 0.0;
  has_filtered_ay_ = false;
  suppress_until_sec_ = 0.0;
}

PlanningMonitorCheckResult PlannerSwayCheck::Check(
    double timestamp_sec, const ChassisState& chassis_state,
    const PlanningMonitorConfig& config, const EgoState* ego_state,
    const PlannerSwayContext* context) {
  PlanningMonitorCheckResult result;
  result.target_id = "planner_sway";
  if (!config.planner_sway_enabled || !chassis_state.steer_angle_valid ||
      !std::isfinite(chassis_state.steer_angle_rad)) {
    return result;
  }

  if (ego_state != nullptr && ego_state->valid &&
      std::isfinite(ego_state->lateral_acceleration_mps2)) {
    UpdateFilteredAy(ego_state->lateral_acceleration_mps2,
                     config.sway_ay_filter_alpha, &filtered_ay_mps2_,
                     &has_filtered_ay_);
  }

  const double steer_angle_deg = chassis_state.steer_angle_rad * kRadToDeg;
  // Large deliberate steer (curve / hard lane change): drop sway state and
  // apply cooldown so post-turn corrections do not immediately re-arm.
  if (config.sway_reset_abs_steer_deg > 0.0 &&
      std::fabs(steer_angle_deg) > config.sway_reset_abs_steer_deg) {
    ClearCountingState();
    if (config.sway_reset_cooldown_sec > 0.0) {
      suppress_until_sec_ =
          std::max(suppress_until_sec_,
                   timestamp_sec + config.sway_reset_cooldown_sec);
    }
    result.metric_name = "sway_count";
    result.metric_unit = "count";
    result.metric = 0.0;
    return result;
  }

  // Lane-change prepare/active or exclusive turn signal: clear & idle.
  if (context != nullptr && context->lane_change_intent_active) {
    ClearCountingState();
    result.metric_name = "sway_count";
    result.metric_unit = "count";
    result.metric = 0.0;
    return result;
  }

  const bool in_cooldown =
      suppress_until_sec_ > 0.0 && timestamp_sec < suppress_until_sec_;
  if (in_cooldown) {
    result.metric_name = "sway_count";
    result.metric_unit = "count";
    result.metric = static_cast<double>(sway_events_.size());
    return result;
  }

  steer_samples_.push_back(SteerSample{timestamp_sec, steer_angle_deg});
  while (!steer_samples_.empty() &&
         timestamp_sec - steer_samples_.front().timestamp_sec >
             config.sway_total_window_sec) {
    steer_samples_.pop_front();
  }

  auto event_iter = sway_events_.begin();
  while (event_iter != sway_events_.end()) {
    if (timestamp_sec - event_iter->timestamp_sec >
        config.sway_total_window_sec) {
      event_iter = sway_events_.erase(event_iter);
    } else {
      ++event_iter;
    }
  }

  const bool ay_veto = LatAccVetoesSteerSide(
      steer_angle_deg, filtered_ay_mps2_, has_filtered_ay_, config);
  const double wheelbase_m =
      context != nullptr ? context->wheelbase_m : 5.0;
  const double steering_ratio =
      context != nullptr ? context->steering_ratio : 18.0;
  const bool path_kappa_valid =
      context != nullptr && context->path_kappa_valid;
  const double path_kappa = context != nullptr ? context->path_kappa : 0.0;
  const bool curvature_explained = SteerExplainedByCurvature(
      steer_angle_deg, path_kappa, path_kappa_valid, wheelbase_m,
      steering_ratio, config);

  const bool left_exceed = !curvature_explained &&
                           steer_angle_deg > config.sway_angle_threshold_deg &&
                           !ay_veto;
  const bool right_exceed =
      !curvature_explained &&
      steer_angle_deg < -config.sway_angle_threshold_deg && !ay_veto;

  const double min_half =
      std::max(0.0, config.sway_min_half_cycle_sec);

  if (left_exceed) {
    if (current_sway_state_ == 2) {
      const double dt = timestamp_sec - last_right_exceed_time_sec_;
      if (dt + kEps < min_half) {
        // Premature opposite spike: ignore, keep waiting on the right side.
      } else if (dt <= config.sway_pair_window_sec) {
        sway_events_.push_back(SwayEvent{timestamp_sec});
        current_sway_state_ = 1;
        last_left_exceed_time_sec_ = timestamp_sec;
        last_right_exceed_time_sec_ = 0.0;
      } else {
        current_sway_state_ = 1;
        last_left_exceed_time_sec_ = timestamp_sec;
      }
    } else if (current_sway_state_ != 1) {
      current_sway_state_ = 1;
      last_left_exceed_time_sec_ = timestamp_sec;
    } else {
      // Refresh so pair window is measured from the latest same-side exceed.
      last_left_exceed_time_sec_ = timestamp_sec;
    }
  } else if (right_exceed) {
    if (current_sway_state_ == 1) {
      const double dt = timestamp_sec - last_left_exceed_time_sec_;
      if (dt + kEps < min_half) {
        // Premature opposite spike: ignore, keep waiting on the left side.
      } else if (dt <= config.sway_pair_window_sec) {
        sway_events_.push_back(SwayEvent{timestamp_sec});
        current_sway_state_ = 2;
        last_right_exceed_time_sec_ = timestamp_sec;
        last_left_exceed_time_sec_ = 0.0;
      } else {
        current_sway_state_ = 2;
        last_right_exceed_time_sec_ = timestamp_sec;
      }
    } else if (current_sway_state_ != 2) {
      current_sway_state_ = 2;
      last_right_exceed_time_sec_ = timestamp_sec;
    } else {
      last_right_exceed_time_sec_ = timestamp_sec;
    }
  } else if (std::fabs(steer_angle_deg) <= config.sway_angle_threshold_deg) {
    if (timestamp_sec - last_left_exceed_time_sec_ >
            config.sway_total_window_sec &&
        timestamp_sec - last_right_exceed_time_sec_ >
            config.sway_total_window_sec) {
      current_sway_state_ = 0;
      last_left_exceed_time_sec_ = 0.0;
      last_right_exceed_time_sec_ = 0.0;
    }
  }

  double min_deg = steer_angle_deg;
  double max_deg = steer_angle_deg;
  std::size_t large_n = 0;
  std::size_t left_n = 0;
  std::size_t right_n = 0;
  const double sign_gate =
      std::max(1.0, 0.5 * std::fabs(config.sway_angle_threshold_deg));
  for (const auto& sample : steer_samples_) {
    min_deg = std::min(min_deg, sample.steer_angle_deg);
    max_deg = std::max(max_deg, sample.steer_angle_deg);
    if (std::fabs(sample.steer_angle_deg) < sign_gate) {
      continue;
    }
    ++large_n;
    if (sample.steer_angle_deg > 0.0) {
      ++left_n;
    } else {
      ++right_n;
    }
  }
  const double peak_to_peak = max_deg - min_deg;
  const double same_sign_ratio =
      large_n == 0
          ? 0.0
          : static_cast<double>(std::max(left_n, right_n)) /
                static_cast<double>(large_n);
  const bool amplitude_ok =
      peak_to_peak + 1.0e-6 >= config.sway_peak_to_peak_min_deg;
  const bool not_curve =
      same_sign_ratio + 1.0e-6 < config.sway_same_sign_max_ratio;

  const std::size_t warn_count =
      config.sway_min_count == 0 ? 2 : config.sway_min_count;
  std::size_t brake_count = config.sway_brake_min_count == 0
                                ? 4
                                : config.sway_brake_min_count;
  if (brake_count < warn_count) {
    brake_count = warn_count;
  }

  result.metric_name = "sway_count";
  result.metric_unit = "count";
  result.metric = static_cast<double>(sway_events_.size());
  const bool count_warn = sway_events_.size() >= warn_count;
  const bool count_brake = sway_events_.size() >= brake_count;
  result.triggered = count_warn && amplitude_ok && not_curve;
  result.brake_triggered =
      config.sway_upgrade_enabled && count_brake && amplitude_ok && not_curve;
  if (result.triggered) {
    result.code = "PLANNER_SWAY";
    std::ostringstream stream;
    stream << "planning monitor sway: steer_angle_deg=" << steer_angle_deg
           << " peak_to_peak_deg=" << peak_to_peak
           << " same_sign_ratio=" << same_sign_ratio;
    if (has_filtered_ay_) {
      stream << " filtered_ay_mps2=" << filtered_ay_mps2_;
    }
    stream << " sway_count=" << sway_events_.size()
           << " warn_count=" << warn_count << " brake_count=" << brake_count
           << " window_sec=" << config.sway_total_window_sec
           << " level=" << (result.brake_triggered ? 2 : 1);
    result.reason = stream.str();
  }
  return result;
}

}  // namespace safety_guardian
}  // namespace deepway
