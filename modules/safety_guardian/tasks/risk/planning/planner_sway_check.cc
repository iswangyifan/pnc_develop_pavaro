/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/planning/planner_sway_check.h"

#include <algorithm>
#include <cmath>
#include <sstream>

namespace deepway {
namespace safety_guardian {
namespace {

constexpr double kRadToDeg = 180.0 / M_PI;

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

}  // namespace

void PlannerSwayCheck::Reset() {
  sway_events_.clear();
  steer_samples_.clear();
  last_left_exceed_time_sec_ = 0.0;
  last_right_exceed_time_sec_ = 0.0;
  current_sway_state_ = 0;
  filtered_ay_mps2_ = 0.0;
  has_filtered_ay_ = false;
}

PlanningMonitorCheckResult PlannerSwayCheck::Check(
    double timestamp_sec, const ChassisState& chassis_state,
    const PlanningMonitorConfig& config, const EgoState* ego_state) {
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
  const bool left_exceed =
      steer_angle_deg > config.sway_angle_threshold_deg && !ay_veto;
  const bool right_exceed =
      steer_angle_deg < -config.sway_angle_threshold_deg && !ay_veto;

  if (left_exceed) {
    if (current_sway_state_ == 2 &&
        timestamp_sec - last_right_exceed_time_sec_ <=
            config.sway_pair_window_sec) {
      sway_events_.push_back(SwayEvent{timestamp_sec});
      current_sway_state_ = 1;
      last_left_exceed_time_sec_ = timestamp_sec;
      last_right_exceed_time_sec_ = 0.0;
    } else if (current_sway_state_ != 1) {
      current_sway_state_ = 1;
      last_left_exceed_time_sec_ = timestamp_sec;
    } else {
      // Refresh so pair window is measured from the latest same-side exceed.
      last_left_exceed_time_sec_ = timestamp_sec;
    }
  } else if (right_exceed) {
    if (current_sway_state_ == 1 &&
        timestamp_sec - last_left_exceed_time_sec_ <=
            config.sway_pair_window_sec) {
      sway_events_.push_back(SwayEvent{timestamp_sec});
      current_sway_state_ = 2;
      last_right_exceed_time_sec_ = timestamp_sec;
      last_left_exceed_time_sec_ = 0.0;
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
