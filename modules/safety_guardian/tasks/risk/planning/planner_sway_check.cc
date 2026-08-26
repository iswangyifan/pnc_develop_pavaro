/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/planning/planner_sway_check.h"

#include <cmath>
#include <sstream>

#include "common/logger.h"

namespace deepway {
namespace safety_guardian {
namespace {

constexpr double kRadToDeg = 180.0 / M_PI;

}  // namespace

void PlannerSwayCheck::Reset() {
  sway_events_.clear();
  last_left_exceed_time_sec_ = 0.0;
  last_right_exceed_time_sec_ = 0.0;
  current_sway_state_ = 0;
  active_sway_start_time_ms_ = 0.0;
}

bool PlannerSwayCheck::KeepActiveWithHold(bool is_active,
                                          double timestamp_sec) {
  if (is_active) {
    active_sway_start_time_ms_ = timestamp_sec * 1000.0;
  } else if (active_sway_start_time_ms_ > 0.0) {
    const double now_ms = timestamp_sec * 1000.0;
    if ((now_ms - active_sway_start_time_ms_) < 2000.0) {
      is_active = true;
    } else {
      active_sway_start_time_ms_ = 0.0;
    }
  }
  return is_active;
}

PlanningMonitorCheckResult PlannerSwayCheck::Check(
    double timestamp_sec, const ChassisState& chassis_state,
    const PlanningMonitorConfig& config) {
  PlanningMonitorCheckResult result;
  result.target_id = "planner_sway";
  if (!config.planner_sway_enabled || !chassis_state.valid ||
      !chassis_state.steer_angle_valid ||
      !std::isfinite(chassis_state.steer_angle_rad)) {
    return result;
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

  const double steer_angle_deg = chassis_state.steer_angle_rad * kRadToDeg;
  if (steer_angle_deg > config.sway_angle_threshold_deg) {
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
    }
  } else if (steer_angle_deg < -config.sway_angle_threshold_deg) {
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
    }
  } else {
    if (timestamp_sec - last_left_exceed_time_sec_ > config.sway_total_window_sec &&
        timestamp_sec - last_right_exceed_time_sec_ > config.sway_total_window_sec) {
      current_sway_state_ = 0;
      last_left_exceed_time_sec_ = 0.0;
      last_right_exceed_time_sec_ = 0.0;
    }
  }

  bool is_sway = sway_events_.size() >= config.sway_min_count;
  bool active_sway = KeepActiveWithHold(is_sway, timestamp_sec);

  if (active_sway) {
    result.triggered = true;
    result.code = "PLANNER_SWAY";
    result.metric_name = "sway_count";
    result.metric_unit = "count";
    result.metric = static_cast<double>(sway_events_.size());
    std::ostringstream stream;
    stream << "planning monitor sway: steer_angle_deg=" << steer_angle_deg
           << " sway_count=" << sway_events_.size()
           << " window_sec=" << config.sway_total_window_sec;
    result.reason = stream.str();
  }
  return result;
}

}  // namespace safety_guardian
}  // namespace deepway
