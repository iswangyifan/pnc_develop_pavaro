/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/planning/planner_sway_check.h"

#include <cmath>
#include <sstream>

namespace deepway {
namespace safety_guardian {
namespace {

constexpr double kRadToDeg = 180.0 / M_PI;

// Steer exceed only counts when lateral accel is on the same side and above
// the gate. Missing / non-finite ay falls back to steer-only so loc loss does
// not disable the check. Threshold <= 0 disables the ay gate.
bool LatAccConfirmsSteerSide(double steer_angle_deg, const EgoState* ego_state,
                             const PlanningMonitorConfig& config) {
  if (config.sway_lat_acc_threshold_mps2 <= 0.0) {
    return true;
  }
  if (ego_state == nullptr || !ego_state->valid ||
      !std::isfinite(ego_state->lateral_acceleration_mps2)) {
    return true;
  }
  const double ay = ego_state->lateral_acceleration_mps2;
  if (std::fabs(ay) < config.sway_lat_acc_threshold_mps2) {
    return false;
  }
  return (steer_angle_deg > 0.0) == (ay > 0.0);
}

}  // namespace

void PlannerSwayCheck::Reset() {
  sway_events_.clear();
  last_left_exceed_time_sec_ = 0.0;
  last_right_exceed_time_sec_ = 0.0;
  current_sway_state_ = 0;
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
  const bool left_exceed =
      steer_angle_deg > config.sway_angle_threshold_deg &&
      LatAccConfirmsSteerSide(steer_angle_deg, ego_state, config);
  const bool right_exceed =
      steer_angle_deg < -config.sway_angle_threshold_deg &&
      LatAccConfirmsSteerSide(steer_angle_deg, ego_state, config);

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
    }
  } else if (std::fabs(steer_angle_deg) <= config.sway_angle_threshold_deg) {
    if (timestamp_sec - last_left_exceed_time_sec_ > config.sway_total_window_sec &&
        timestamp_sec - last_right_exceed_time_sec_ > config.sway_total_window_sec) {
      current_sway_state_ = 0;
      last_left_exceed_time_sec_ = 0.0;
      last_right_exceed_time_sec_ = 0.0;
    }
  }

  const std::size_t warn_count =
      config.sway_min_count == 0 ? 3 : config.sway_min_count;
  std::size_t brake_count = config.sway_brake_min_count == 0
                                ? 4
                                : config.sway_brake_min_count;
  if (brake_count < warn_count) {
    brake_count = warn_count;
  }
  result.metric_name = "sway_count";
  result.metric_unit = "count";
  result.metric = static_cast<double>(sway_events_.size());
  result.triggered = sway_events_.size() >= warn_count;
  result.brake_triggered = sway_events_.size() >= brake_count;
  if (result.triggered) {
    result.code = "PLANNER_SWAY";
    std::ostringstream stream;
    stream << "planning monitor sway: steer_angle_deg=" << steer_angle_deg;
    if (ego_state != nullptr && ego_state->valid &&
        std::isfinite(ego_state->lateral_acceleration_mps2)) {
      stream << " lat_acc_mps2=" << ego_state->lateral_acceleration_mps2;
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
