/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/planning/planner_crosslane_check.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>

namespace deepway {
namespace safety_guardian {
namespace {

struct SideLine {
  bool valid = false;
  std::string id;
  double y_at_ego_m = 0.0;
};

bool Contains(const std::string& value, const std::string& pattern) {
  return value.find(pattern) != std::string::npos;
}

bool IsUsableLaneMark(const WorldModelLaneLine& line) {
  if (!Contains(line.type, "LANE_MARK") || Contains(line.type, "VIRTUAL") ||
      Contains(line.type, "UNKNOWN")) {
    return false;
  }
  return line.points.size() >= 2;
}

bool InterpolateYAtX(const WorldModelLaneLine& line, double target_x,
                     double max_abs_x_m, double* y_at_x) {
  if (y_at_x == nullptr) {
    return false;
  }

  double best_abs_x = std::numeric_limits<double>::infinity();
  double best_y = 0.0;
  bool found = false;
  for (std::size_t i = 1; i < line.points.size(); ++i) {
    const auto& previous = line.points[i - 1];
    const auto& current = line.points[i];
    if (!std::isfinite(previous.x) || !std::isfinite(previous.y) ||
        !std::isfinite(current.x) || !std::isfinite(current.y)) {
      continue;
    }

    const double min_x = std::min(previous.x, current.x);
    const double max_x = std::max(previous.x, current.x);
    if (target_x >= min_x && target_x <= max_x &&
        std::fabs(current.x - previous.x) > 1.0e-6) {
      const double ratio = (target_x - previous.x) / (current.x - previous.x);
      *y_at_x = previous.y + ratio * (current.y - previous.y);
      return true;
    }

    const double previous_abs_x = std::fabs(previous.x - target_x);
    if (previous_abs_x < best_abs_x) {
      best_abs_x = previous_abs_x;
      best_y = previous.y;
      found = true;
    }
    const double current_abs_x = std::fabs(current.x - target_x);
    if (current_abs_x < best_abs_x) {
      best_abs_x = current_abs_x;
      best_y = current.y;
      found = true;
    }
  }

  if (found && best_abs_x <= max_abs_x_m) {
    *y_at_x = best_y;
    return true;
  }
  return false;
}

void FindNearestSideLines(const WorldModel& world_model,
                          const PlanningMonitorConfig& config,
                          SideLine* left_line, SideLine* right_line) {
  if (left_line == nullptr || right_line == nullptr) {
    return;
  }
  for (const auto& line : world_model.lane_lines) {
    if (!IsUsableLaneMark(line)) {
      continue;
    }
    double y_at_ego = 0.0;
    if (!InterpolateYAtX(line, 0.0, config.crosslane_max_abs_sample_x_m,
                         &y_at_ego)) {
      continue;
    }
    if (std::fabs(y_at_ego) > config.crosslane_max_abs_lane_l_m) {
      continue;
    }
    if (y_at_ego > 0.0 &&
        (!left_line->valid || y_at_ego < left_line->y_at_ego_m)) {
      left_line->valid = true;
      left_line->id = line.id;
      left_line->y_at_ego_m = y_at_ego;
    } else if (y_at_ego < 0.0 &&
               (!right_line->valid ||
                y_at_ego > right_line->y_at_ego_m)) {
      right_line->valid = true;
      right_line->id = line.id;
      right_line->y_at_ego_m = y_at_ego;
    }
  }
}

}  // namespace

void PlannerCrosslaneCheck::Reset() {
  cross_lane_history_sec_.clear();
  continuous_crossing_sec_ = 0.0;
  last_timestamp_sec_ = 0.0;
  has_last_timestamp_ = false;
}

PlanningMonitorCheckResult PlannerCrosslaneCheck::Check(
    double timestamp_sec, const WorldModel& world_model,
    const PlanningMonitorConfig& config, double ego_half_width_m) {
  PlanningMonitorCheckResult result;
  result.target_id = "planner_crosslane";
  if (!config.planner_crosslane_enabled) {
    return result;
  }
  if (!world_model.has_lane_lines) {
    continuous_crossing_sec_ = 0.0;
    cross_lane_history_sec_.clear();
    return result;
  }

  SideLine left_line;
  SideLine right_line;
  FindNearestSideLines(world_model, config, &left_line, &right_line);
  const double half_width = ego_half_width_m;
  const double margin = config.crosslane_boundary_margin_m;
  const bool left_crossing =
      left_line.valid && left_line.y_at_ego_m <= half_width + margin;
  const bool right_crossing =
      right_line.valid && right_line.y_at_ego_m >= -half_width - margin;
  const bool is_crossing = left_crossing || right_crossing;

  double delta_time_sec = config.crosslane_nominal_period_sec;
  if (has_last_timestamp_) {
    const double measured_delta = timestamp_sec - last_timestamp_sec_;
    if (std::isfinite(measured_delta) && measured_delta > 0.0 &&
        measured_delta <= config.crosslane_max_delta_time_sec) {
      delta_time_sec = measured_delta;
    }
  }
  has_last_timestamp_ = true;
  last_timestamp_sec_ = timestamp_sec;

  if (is_crossing) {
    continuous_crossing_sec_ += delta_time_sec;
    cross_lane_history_sec_.push_back(timestamp_sec);
  } else {
    continuous_crossing_sec_ = 0.0;
  }

  auto it = cross_lane_history_sec_.begin();
  while (it != cross_lane_history_sec_.end()) {
    if (timestamp_sec - *it > config.crosslane_window_sec) {
      it = cross_lane_history_sec_.erase(it);
    } else {
      ++it;
    }
  }
  const double total_crossing_duration_sec =
      static_cast<double>(cross_lane_history_sec_.size()) *
      config.crosslane_nominal_period_sec;

  if (continuous_crossing_sec_ > config.crosslane_continuous_sec ||
      total_crossing_duration_sec > config.crosslane_duration_threshold_sec) {
    result.triggered = true;
    result.code = "PLANNER_CROSSLANE";
    result.target_id = left_crossing ? left_line.id : right_line.id;
    result.metric_name = "lane_line_lateral_offset";
    result.metric =
        left_crossing ? left_line.y_at_ego_m : -right_line.y_at_ego_m;
    result.metric_unit = "m";
    result.duration_sec =
        std::max(continuous_crossing_sec_, total_crossing_duration_sec);
    std::ostringstream stream;
    stream << "planning monitor crosslane: side="
           << (left_crossing ? "left" : "right")
           << " line_id="
           << (left_crossing ? left_line.id : right_line.id)
           << " line_l_m="
           << (left_crossing ? left_line.y_at_ego_m
                             : right_line.y_at_ego_m)
           << " half_width_m=" << half_width
           << " continuous_sec=" << continuous_crossing_sec_
           << " window_duration_sec=" << total_crossing_duration_sec;
    result.reason = stream.str();
  }
  return result;
}

}  // namespace safety_guardian
}  // namespace deepway
