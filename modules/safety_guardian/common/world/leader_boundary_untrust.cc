/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/world/leader_boundary_untrust.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>

namespace deepway {
namespace safety_guardian {
namespace {

// A stale planning snapshot must not untrust a boundary: the LEAD pose would
// be from a different moment than the perception geometry.
constexpr double kMaxLeaderAgeSec = 0.5;
// Allow the snapshot to be very slightly ahead of the perception timestamp.
constexpr double kMaxLeaderFutureSec = 0.5;

bool Contains(const std::string& value, const std::string& pattern) {
  return value.find(pattern) != std::string::npos;
}

bool IsRoadBoundaryType(const std::string& type) {
  return Contains(type, "ROAD_BOUNDARY") || Contains(type, "CURB") ||
         Contains(type, "GUARDRAIL");
}

int ExplicitBoundarySide(const std::string& type) {
  if (Contains(type, "LEFT")) {
    return 1;
  }
  if (Contains(type, "RIGHT")) {
    return -1;
  }
  return 0;
}

int SideToIndex(int side) {
  return side > 0 ? kBoundarySideLeft : kBoundarySideRight;
}

// Lateral position of the line at ego-frame station x. Uses every finite point
// (including virtual ones): the question here is whether the *geometry* is
// wrong, and a LEAD driving across a virtual fill-in is exactly the symptom
// we want to catch.
bool InterpolateYAtX(const WorldModelLaneLine& line, double target_x,
                     double* y_at_x) {
  if (y_at_x == nullptr) {
    return false;
  }
  bool found = false;
  double best_abs_dx = std::numeric_limits<double>::infinity();
  double best_y = 0.0;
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
    // Fallback: nearest endpoint, so a line that only covers part of the
    // window still yields a usable reference.
    const double dx_previous = std::fabs(previous.x - target_x);
    if (dx_previous < best_abs_dx) {
      best_abs_dx = dx_previous;
      best_y = previous.y;
      found = true;
    }
    const double dx_current = std::fabs(current.x - target_x);
    if (dx_current < best_abs_dx) {
      best_abs_dx = dx_current;
      best_y = current.y;
      found = true;
    }
  }
  if (found) {
    *y_at_x = best_y;
    return true;
  }
  return false;
}

}  // namespace

BoundaryUntrustWindow ComputeLeaderBoundaryUntrust(
    const Frame& frame, const PlanningMonitorConfig& config) {
  BoundaryUntrustWindow window;
  if (!config.road_departure_leader_untrust_enabled) {
    return window;
  }
  const double min_beyond_m =
      std::max(0.0, config.road_departure_leader_untrust_min_beyond_m);
  const double max_range_m =
      std::max(0.0, config.road_departure_leader_untrust_max_lead_range_m);
  const double forward_m =
      std::max(0.0, config.road_departure_leader_untrust_forward_m);
  const double back_m = std::max(0.0, config.road_departure_leader_untrust_back_m);
  if (max_range_m <= min_beyond_m) {
    return window;
  }

  const auto& planning = frame.input_snapshot().planning_snapshot;
  if (!planning.find_valid_leading_vehicle ||
      !std::isfinite(planning.leading_vehicle_x) ||
      !std::isfinite(planning.leading_vehicle_y)) {
    return window;
  }
  window.enabled = true;
  const double age = frame.timestamp_sec() - planning.timestamp_sec;
  if (!std::isfinite(age) || age > kMaxLeaderAgeSec ||
      age < -kMaxLeaderFutureSec) {
    return window;
  }
  const double leader_x = planning.leading_vehicle_x;
  const double leader_y = planning.leading_vehicle_y;
  // "Ahead" only: a LEAD behind the ego cannot certify the boundary ahead.
  if (!(leader_x > 0.0) || leader_x > max_range_m) {
    return window;
  }
  window.leader_valid = true;
  window.leader_x_m = leader_x;
  window.leader_y_m = leader_y;

  const auto& world_model = frame.world_model();
  if (!world_model.HasLaneLines()) {
    return window;
  }
  for (const auto& line : world_model.QueryLaneLines()) {
    if (!IsRoadBoundaryType(line.type)) {
      continue;
    }
    double boundary_y = 0.0;
    if (!InterpolateYAtX(line, leader_x, &boundary_y)) {
      continue;
    }
    int side = ExplicitBoundarySide(line.type);
    if (side == 0) {
      // Unlabelled boundary: decide the side from its own position at the ego
      // station so the comparison below stays self-consistent.
      double ego_y = 0.0;
      side = InterpolateYAtX(line, 0.0, &ego_y) && ego_y < 0.0 ? -1 : 1;
    }
    // Positive when the LEAD is further out than the boundary on this side.
    const double beyond =
        side > 0 ? leader_y - boundary_y : boundary_y - leader_y;
    if (!(beyond > min_beyond_m)) {
      continue;
    }
    const int index = SideToIndex(side);
    if (beyond > window.leader_beyond_m[index] || !window.valid[index]) {
      window.valid[index] = true;
      window.leader_beyond_m[index] = beyond;
      window.boundary_y_at_leader_m[index] = boundary_y;
      window.s_begin_m[index] = -back_m;
      window.s_end_m[index] =
          std::min(max_range_m, leader_x + forward_m);
    }
  }
  return window;
}

bool IsBoundarySideUntrusted(const BoundaryUntrustWindow& window, int side) {
  if (!window.enabled || side == 0) {
    return false;
  }
  return window.valid[SideToIndex(side)];
}

bool IsBoundaryPointUntrusted(const BoundaryUntrustWindow& window, int side,
                              double point_x_m) {
  if (!IsBoundarySideUntrusted(window, side) || !std::isfinite(point_x_m)) {
    return false;
  }
  const int index = SideToIndex(side);
  return point_x_m >= window.s_begin_m[index] &&
         point_x_m <= window.s_end_m[index];
}

}  // namespace safety_guardian
}  // namespace deepway