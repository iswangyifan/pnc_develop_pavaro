/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/planning/planner_road_departure_check.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>

#include "common/geometry/geometry2d.h"
#include "common/logger.h"

namespace deepway {
namespace safety_guardian {
namespace {

namespace geom = ::deepway::safety_guardian::geometry;

struct VehiclePoint {
  double x = 0.0;
  double y = 0.0;
};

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

geom::Point2D WorldToVehicle(const geom::Point2D& world, const EgoState& ego) {
  const double dx = world.x - ego.loc_x;
  const double dy = world.y - ego.loc_y;
  const double c = std::cos(ego.loc_heading);
  const double s = std::sin(ego.loc_heading);
  return geom::Point2D{dx * c + dy * s, -dx * s + dy * c};
}

void AppendPolygonVertices(const geom::Polygon2D& polygon, const EgoState& ego,
                           bool convert_from_world,
                           std::vector<VehiclePoint>* vertices) {
  if (vertices == nullptr) {
    return;
  }
  for (const auto& point : polygon) {
    if (!geom::IsFinitePoint(point)) {
      continue;
    }
    const geom::Point2D vehicle =
        convert_from_world ? WorldToVehicle(point, ego) : point;
    if (!std::isfinite(vehicle.x) || !std::isfinite(vehicle.y)) {
      continue;
    }
    vertices->push_back(VehiclePoint{vehicle.x, vehicle.y});
  }
}

std::vector<VehiclePoint> CollectEgoEdges(const Frame& frame,
                                          const PlanningMonitorConfig& config) {
  std::vector<VehiclePoint> vertices;
  const bool has_ego = frame.ego_model().HasState();
  const auto& world_model = frame.world_model();
  if (has_ego && world_model.HasEgoRegionMap()) {
    const auto& ego = frame.ego_model().State();
    const auto& regions = world_model.QueryEgoRegionMap();
    AppendPolygonVertices(regions.tractor_polygon, ego, true, &vertices);
    AppendPolygonVertices(regions.trailer_polygon, ego, true, &vertices);
  }
  if (vertices.empty()) {
    const double half_width = std::max(0.0, config.road_departure_ego_half_width_m);
    vertices.push_back(VehiclePoint{0.0, half_width});
    vertices.push_back(VehiclePoint{0.0, -half_width});
  }
  return vertices;
}

bool InterpolateYAtX(const WorldModelLaneLine& line, double target_x,
                     double max_abs_x_m, double* y_at_x) {
  if (y_at_x == nullptr || line.points.size() < 2) {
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

bool FindLaneBoundaryY(const WorldModel& world_model, double target_x,
                       const PlanningMonitorConfig& config, int side,
                       double* y_at_x) {
  if (y_at_x == nullptr || side == 0) {
    return false;
  }
  bool found = false;
  double best_y = side > 0 ? std::numeric_limits<double>::infinity()
                           : -std::numeric_limits<double>::infinity();
  for (const auto& line : world_model.QueryLaneLines()) {
    if (!IsRoadBoundaryType(line.type)) {
      continue;
    }
    const int explicit_side = ExplicitBoundarySide(line.type);
    if (explicit_side != 0 && explicit_side != side) {
      continue;
    }
    double y = 0.0;
    if (!InterpolateYAtX(line, target_x, config.road_departure_max_abs_sample_x_m,
                         &y)) {
      continue;
    }
    if (std::fabs(y) > config.road_departure_max_abs_boundary_l_m) {
      continue;
    }
    const int inferred_side = y >= 0.0 ? 1 : -1;
    if (explicit_side == 0 && inferred_side != side) {
      continue;
    }
    if (side > 0 && y <= 0.0) {
      continue;
    }
    if (side < 0 && y >= 0.0) {
      continue;
    }
    // Innermost physical edge on this side.
    if (side > 0 && y < best_y) {
      found = true;
      best_y = y;
    } else if (side < 0 && y > best_y) {
      found = true;
      best_y = y;
    }
  }
  if (!found) {
    return false;
  }
  *y_at_x = best_y;
  return true;
}

const FreeSpaceSample* NearestFreespaceSample(const FreeSpace& freespace,
                                              double max_abs_s_m) {
  const FreeSpaceSample* best = nullptr;
  double best_abs_s = std::numeric_limits<double>::infinity();
  for (const auto& sample : freespace.samples) {
    if (!sample.valid || !sample.has_road_boundary || !std::isfinite(sample.s)) {
      continue;
    }
    const double abs_s = std::fabs(sample.s);
    if (abs_s > max_abs_s_m) {
      continue;
    }
    if (abs_s < best_abs_s) {
      best_abs_s = abs_s;
      best = &sample;
    }
  }
  return best;
}

}  // namespace

void PlannerRoadDepartureCheck::Reset() { consecutive_hit_frames_ = 0; }

bool PlannerRoadDepartureCheck::EvaluateLaneBoundary(
    const Frame& frame, const PlanningMonitorConfig& config, std::string* side,
    double* exceed_m) const {
  const auto& world_model = frame.world_model();
  if (!world_model.HasLaneLines()) {
    return false;
  }
  const double margin = config.road_departure_margin_m;
  for (const auto& vertex : CollectEgoEdges(frame, config)) {
    double left_y = 0.0;
    if (FindLaneBoundaryY(world_model, vertex.x, config, 1, &left_y) &&
        vertex.y >= left_y - margin) {
      if (side != nullptr) {
        *side = "left";
      }
      if (exceed_m != nullptr) {
        *exceed_m = vertex.y - left_y;
      }
      return true;
    }
    double right_y = 0.0;
    if (FindLaneBoundaryY(world_model, vertex.x, config, -1, &right_y) &&
        vertex.y <= right_y + margin) {
      if (side != nullptr) {
        *side = "right";
      }
      if (exceed_m != nullptr) {
        *exceed_m = right_y - vertex.y;
      }
      return true;
    }
  }
  return false;
}

bool PlannerRoadDepartureCheck::EvaluateFreespace(
    const Frame& frame, const PlanningMonitorConfig& config, std::string* side,
    double* exceed_m) const {
  const auto& freespace = frame.world_model().freespace;
  if (!freespace.valid || freespace.used_default_road_boundary) {
    return false;
  }
  const FreeSpaceSample* sample = NearestFreespaceSample(
      freespace, config.road_departure_max_freespace_s_m);
  if (sample == nullptr) {
    return false;
  }
  const double margin = config.road_departure_margin_m;
  double left_edge = -std::numeric_limits<double>::infinity();
  double right_edge = std::numeric_limits<double>::infinity();
  for (const auto& vertex : CollectEgoEdges(frame, config)) {
    left_edge = std::max(left_edge, vertex.y);
    right_edge = std::min(right_edge, vertex.y);
  }
  if (left_edge >= sample->road_left_l - margin) {
    if (side != nullptr) {
      *side = "left";
    }
    if (exceed_m != nullptr) {
      *exceed_m = left_edge - sample->road_left_l;
    }
    return true;
  }
  if (right_edge <= sample->road_right_l + margin) {
    if (side != nullptr) {
      *side = "right";
    }
    if (exceed_m != nullptr) {
      *exceed_m = sample->road_right_l - right_edge;
    }
    return true;
  }
  return false;
}

PlanningMonitorCheckResult PlannerRoadDepartureCheck::Check(
    const Frame& frame, const PlanningMonitorConfig& config) {
  PlanningMonitorCheckResult result;
  result.target_id = "planner_road_departure";
  if (!config.road_departure_enabled) {
    consecutive_hit_frames_ = 0;
    return result;
  }

  std::string side;
  double exceed_m = 0.0;
  const bool lane_hit = EvaluateLaneBoundary(frame, config, &side, &exceed_m);
  std::string freespace_side;
  double freespace_exceed_m = 0.0;
  const bool freespace_hit =
      EvaluateFreespace(frame, config, &freespace_side, &freespace_exceed_m);
  const bool raw_hit = lane_hit || freespace_hit;
  if (!lane_hit && freespace_hit) {
    side = freespace_side;
    exceed_m = freespace_exceed_m;
  }

  const std::size_t required =
      std::max<std::size_t>(1, config.road_departure_consecutive_frames);
  if (raw_hit) {
    ++consecutive_hit_frames_;
  } else {
    consecutive_hit_frames_ = 0;
  }
  if (consecutive_hit_frames_ < required) {
    return result;
  }

  result.triggered = true;
  result.code = "PLANNER_ROAD_DEPARTURE";
  result.side = side;
  result.metric_name = "road_boundary_exceed";
  result.metric = exceed_m;
  result.metric_unit = "m";
  result.duration_sec = static_cast<double>(consecutive_hit_frames_);
  std::ostringstream stream;
  stream << "planning monitor road departure: side=" << side
         << " source=" << (lane_hit ? "lane_boundary" : "freespace")
         << " exceed_m=" << exceed_m
         << " consecutive_frames=" << consecutive_hit_frames_;
  result.reason = stream.str();
  if (consecutive_hit_frames_ == required) {
    AINFO << result.reason;
  }
  return result;
}

}  // namespace safety_guardian
}  // namespace deepway
