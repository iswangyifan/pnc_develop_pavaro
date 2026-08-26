/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/action/lateral_escape/lateral_escape_lane.h"

#include <algorithm>

namespace deepway {
namespace safety_guardian {
namespace {

namespace geom = ::deepway::safety_guardian::geometry;
using geom::Point2D;
using geom::Polygon2D;

bool SearchTimedOut(
    const std::chrono::steady_clock::time_point& deadline) {
  return std::chrono::steady_clock::now() >= deadline;
}

Point2D ToPoint(const WorldModelLanePoint& point) {
  return Point2D{point.x, point.y};
}

bool IsRestrictedLaneLineType(const std::string& type) {
  return type.find("ROAD_BOUNDARY") != std::string::npos ||
         type.find("CURB") != std::string::npos ||
         type.find("GUARDRAIL") != std::string::npos ||
         type.find("SOLID") != std::string::npos;
}

bool IsRoadBoundaryType(const std::string& type) {
  return type.find("ROAD_BOUNDARY") != std::string::npos ||
         type.find("CURB") != std::string::npos ||
         type.find("GUARDRAIL") != std::string::npos;
}

struct Bounds2D {
  bool valid = false;
  double min_x = std::numeric_limits<double>::infinity();
  double max_x = -std::numeric_limits<double>::infinity();
  double min_y = std::numeric_limits<double>::infinity();
  double max_y = -std::numeric_limits<double>::infinity();
};

void IncludePointInBounds(const Point2D& point, Bounds2D* bounds) {
  if (bounds == nullptr || !geom::IsFinitePoint(point)) {
    return;
  }
  bounds->valid = true;
  bounds->min_x = std::min(bounds->min_x, point.x);
  bounds->max_x = std::max(bounds->max_x, point.x);
  bounds->min_y = std::min(bounds->min_y, point.y);
  bounds->max_y = std::max(bounds->max_y, point.y);
}

Bounds2D ComputePolygonBounds(const Polygon2D& polygon) {
  Bounds2D bounds;
  for (const auto& point : polygon) {
    IncludePointInBounds(point, &bounds);
  }
  return bounds;
}

bool BoundsOverlapWithExpansion(const Bounds2D& lhs, const Bounds2D& rhs,
                                double expansion_m) {
  if (!lhs.valid || !rhs.valid) {
    return false;
  }
  const double expansion = std::max(0.0, expansion_m);
  return lhs.min_x - expansion <= rhs.max_x &&
         lhs.max_x + expansion >= rhs.min_x &&
         lhs.min_y - expansion <= rhs.max_y &&
         lhs.max_y + expansion >= rhs.min_y;
}

Bounds2D ComputeSegmentBounds(const Point2D& start, const Point2D& end) {
  Bounds2D bounds;
  IncludePointInBounds(start, &bounds);
  IncludePointInBounds(end, &bounds);
  return bounds;
}

}  // namespace

LateralEscapeLaneConstraintCheck CheckLateralEscapeLaneConstraints(
    const WorldModel& world_model,
    const std::vector<Polygon2D>& shifted_swept_polygons,
    const LateralEscapeConfig& config,
    const std::chrono::steady_clock::time_point& deadline,
    LateralEscapeSideDebug* debug) {
  LateralEscapeLaneConstraintCheck check;
  check.has_lane_data = world_model.HasLaneLines();
  if (!check.has_lane_data) {
    check.valid = !config.require_lane_boundary;
    if (!check.valid) {
      check.blocked_reason = "no lane boundary data";
    }
    return check;
  }

  for (const auto& line : world_model.QueryLaneLines()) {
    if (SearchTimedOut(deadline)) {
      check.valid = false;
      check.blocked_reason = "lateral escape search timeout";
      return check;
    }
    if (IsRoadBoundaryType(line.type)) {
      check.has_road_boundary = true;
    }
    if (!IsRestrictedLaneLineType(line.type) || line.points.size() < 2) {
      continue;
    }
    for (std::size_t i = 1; i < line.points.size(); ++i) {
      if (debug != nullptr) {
        ++debug->lane_segment_count;
      }
      const Point2D segment_start = ToPoint(line.points[i - 1]);
      const Point2D segment_end = ToPoint(line.points[i]);
      if (!geom::IsFinitePoint(segment_start) ||
          !geom::IsFinitePoint(segment_end)) {
        continue;
      }
      const Bounds2D segment_bounds =
          ComputeSegmentBounds(segment_start, segment_end);
      for (const auto& polygon : shifted_swept_polygons) {
        if (SearchTimedOut(deadline)) {
          check.valid = false;
          check.blocked_reason = "lateral escape search timeout";
          return check;
        }
        const Bounds2D polygon_bounds = ComputePolygonBounds(polygon);
        if (!BoundsOverlapWithExpansion(
                segment_bounds, polygon_bounds,
                config.min_restricted_line_clearance_m)) {
          continue;
        }
        if (debug != nullptr) {
          ++debug->lane_precise_distance_count;
        }
        const double distance =
            geom::DistanceSegmentToPolygon(segment_start, segment_end,
                                           polygon);
        check.min_clearance_m = std::min(check.min_clearance_m, distance);
        if (distance <= config.min_restricted_line_clearance_m) {
          check.valid = false;
          check.blocked_reason = "restricted lane line " + line.id + " " +
                                 line.type + " clearance too small";
          return check;
        }
      }
    }
  }

  if (config.require_lane_boundary && !check.has_road_boundary) {
    check.valid = false;
    check.blocked_reason = "no road boundary line";
  }
  return check;
}

}  // namespace safety_guardian
}  // namespace deepway
