/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/action/lateral_escape/lateral_escape_path.h"

#include <algorithm>
#include <cmath>

namespace deepway {
namespace safety_guardian {
namespace {

namespace geom = ::deepway::safety_guardian::geometry;
using geom::Point2D;
using geom::Polygon2D;

Point2D ToPoint(const WorldModelTrajectoryPoint& point) {
  return Point2D{point.x, point.y};
}

LateralEscapePathPoint ToPathPoint(const WorldModelTrajectoryPoint& point) {
  LateralEscapePathPoint path_point;
  path_point.x = point.x;
  path_point.y = point.y;
  path_point.theta = point.theta;
  path_point.s = point.s;
  path_point.v = point.v;
  path_point.relative_time = point.relative_time;
  return path_point;
}

bool IsUsableTrajectoryPoint(const WorldModelTrajectoryPoint& point) {
  return geom::IsFinite(point.x) && geom::IsFinite(point.y) &&
         geom::IsFinite(point.s);
}

bool SegmentTouchesPathWindow(const WorldModelTrajectoryPoint& start,
                              const WorldModelTrajectoryPoint& end,
                              double max_consider_path_s_m) {
  return std::max(start.s, end.s) >= 0.0 &&
         std::min(start.s, end.s) <= max_consider_path_s_m;
}

bool BuildDirection(const WorldModelTrajectoryPoint& start,
                    const WorldModelTrajectoryPoint& end,
                    Point2D* direction) {
  if (direction == nullptr) {
    return false;
  }
  const Point2D start_point = ToPoint(start);
  const Point2D end_point = ToPoint(end);
  const double dx = end_point.x - start_point.x;
  const double dy = end_point.y - start_point.y;
  const double length = std::hypot(dx, dy);
  if (length > geom::kEpsilon) {
    direction->x = dx / length;
    direction->y = dy / length;
    return true;
  }
  if (geom::IsFinite(start.theta)) {
    direction->x = std::cos(start.theta);
    direction->y = std::sin(start.theta);
    return true;
  }
  if (geom::IsFinite(end.theta)) {
    direction->x = std::cos(end.theta);
    direction->y = std::sin(end.theta);
    return true;
  }
  return false;
}

WorldModelTrajectoryPoint ShiftPoint(const WorldModelTrajectoryPoint& point,
                                     const Point2D& direction,
                                     double lateral_shift_m) {
  WorldModelTrajectoryPoint shifted = point;
  const Point2D normal{-direction.y, direction.x};
  shifted.x += normal.x * lateral_shift_m;
  shifted.y += normal.y * lateral_shift_m;
  return shifted;
}

double SmoothStep(double value) {
  const double t = geom::Clamp(value, 0.0, 1.0);
  return t * t * (3.0 - 2.0 * t);
}

double EscapeRampS(double lateral_shift_m) {
  constexpr double kMinRampS = 8.0;
  constexpr double kMaxRampS = 18.0;
  return geom::Clamp(std::max(0.0, lateral_shift_m) * 4.0, kMinRampS,
                     kMaxRampS);
}

double SignedLateralShiftAtS(double path_s, int direction_sign,
                             double lateral_shift_m) {
  if (direction_sign == 0 || lateral_shift_m <= geom::kEpsilon) {
    return 0.0;
  }
  return static_cast<double>(direction_sign) * std::max(0.0, lateral_shift_m) *
         SmoothStep(std::max(0.0, path_s) / EscapeRampS(lateral_shift_m));
}

bool BuildShiftedSweptVehiclePolygon(
    const WorldModelTrajectoryPoint& start,
    const WorldModelTrajectoryPoint& end,
    const LateralEscapeConfig& escape_config,
    const PredictionObstacleCollisionConfig& collision_config,
    int direction_sign,
    double lateral_shift_magnitude,
    Polygon2D* polygon) {
  if (polygon == nullptr || direction_sign == 0) {
    return false;
  }
  Point2D direction;
  if (!BuildDirection(start, end, &direction)) {
    return false;
  }
  const auto shifted_start = ShiftPoint(
      start, direction,
      SignedLateralShiftAtS(start.s, direction_sign, lateral_shift_magnitude));
  const auto shifted_end = ShiftPoint(
      end, direction,
      SignedLateralShiftAtS(end.s, direction_sign, lateral_shift_magnitude));
  const double fallback_heading = std::atan2(direction.y, direction.x);
  const double start_heading =
      geom::IsFinite(start.theta) ? start.theta : fallback_heading;
  const double end_heading =
      geom::IsFinite(end.theta) ? end.theta : fallback_heading;
  const double half_width = std::max(
      0.0, collision_config.ego_half_width_m + escape_config.lateral_buffer_m);
  geom::Pose2D start_pose;
  start_pose.position = ToPoint(shifted_start);
  start_pose.heading = start_heading;
  geom::Pose2D end_pose;
  end_pose.position = ToPoint(shifted_end);
  end_pose.heading = end_heading;
  *polygon = geom::BuildCornerSampledSweptBox(
      start_pose, end_pose,
      std::max(0.0, collision_config.ego_front_offset_m),
      std::max(0.0, collision_config.ego_rear_offset_m), half_width);
  return !polygon->empty();
}

}  // namespace

std::vector<LateralEscapePathPoint> BuildLateralEscapeAvoidancePath(
    const std::vector<WorldModelTrajectoryPoint>& trajectory_points,
    int direction_sign,
    double lateral_shift_m,
    const LateralEscapeConfig& escape_config) {
  std::vector<LateralEscapePathPoint> path;
  if (trajectory_points.empty() || direction_sign == 0 ||
      lateral_shift_m <= geom::kEpsilon) {
    return path;
  }

  path.reserve(trajectory_points.size());
  for (std::size_t i = 0; i < trajectory_points.size(); ++i) {
    const auto& point = trajectory_points[i];
    if (!IsUsableTrajectoryPoint(point) || point.s < 0.0 ||
        point.s > escape_config.max_consider_path_s_m) {
      continue;
    }

    Point2D direction;
    bool has_direction = false;
    if (i + 1 < trajectory_points.size()) {
      has_direction =
          BuildDirection(point, trajectory_points[i + 1], &direction);
    }
    if (!has_direction && i > 0) {
      has_direction =
          BuildDirection(trajectory_points[i - 1], point, &direction);
    }
    if (!has_direction) {
      continue;
    }

    const double signed_shift =
        SignedLateralShiftAtS(point.s, direction_sign, lateral_shift_m);
    const auto shifted = ShiftPoint(point, direction, signed_shift);
    path.emplace_back(ToPathPoint(shifted));
  }

  for (std::size_t i = 1; i < path.size(); ++i) {
    const double dx = path[i].x - path[i - 1].x;
    const double dy = path[i].y - path[i - 1].y;
    if (std::hypot(dx, dy) > geom::kEpsilon) {
      path[i - 1].theta = std::atan2(dy, dx);
    }
  }
  if (path.size() >= 2) {
    path.back().theta = path[path.size() - 2].theta;
  }
  return path;
}

std::vector<Polygon2D> BuildLateralEscapeShiftedSweptPolygons(
    const std::vector<WorldModelTrajectoryPoint>& trajectory_points,
    const LateralEscapeConfig& escape_config,
    const PredictionObstacleCollisionConfig& collision_config,
    int direction_sign,
    double lateral_shift_m) {
  std::vector<Polygon2D> swept_polygons;
  if (trajectory_points.empty()) {
    return swept_polygons;
  }

  if (trajectory_points.size() == 1) {
    const auto& point = trajectory_points.front();
    if (point.s >= 0.0 && point.s <= escape_config.max_consider_path_s_m) {
      Polygon2D swept_polygon;
      if (BuildShiftedSweptVehiclePolygon(
              point, point, escape_config, collision_config, direction_sign,
              lateral_shift_m, &swept_polygon)) {
        swept_polygons.emplace_back(swept_polygon);
      }
    }
    return swept_polygons;
  }

  for (std::size_t i = 1; i < trajectory_points.size(); ++i) {
    const auto& start = trajectory_points[i - 1];
    const auto& end = trajectory_points[i];
    if (!SegmentTouchesPathWindow(start, end,
                                  escape_config.max_consider_path_s_m)) {
      continue;
    }
    Polygon2D swept_polygon;
    if (BuildShiftedSweptVehiclePolygon(
            start, end, escape_config, collision_config, direction_sign,
            lateral_shift_m, &swept_polygon)) {
      swept_polygons.emplace_back(swept_polygon);
    }
  }
  return swept_polygons;
}

}  // namespace safety_guardian
}  // namespace deepway

