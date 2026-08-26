/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/action/lateral_escape/lateral_escape_scene.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace deepway {
namespace safety_guardian {
namespace {

namespace geom = ::deepway::safety_guardian::geometry;
using geom::Point2D;
using geom::Polygon2D;

Point2D ToPoint(const WorldModelTrajectoryPoint& point) {
  return Point2D{point.x, point.y};
}

Point2D ToPoint(const WorldModelOccPoint& point) {
  return Point2D{point.x, point.y};
}

bool IsUsableTrajectoryPoint(const WorldModelTrajectoryPoint& point) {
  return geom::IsFinite(point.x) && geom::IsFinite(point.y) &&
         geom::IsFinite(point.s);
}

bool BuildObstaclePolygon(const WorldModelObstacle& obstacle,
                          Polygon2D* polygon) {
  if (polygon == nullptr || !geom::IsFinite(obstacle.x) ||
      !geom::IsFinite(obstacle.y)) {
    return false;
  }
  const double half_length = obstacle.length * 0.5;
  const double half_width = obstacle.width * 0.5;
  const double heading =
      geom::IsFinite(obstacle.heading) ? obstacle.heading : 0.0;
  *polygon = geom::BuildOrientedBox(Point2D{obstacle.x, obstacle.y}, heading,
                                    half_length, half_width);
  return true;
}

void AppendPredictionObstaclesForLateralEscape(
    const std::vector<WorldModelObstacle>& obstacles,
    bool preserve_velocity,
    std::vector<LateralEscapeObstaclePolygon>* polygons) {
  if (polygons == nullptr) {
    return;
  }
  for (const auto& obstacle : obstacles) {
    LateralEscapeObstaclePolygon debug_obstacle;
    if (BuildObstaclePolygon(obstacle, &debug_obstacle.polygon)) {
      debug_obstacle.has_velocity = preserve_velocity;
      if (preserve_velocity) {
        debug_obstacle.vx = obstacle.vx;
        debug_obstacle.vy = obstacle.vy;
      }
      polygons->emplace_back(std::move(debug_obstacle));
    }
  }
}

bool BuildOccPolygon(const WorldModelOccPolygon& occ_polygon,
                     Polygon2D* polygon) {
  if (polygon == nullptr) {
    return false;
  }
  polygon->clear();
  polygon->reserve(occ_polygon.points.size());
  for (const auto& point : occ_polygon.points) {
    const Point2D converted = ToPoint(point);
    if (geom::IsFinitePoint(converted)) {
      polygon->emplace_back(converted);
    }
  }
  return !polygon->empty();
}

void AppendOccPolygonsForLateralEscape(
    const std::vector<WorldModelOccPolygon>& occ_polygons,
    std::vector<LateralEscapeObstaclePolygon>* polygons) {
  if (polygons == nullptr) {
    return;
  }
  for (const auto& occ_polygon : occ_polygons) {
    LateralEscapeObstaclePolygon debug_obstacle;
    if (BuildOccPolygon(occ_polygon, &debug_obstacle.polygon)) {
      debug_obstacle.has_velocity = occ_polygon.has_velocity;
      debug_obstacle.vx = occ_polygon.vx;
      debug_obstacle.vy = occ_polygon.vy;
      polygons->emplace_back(std::move(debug_obstacle));
    }
  }
}

bool IsDynamicObstaclePolygon(const LateralEscapeObstaclePolygon& obstacle) {
  return obstacle.has_velocity && std::hypot(obstacle.vx, obstacle.vy) > 0.2;
}

Polygon2D TranslatePolygon(const Polygon2D& polygon, double dx, double dy) {
  Polygon2D translated;
  translated.reserve(polygon.size());
  for (const auto& point : polygon) {
    translated.push_back(Point2D{point.x + dx, point.y + dy});
  }
  return translated;
}

Polygon2D ObstaclePolygonAtTime(const LateralEscapeObstaclePolygon& obstacle,
                                double time_sec) {
  if (!IsDynamicObstaclePolygon(obstacle) || !geom::IsFinite(time_sec) ||
      time_sec <= 0.0) {
    return obstacle.polygon;
  }
  return TranslatePolygon(obstacle.polygon, obstacle.vx * time_sec,
                          obstacle.vy * time_sec);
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

Bounds2D ComputeTrajectoryBounds(
    const std::vector<WorldModelTrajectoryPoint>& trajectory_points) {
  Bounds2D bounds;
  for (const auto& point : trajectory_points) {
    IncludePointInBounds(ToPoint(point), &bounds);
  }
  return bounds;
}

Bounds2D ComputePolygonBounds(const Polygon2D& polygon) {
  Bounds2D bounds;
  for (const auto& point : polygon) {
    IncludePointInBounds(point, &bounds);
  }
  return bounds;
}

Bounds2D ComputeObstacleSearchBounds(
    const LateralEscapeObstaclePolygon& obstacle,
    double horizon_sec) {
  Bounds2D bounds = ComputePolygonBounds(obstacle.polygon);
  if (IsDynamicObstaclePolygon(obstacle) && geom::IsFinite(horizon_sec) &&
      horizon_sec > 0.0) {
    const auto future_polygon =
        ObstaclePolygonAtTime(obstacle, std::max(0.0, horizon_sec));
    const Bounds2D future_bounds = ComputePolygonBounds(future_polygon);
    if (future_bounds.valid) {
      bounds.valid = true;
      bounds.min_x = std::min(bounds.min_x, future_bounds.min_x);
      bounds.max_x = std::max(bounds.max_x, future_bounds.max_x);
      bounds.min_y = std::min(bounds.min_y, future_bounds.min_y);
      bounds.max_y = std::max(bounds.max_y, future_bounds.max_y);
    }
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

}  // namespace

std::vector<WorldModelTrajectoryPoint> CollectLateralEscapeTrajectoryPoints(
    const EgoPredictedTrajectory& ego_predicted_trajectory) {
  std::vector<WorldModelTrajectoryPoint> trajectory_points;
  const auto source_trajectory =
      ego_predicted_trajectory.SamplesAsTrajectory();
  trajectory_points.reserve(source_trajectory.size());
  for (const auto& point : source_trajectory) {
    if (IsUsableTrajectoryPoint(point)) {
      trajectory_points.emplace_back(point);
    }
  }
  return trajectory_points;
}

std::vector<WorldModelTrajectoryPoint> BuildLateralEscapeSearchTrajectoryPoints(
    const std::vector<WorldModelTrajectoryPoint>& trajectory_points,
    const LateralEscapeConfig& escape_config) {
  constexpr double kMinSearchSampleStepM = 1.0;
  std::vector<WorldModelTrajectoryPoint> search_points;
  if (trajectory_points.empty()) {
    return search_points;
  }

  search_points.reserve(trajectory_points.size());
  bool has_last_selected = false;
  double last_selected_s = 0.0;
  WorldModelTrajectoryPoint last_in_window;
  bool has_last_in_window = false;
  for (const auto& point : trajectory_points) {
    if (!IsUsableTrajectoryPoint(point) || point.s < 0.0 ||
        point.s > escape_config.max_consider_path_s_m) {
      continue;
    }
    last_in_window = point;
    has_last_in_window = true;
    if (!has_last_selected ||
        point.s - last_selected_s >= kMinSearchSampleStepM) {
      search_points.emplace_back(point);
      last_selected_s = point.s;
      has_last_selected = true;
    }
  }

  if (has_last_in_window &&
      (search_points.empty() ||
       std::fabs(search_points.back().s - last_in_window.s) >
           geom::kEpsilon)) {
    search_points.emplace_back(last_in_window);
  }
  return search_points;
}

std::vector<LateralEscapeObstaclePolygon>
CollectLateralEscapeObstaclePolygons(const WorldModel& world_model) {
  std::vector<LateralEscapeObstaclePolygon> polygons;
  AppendPredictionObstaclesForLateralEscape(
      world_model.QueryStaticPredictionObstacles(), false, &polygons);
  AppendPredictionObstaclesForLateralEscape(
      world_model.QueryDynamicPredictionObstacles(), true, &polygons);
  AppendOccPolygonsForLateralEscape(world_model.QueryStaticOccPolygons(),
                                    &polygons);
  AppendOccPolygonsForLateralEscape(world_model.QueryDynamicOccPolygons(),
                                    &polygons);
  return polygons;
}

std::vector<LateralEscapeObstaclePolygon>
FilterLateralEscapeObstaclePolygonsForSearch(
    const std::vector<LateralEscapeObstaclePolygon>& obstacle_polygons,
    const std::vector<WorldModelTrajectoryPoint>& trajectory_points,
    const LateralEscapeConfig& escape_config,
    const PredictionObstacleCollisionConfig& collision_config) {
  if (obstacle_polygons.empty() || trajectory_points.empty()) {
    return {};
  }

  const Bounds2D trajectory_bounds = ComputeTrajectoryBounds(trajectory_points);
  if (!trajectory_bounds.valid) {
    return obstacle_polygons;
  }

  const double expansion_m =
      std::max(0.0, escape_config.lateral_shift_m) +
      std::max(0.0, escape_config.required_clearance_m) +
      std::max(0.0, escape_config.lateral_buffer_m) +
      std::max(std::max(0.0, collision_config.ego_half_width_m),
               std::max(std::max(0.0, collision_config.ego_front_offset_m),
                        std::max(0.0, collision_config.ego_rear_offset_m)));

  const double horizon_sec = trajectory_points.empty()
                                 ? 0.0
                                 : std::max(0.0, trajectory_points.back()
                                                      .relative_time);
  std::vector<LateralEscapeObstaclePolygon> filtered;
  filtered.reserve(obstacle_polygons.size());
  for (const auto& obstacle : obstacle_polygons) {
    const Bounds2D polygon_bounds =
        ComputeObstacleSearchBounds(obstacle, horizon_sec);
    if (BoundsOverlapWithExpansion(trajectory_bounds, polygon_bounds,
                                   expansion_m)) {
      filtered.emplace_back(obstacle);
    }
  }
  return filtered;
}

}  // namespace safety_guardian
}  // namespace deepway
