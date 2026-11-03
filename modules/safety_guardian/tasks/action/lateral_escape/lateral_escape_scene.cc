/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/action/lateral_escape/lateral_escape_scene.h"
#include "common/world/prediction_obstacle_utils.h"
#include "common/geometry/prediction_obstacle_path_collision.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <utility>

#include "common/geometry/collision_buffer.h"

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
                          double obstacle_buffer_m, Polygon2D* polygon) {
  if (polygon == nullptr || !geom::IsFinite(obstacle.x) ||
      !geom::IsFinite(obstacle.y)) {
    return false;
  }
  const double buffer = CollisionBufferOrZero(obstacle_buffer_m);
  const double half_length = obstacle.length * 0.5 + buffer;
  const double half_width = obstacle.width * 0.5 + buffer;
  const double heading =
      geom::IsFinite(obstacle.heading) ? obstacle.heading : 0.0;
  *polygon = geom::BuildOrientedBox(Point2D{obstacle.x, obstacle.y}, heading,
                                    half_length, half_width);
  return true;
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
    const std::vector<WorldModelOccPolygon>& occ_polygons, double occ_buffer_m,
    std::vector<LateralEscapeObstaclePolygon>* polygons) {
  if (polygons == nullptr) {
    return;
  }
  for (std::size_t pi = 0; pi < occ_polygons.size(); ++pi) {
    const auto& occ_polygon = occ_polygons[pi];
    LateralEscapeObstaclePolygon debug_obstacle;
    if (occ_polygon.collision_info.has_collision &&
        geom::IsFinite(occ_polygon.collision_info.ttc_sec) &&
        occ_polygon.collision_info.ttc_sec <= geom::kEpsilon) {
      debug_obstacle.collision_check_start_time_sec =
          kInitialOverlapCollisionCheckStartSec;
    }
    if (BuildOccPolygon(occ_polygon, &debug_obstacle.polygon)) {
      debug_obstacle.polygon = geom::InflatePolygon(
          debug_obstacle.polygon, CollisionBufferOrZero(occ_buffer_m));
      debug_obstacle.source_id =
          occ_polygon.has_occ_source_index
              ? ("occ_polygon:" + std::to_string(occ_polygon.occ_source_index))
              : ("occ_polygon:" + std::to_string(pi));
      debug_obstacle.has_velocity =
          !occ_polygon.is_static && occ_polygon.has_velocity;
      if (debug_obstacle.has_velocity) {
        debug_obstacle.vx = occ_polygon.vx;
        debug_obstacle.vy = occ_polygon.vy;
      }
      debug_obstacle.has_acceleration = occ_polygon.has_acceleration;
      debug_obstacle.ax = occ_polygon.ax;
      debug_obstacle.ay = occ_polygon.ay;
      polygons->emplace_back(std::move(debug_obstacle));
    }
  }
}

bool IsDynamicObstaclePolygon(const LateralEscapeObstaclePolygon& obstacle) {
  if (obstacle.selected_trajectory != nullptr) return true;
  const bool moving_v =
      obstacle.has_velocity && std::hypot(obstacle.vx, obstacle.vy) > 0.2;
  const bool moving_a =
      obstacle.has_acceleration && std::hypot(obstacle.ax, obstacle.ay) > 0.2;
  return moving_v || moving_a;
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
  if (obstacle.selected_trajectory != nullptr) {
    WorldModelObstacle::TrajectoryPoint pose;
    if (!SampleSelectedPredictionTrajectory(*obstacle.selected_trajectory,
                                            time_sec, &pose)) return {};
    return geom::BuildOrientedBox({pose.x, pose.y}, pose.theta,
        obstacle.prediction_half_length_m, obstacle.prediction_half_width_m);
  }
  if (!IsDynamicObstaclePolygon(obstacle) || !geom::IsFinite(time_sec) ||
      time_sec <= 0.0) {
    return obstacle.polygon;
  }
  const double ax = obstacle.has_acceleration ? obstacle.ax : 0.0;
  const double ay = obstacle.has_acceleration ? obstacle.ay : 0.0;
  const double dx = obstacle.vx * time_sec + 0.5 * ax * time_sec * time_sec;
  const double dy = obstacle.vy * time_sec + 0.5 * ay * time_sec * time_sec;
  return TranslatePolygon(obstacle.polygon, dx, dy);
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
  if (obstacle.selected_trajectory != nullptr) {
    for (const auto& point : obstacle.selected_trajectory->points) {
      if (point.relative_time > horizon_sec) break;
      const auto polygon = ObstaclePolygonAtTime(obstacle, point.relative_time);
      for (const auto& p : polygon) IncludePointInBounds(p, &bounds);
    }
  }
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

Polygon2D BuildCurrentEgoCollisionPolygon(
    const std::vector<WorldModelTrajectoryPoint>& trajectory_points,
    const EgoGeometryConfig& ego_geometry) {
  for (const auto& point : trajectory_points) {
    if (!IsUsableTrajectoryPoint(point)) {
      continue;
    }
    double front_m = ego_geometry.ego_front_offset_m;
    double rear_m = ego_geometry.ego_rear_offset_m;
    double half_width_m = ego_geometry.ego_half_width_m;
    AddCollisionBufferToExtents(ego_geometry.collision_buffer_m, &front_m,
                                &rear_m, &half_width_m);
    const double heading = geom::IsFinite(point.theta) ? point.theta : 0.0;
    return geom::BuildVehicleBoxFromReference(ToPoint(point), heading, front_m,
                                              rear_m, half_width_m);
  }
  return {};
}

bool ObstacleOverlapsCurrentEgo(const LateralEscapeObstaclePolygon& obstacle,
                                const Polygon2D& ego_polygon) {
  if (ego_polygon.size() < 3 || obstacle.polygon.size() < 3) {
    return false;
  }
  return geom::DistancePolygonToPolygon(ego_polygon, obstacle.polygon) <=
         geom::kEpsilon;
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
CollectLateralEscapeObstaclePolygons(const WorldModel& world_model,
                                     const SafetyGuardianConfig& config) {
  return CollectLateralEscapeObstaclePolygons(world_model, config,
                                              std::string());
}

std::vector<LateralEscapeObstaclePolygon>
CollectLateralEscapeObstaclePolygons(
    const WorldModel& world_model, const SafetyGuardianConfig& config,
    const std::string& unbuffered_prediction_id) {
  std::vector<LateralEscapeObstaclePolygon> polygons;
  for (const auto& obstacle :
       world_model.QueryProcessedPredictionObstacles()) {
    LateralEscapeObstaclePolygon debug_obstacle;
    if (obstacle.collision_info.has_collision &&
        geom::IsFinite(obstacle.collision_info.ttc_sec) &&
        obstacle.collision_info.ttc_sec <= geom::kEpsilon) {
      debug_obstacle.collision_check_start_time_sec =
          kInitialOverlapCollisionCheckStartSec;
    }
    debug_obstacle.source_id = std::to_string(obstacle.id);
    const double buffer =
        debug_obstacle.source_id == unbuffered_prediction_id
            ? 0.0
            : PredictionObstacleBufferM(config.prediction_obstacle_collision,
                                        obstacle);
    if (!BuildObstaclePolygon(obstacle, buffer,
                              &debug_obstacle.polygon)) {
      continue;
    }
    if (!obstacle.is_static) {
      if (!obstacle.collision_prediction_cached ||
          obstacle.collision_prediction_trajectories.empty()) {
        debug_obstacle.prediction_unavailable = true;
        polygons.push_back(std::move(debug_obstacle));
        continue;
      }
      debug_obstacle.prediction_half_length_m = obstacle.length * 0.5 + buffer;
      debug_obstacle.prediction_half_width_m = obstacle.width * 0.5 + buffer;
      for (const auto& trajectory : obstacle.collision_prediction_trajectories) {
        if (trajectory.points.empty()) continue;
        auto selected = debug_obstacle;
        selected.has_velocity = true;
        selected.selected_trajectory = &trajectory;
        selected.polygon = ObstaclePolygonAtTime(selected, 0.0);
        polygons.push_back(std::move(selected));
      }
      continue;
    }
    debug_obstacle.has_velocity = !obstacle.is_static;
    if (debug_obstacle.has_velocity) {
      debug_obstacle.vx = obstacle.vx;
      debug_obstacle.vy = obstacle.vy;
    }
    debug_obstacle.has_acceleration = !obstacle.is_static && obstacle.has_acceleration;
    if (debug_obstacle.has_acceleration) {
      debug_obstacle.ax = obstacle.ax;
      debug_obstacle.ay = obstacle.ay;
    }
    polygons.emplace_back(std::move(debug_obstacle));
  }
  if (config.lateral_escape.search_candidate_occ_enabled) {
    AppendOccPolygonsForLateralEscape(world_model.QueryProcessedOccPolygons(),
                                      config.occ_collision.collision_buffer_m,
                                      &polygons);
  }
  return polygons;
}

std::vector<LateralEscapeObstaclePolygon>
FilterLateralEscapeObstaclePolygonsForSearch(
    const std::vector<LateralEscapeObstaclePolygon>& obstacle_polygons,
    const std::vector<WorldModelTrajectoryPoint>& trajectory_points,
    const LateralEscapeConfig& escape_config,
    const EgoGeometryConfig& ego_geometry,
    const std::string& force_include_source_id) {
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
      CollisionBufferOrZero(ego_geometry.collision_buffer_m) +
      std::max(std::max(0.0, ego_geometry.ego_half_width_m),
               std::max(std::max(0.0, ego_geometry.ego_front_offset_m),
                        std::max(0.0, ego_geometry.ego_rear_offset_m)));

  const double horizon_sec = trajectory_points.empty()
                                 ? 0.0
                                 : std::max(0.0, trajectory_points.back()
                                                      .relative_time);
  const bool time_cap_enabled =
      std::isfinite(escape_config.candidate_collision_horizon_sec) &&
      escape_config.candidate_collision_horizon_sec >= 0.0;
  const double moving_horizon_sec =
      time_cap_enabled
          ? std::min(horizon_sec, escape_config.candidate_collision_horizon_sec)
          : horizon_sec;
  const double static_horizon_sec =
      time_cap_enabled
          ? std::min(horizon_sec, kCandidateStaticCollisionHorizonSec)
          : horizon_sec;
  const Polygon2D current_ego =
      BuildCurrentEgoCollisionPolygon(trajectory_points, ego_geometry);
  std::vector<LateralEscapeObstaclePolygon> filtered;
  filtered.reserve(obstacle_polygons.size());
  for (const auto& obstacle : obstacle_polygons) {
    const bool current_overlap =
        ObstacleOverlapsCurrentEgo(obstacle, current_ego);
    const bool force_include =
        !force_include_source_id.empty() &&
        obstacle.source_id == force_include_source_id;
    const double collision_horizon_sec =
        obstacle.has_velocity ? moving_horizon_sec : static_horizon_sec;
    const Bounds2D polygon_bounds =
        ComputeObstacleSearchBounds(obstacle, collision_horizon_sec);
    if (current_overlap || force_include ||
        BoundsOverlapWithExpansion(trajectory_bounds, polygon_bounds,
                                   expansion_m)) {
      filtered.emplace_back(obstacle);
      if (current_overlap) {
        filtered.back().collision_check_start_time_sec =
            kInitialOverlapCollisionCheckStartSec;
      }
    }
  }
  return filtered;
}

}  // namespace safety_guardian
}  // namespace deepway
