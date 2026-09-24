/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/builders/prediction_obstacle_enrichment.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_map>
#include <utility>

#include "common/geometry/geometry2d.h"

namespace deepway {
namespace safety_guardian {
namespace {

namespace geom = geometry;

constexpr double kEps = 1.0e-6;

struct EgoFrameAxes {
  double cos_h = 1.0;
  double sin_h = 0.0;
};

EgoFrameAxes MakeAxes(double heading) {
  return {std::cos(heading), std::sin(heading)};
}

// World vector -> ego frame (x forward, y left).
geom::Point2D WorldVectorToEgo(double world_x, double world_y,
                               const EgoFrameAxes& axes) {
  return {world_x * axes.cos_h + world_y * axes.sin_h,
          -world_x * axes.sin_h + world_y * axes.cos_h};
}

// World point -> ego frame relative to ego pose.
geom::Point2D WorldPointToEgo(double world_x, double world_y, double ego_x,
                              double ego_y, const EgoFrameAxes& axes) {
  return WorldVectorToEgo(world_x - ego_x, world_y - ego_y, axes);
}

// Ego velocity in the world frame.
// forward = (cos, sin), left = (-sin, cos).
geom::Point2D EgoVelocityWorld(const EgoState& ego) {
  const EgoFrameAxes axes = MakeAxes(ego.loc_heading);
  return {ego.speed_mps * axes.cos_h - ego.lateral_speed_mps * axes.sin_h,
          ego.speed_mps * axes.sin_h + ego.lateral_speed_mps * axes.cos_h};
}

geom::Point2D EgoAccelerationWorld(const EgoState& ego) {
  const EgoFrameAxes axes = MakeAxes(ego.loc_heading);
  return {ego.acceleration_mps2 * axes.cos_h -
              ego.lateral_acceleration_mps2 * axes.sin_h,
          ego.acceleration_mps2 * axes.sin_h +
              ego.lateral_acceleration_mps2 * axes.cos_h};
}

bool IsFiniteObstaclePose(const WorldModelObstacle& obstacle) {
  return std::isfinite(obstacle.x) && std::isfinite(obstacle.y) &&
         std::isfinite(obstacle.heading) && std::isfinite(obstacle.length) &&
         std::isfinite(obstacle.width);
}

geom::Polygon2D BuildObstaclePolygon(const WorldModelObstacle& obstacle) {
  if (!IsFiniteObstaclePose(obstacle)) {
    return {};
  }
  const double half_length = std::max(0.0, obstacle.length) * 0.5;
  const double half_width = std::max(0.0, obstacle.width) * 0.5;
  if (half_length <= kEps && half_width <= kEps) {
    return {{obstacle.x, obstacle.y}};
  }
  return geom::BuildOrientedBox({obstacle.x, obstacle.y}, obstacle.heading,
                                half_length, half_width);
}

void FillBoxCornersFromPolygon(const geom::Polygon2D& polygon,
                               WorldModelObstacle* obstacle) {
  // BuildOrientedBox order: FL, FR, RR, RL (front=+lon, left=+lat).
  if (obstacle == nullptr || polygon.size() < 4U) {
    return;
  }
  obstacle->box_corners.box_lt_x = polygon[0].x;
  obstacle->box_corners.box_lt_y = polygon[0].y;
  obstacle->box_corners.box_rt_x = polygon[1].x;
  obstacle->box_corners.box_rt_y = polygon[1].y;
  obstacle->box_corners.box_rb_x = polygon[2].x;
  obstacle->box_corners.box_rb_y = polygon[2].y;
  obstacle->box_corners.box_lb_x = polygon[3].x;
  obstacle->box_corners.box_lb_y = polygon[3].y;
}

// Half-size of the obstacle AABB projected onto ego longitudinal axis.
double ObstacleLongitudinalHalfExtent(double heading_rel_rad, double length,
                                      double width) {
  const double half_l = std::max(0.0, length) * 0.5;
  const double half_w = std::max(0.0, width) * 0.5;
  return std::abs(half_l * std::cos(heading_rel_rad)) +
         std::abs(half_w * std::sin(heading_rel_rad));
}

struct PathProjection {
  bool valid = false;
  double s = 0.0;
  double l = 0.0;
  double distance_m = std::numeric_limits<double>::infinity();
  double tangent_x = 1.0;
  double tangent_y = 0.0;
  double path_speed = 0.0;
};

bool ProjectPointToPath(
    double px, double py,
    const std::vector<WorldModelTrajectoryPoint>& path,
    PathProjection* projection, double s_min = -std::numeric_limits<double>::infinity(),
    double s_max = std::numeric_limits<double>::infinity()) {
  if (projection == nullptr || path.size() < 2U) {
    return false;
  }

  PathProjection best;
  double best_distance_sq = std::numeric_limits<double>::infinity();
  const bool use_s_window =
      std::isfinite(s_min) && std::isfinite(s_max) && s_max >= s_min;

  for (std::size_t i = 1; i < path.size(); ++i) {
    const auto& start = path[i - 1];
    const auto& end = path[i];
    if (!std::isfinite(start.x) || !std::isfinite(start.y) ||
        !std::isfinite(end.x) || !std::isfinite(end.y)) {
      continue;
    }
    if (use_s_window) {
      const double seg_s_min = std::min(start.s, end.s);
      const double seg_s_max = std::max(start.s, end.s);
      if (seg_s_max < s_min - kEps || seg_s_min > s_max + kEps) {
        continue;
      }
    }
    const double dx = end.x - start.x;
    const double dy = end.y - start.y;
    const double length_sq = dx * dx + dy * dy;
    if (length_sq <= kEps) {
      continue;
    }

    const double raw_t =
        ((px - start.x) * dx + (py - start.y) * dy) / length_sq;
    const double t = std::max(0.0, std::min(1.0, raw_t));
    const double proj_x = start.x + t * dx;
    const double proj_y = start.y + t * dy;
    const double err_x = px - proj_x;
    const double err_y = py - proj_y;
    const double distance_sq = err_x * err_x + err_y * err_y;
    if (distance_sq >= best_distance_sq) {
      continue;
    }

    const double length = std::sqrt(length_sq);
    best.valid = true;
    best.s = start.s + t * (end.s - start.s);
    best.tangent_x = dx / length;
    best.tangent_y = dy / length;
    // Left-positive lateral: rotate tangent by +90 deg -> (-ty, tx).
    best.l = err_x * (-best.tangent_y) + err_y * best.tangent_x;
    best.path_speed = start.v + t * (end.v - start.v);
    best.distance_m = std::sqrt(distance_sq);
    best_distance_sq = distance_sq;
  }

  if (!best.valid) {
    return false;
  }
  *projection = best;
  return true;
}

bool AcceptLocalFrenetProjection(const PathProjection& projection,
                                 double prev_sl_s,
                                 const PredictionObstacleEnrichmentOptions&
                                     options) {
  if (!projection.valid) {
    return false;
  }
  if (std::fabs(projection.s - prev_sl_s) >
      std::max(0.0, options.frenet_max_s_jump_m)) {
    return false;
  }
  return true;
}

bool ProjectPointToPathWithWarmStart(
    double px, double py,
    const std::vector<WorldModelTrajectoryPoint>& path,
    const PredictionObstacleEnrichmentOptions& options, const double* prev_sl_s,
    PathProjection* projection) {
  if (projection == nullptr) {
    return false;
  }
  if (prev_sl_s != nullptr && std::isfinite(*prev_sl_s) &&
      options.frenet_local_window_m > kEps) {
    const double half_window = options.frenet_local_window_m;
    PathProjection local;
    if (ProjectPointToPath(px, py, path, &local, *prev_sl_s - half_window,
                           *prev_sl_s + half_window) &&
        AcceptLocalFrenetProjection(local, *prev_sl_s, options)) {
      *projection = local;
      return true;
    }
  }
  return ProjectPointToPath(px, py, path, projection);
}

constexpr double kFrenetPathDedupM = 0.2;

bool IsFiniteWorldPose(const EgoState& ego) {
  return std::isfinite(ego.world_x) && std::isfinite(ego.world_y) &&
         std::isfinite(ego.world_heading);
}

WorldModelTrajectoryPoint HistoryPointToVehicle(
    const WorldModelHistoryPoint& point, const EgoState& ego) {
  WorldModelTrajectoryPoint converted;
  const EgoFrameAxes axes = MakeAxes(ego.world_heading);
  const geom::Point2D local =
      WorldPointToEgo(point.x, point.y, ego.world_x, ego.world_y, axes);
  converted.x = local.x;
  converted.y = local.y;
  converted.theta = geom::NormalizeAngle(point.theta - ego.world_heading);
  converted.v = point.v;
  converted.a = point.a;
  return converted;
}

void AppendFrenetPathPoint(const WorldModelTrajectoryPoint& point,
                           std::vector<WorldModelTrajectoryPoint>* path) {
  if (path == nullptr || !std::isfinite(point.x) || !std::isfinite(point.y)) {
    return;
  }
  if (!path->empty()) {
    const auto& last = path->back();
    if (std::hypot(point.x - last.x, point.y - last.y) <= kFrenetPathDedupM) {
      return;
    }
  }
  path->push_back(point);
}

void RecomputeFrenetPathS(std::vector<WorldModelTrajectoryPoint>* path) {
  if (path == nullptr || path->empty()) {
    return;
  }
  (*path)[0].s = 0.0;
  for (std::size_t i = 1; i < path->size(); ++i) {
    (*path)[i].s = (*path)[i - 1].s + std::hypot((*path)[i].x - (*path)[i - 1].x,
                                                 (*path)[i].y - (*path)[i - 1].y);
  }
  PathProjection ego_proj;
  if (!ProjectPointToPath(0.0, 0.0, *path, &ego_proj) || !ego_proj.valid) {
    return;
  }
  for (auto& point : *path) {
    point.s -= ego_proj.s;
  }
}

double SolveClosingTime(double gap_m, double closing_speed_mps,
                        double closing_accel_mps2,
                        double no_risk_time_sec) {
  // gap_m > 0 ahead; closing_speed_mps > 0 means distance decreasing.
  if (gap_m <= kEps || closing_speed_mps <= kEps) {
    return no_risk_time_sec;
  }
  if (std::abs(closing_accel_mps2) < 1.0e-3) {
    return std::min(no_risk_time_sec, gap_m / closing_speed_mps);
  }

  // s(t) = gap - v t - 0.5 a t^2 = 0, with v=closing_speed, a=closing_accel.
  // 0.5 a t^2 + v t - gap = 0
  const double a = 0.5 * closing_accel_mps2;
  const double b = closing_speed_mps;
  const double c = -gap_m;
  const double discriminant = b * b - 4.0 * a * c;
  if (discriminant < 0.0) {
    return no_risk_time_sec;
  }
  const double root = std::sqrt(discriminant);
  double ttc = no_risk_time_sec;
  if (std::abs(a) <= kEps) {
    return std::min(no_risk_time_sec, gap_m / closing_speed_mps);
  }
  const double t1 = (-b - root) / (2.0 * a);
  const double t2 = (-b + root) / (2.0 * a);
  if (t1 > kEps) {
    ttc = t1;
  }
  if (t2 > kEps) {
    ttc = std::min(ttc, t2);
  }
  return std::min(no_risk_time_sec, ttc);
}

// AABB reject first; precise polygon distance only when boxes may touch.
bool PolygonsOverlap(const geom::Polygon2D& lhs, const geom::Aabb2D& lhs_aabb,
                     const geom::Polygon2D& rhs) {
  if (lhs.empty() || rhs.empty() || !lhs_aabb.valid) {
    return false;
  }
  const geom::Aabb2D rhs_aabb = geom::ComputeAabb(rhs);
  if (!geom::AabbOverlap(lhs_aabb, rhs_aabb, 0.0)) {
    return false;
  }
  return geom::DistancePolygonToPolygon(lhs, rhs) <= kEps;
}

// Positive when the obstacle is closing toward ego centerline from that side.
double LateralClosingTowardEgo(bool left_side, double vel_y_rel) {
  return left_side ? -vel_y_rel : vel_y_rel;
}

bool PassesCrossingVelocityGate(bool left_side, double vel_y_rel,
                                const PredictionObstacleEnrichmentOptions&
                                    options) {
  const double lat_closing = LateralClosingTowardEgo(left_side, vel_y_rel);
  return lat_closing >= options.crossing_min_lat_closing_mps;
}

bool PassesCutInVelocityGate(bool left_side, double vel_y_rel,
                             double obstacle_forward_speed_mps,
                             const PredictionObstacleEnrichmentOptions&
                                 options) {
  const double lat_closing = LateralClosingTowardEgo(left_side, vel_y_rel);
  if (lat_closing < options.cut_in_min_lat_closing_mps) {
    return false;
  }
  // Same-direction traffic: absolute forward speed in ego frame.
  return obstacle_forward_speed_mps >= options.cut_in_min_forward_speed_mps;
}

void ClassifyRegions(const geom::Polygon2D& obstacle_polygon,
                     const EgoRegionMap& region_map, double vel_y_rel,
                     double obstacle_forward_speed_mps,
                     const PredictionObstacleEnrichmentOptions& options,
                     WorldModelObstacle::Region* region) {
  if (region == nullptr) {
    return;
  }
  *region = WorldModelObstacle::Region{};
  if (obstacle_polygon.empty() || !region_map.valid) {
    return;
  }

  // Obstacle AABB computed once; each region rejects via AABB before precise
  // DistancePolygonToPolygon (up to ~12 region checks per obstacle).
  const geom::Aabb2D obstacle_aabb = geom::ComputeAabb(obstacle_polygon);
  if (!obstacle_aabb.valid) {
    return;
  }
  const auto overlaps = [&](const geom::Polygon2D& region_polygon) {
    return PolygonsOverlap(obstacle_polygon, obstacle_aabb, region_polygon);
  };

  region->ego_body_area =
      overlaps(region_map.tractor_polygon) ||
      overlaps(region_map.trailer_polygon);
  // Body overlap is a perception ghost on the tractor/trailer. Do not also
  // tag it as blind / side / high-risk / driving / crossing / cut-in.
  if (region->ego_body_area) {
    return;
  }

  region->front_blind_area = overlaps(region_map.front_blind_area);
  region->front_driving_area = overlaps(region_map.front_driving_area);
  region->ego_rear_area = overlaps(region_map.ego_rear_area);
  region->ego_left_area = overlaps(region_map.ego_left_area);
  region->ego_right_area = overlaps(region_map.ego_right_area);
  region->ego_left_high_risk_area =
      overlaps(region_map.ego_left_high_risk_area);
  region->ego_right_high_risk_area =
      overlaps(region_map.ego_right_high_risk_area);

  // Crossing / cut-in: geometry first, then relative-velocity second gate.
  const bool left_crossing_geom = overlaps(region_map.left_crossing_area);
  const bool right_crossing_geom = overlaps(region_map.right_crossing_area);
  const bool left_cut_in_geom = overlaps(region_map.left_front_cut_in_area);
  const bool right_cut_in_geom = overlaps(region_map.right_front_cut_in_area);

  region->left_crossing_area =
      left_crossing_geom &&
      PassesCrossingVelocityGate(true, vel_y_rel, options);
  region->right_crossing_area =
      right_crossing_geom &&
      PassesCrossingVelocityGate(false, vel_y_rel, options);
  region->left_front_cut_in_area =
      left_cut_in_geom &&
      PassesCutInVelocityGate(true, vel_y_rel, obstacle_forward_speed_mps,
                              options);
  region->right_front_cut_in_area =
      right_cut_in_geom &&
      PassesCutInVelocityGate(false, vel_y_rel, obstacle_forward_speed_mps,
                              options);
}

}  // namespace

bool NeedsVelocityBasedAcceleration(const WorldModelObstacle& obstacle) {
  if (!obstacle.has_acceleration) {
    return true;
  }
  // Treat near-zero reported acceleration as "no useful accel".
  return std::abs(obstacle.ax) <= kEps && std::abs(obstacle.ay) <= kEps;
}

void UpdateVelocityBasedAcceleration(
    double timestamp_sec, double vx, double vy,
    const PredictionObstacleEnrichmentOptions& options,
    ObstacleAccelFilterState* filter, double* ax, double* ay) {
  if (filter == nullptr || ax == nullptr || ay == nullptr) {
    return;
  }
  if (!std::isfinite(timestamp_sec) || !std::isfinite(vx) ||
      !std::isfinite(vy)) {
    *ax = filter->filtered_ax;
    *ay = filter->filtered_ay;
    return;
  }

  if (!filter->has_prev) {
    filter->has_prev = true;
    filter->prev_time_sec = timestamp_sec;
    filter->prev_vx = vx;
    filter->prev_vy = vy;
    filter->filtered_ax = 0.0;
    filter->filtered_ay = 0.0;
    *ax = 0.0;
    *ay = 0.0;
    return;
  }

  const double dt = timestamp_sec - filter->prev_time_sec;
  filter->prev_time_sec = timestamp_sec;
  const double prev_vx = filter->prev_vx;
  const double prev_vy = filter->prev_vy;
  filter->prev_vx = vx;
  filter->prev_vy = vy;

  if (dt < options.accel_estimate_min_dt_sec ||
      dt > options.accel_estimate_max_dt_sec) {
    *ax = filter->filtered_ax;
    *ay = filter->filtered_ay;
    return;
  }

  const double raw_ax = (vx - prev_vx) / dt;
  const double raw_ay = (vy - prev_vy) / dt;
  const double alpha =
      std::max(0.0, std::min(1.0, options.accel_filter_alpha));
  filter->filtered_ax =
      alpha * raw_ax + (1.0 - alpha) * filter->filtered_ax;
  filter->filtered_ay =
      alpha * raw_ay + (1.0 - alpha) * filter->filtered_ay;
  *ax = filter->filtered_ax;
  *ay = filter->filtered_ay;
}

std::vector<WorldModelTrajectoryPoint> BuildEgoFrenetReferencePath(
    const EgoState& ego, const WorldModelHistoryTrajectory& ego_history,
    const std::vector<WorldModelTrajectoryPoint>& predicted_path) {
  std::vector<WorldModelTrajectoryPoint> path;
  path.reserve((ego_history.HasPath() ? ego_history.points.size() : 0U) +
               predicted_path.size());
  if (ego_history.HasPath() && IsFiniteWorldPose(ego)) {
    for (const auto& point : ego_history.points) {
      AppendFrenetPathPoint(HistoryPointToVehicle(point, ego), &path);
    }
  }
  for (const auto& point : predicted_path) {
    AppendFrenetPathPoint(point, &path);
  }
  RecomputeFrenetPathS(&path);
  return path;
}

void EnrichPredictionObstacle(
    const EgoState& ego, double ego_speed_mps, double timestamp_sec,
    const std::vector<WorldModelTrajectoryPoint>& frenet_path,
    const EgoRegionMap* region_map,
    const PredictionObstacleEnrichmentOptions& options,
    ObstacleAccelFilterState* accel_filter, const double* prev_sl_s,
    WorldModelObstacle* obstacle, bool* frenet_projected) {
  if (frenet_projected != nullptr) {
    *frenet_projected = false;
  }
  if (obstacle == nullptr || !ego.valid) {
    return;
  }

  // ----- 1) Geometry: oriented box + named corners -----
  const geom::Polygon2D obstacle_polygon = BuildObstaclePolygon(*obstacle);
  FillBoxCornersFromPolygon(obstacle_polygon, obstacle);

  // ----- 2) Ego-frame relative kinematics -----
  const EgoFrameAxes axes = MakeAxes(ego.loc_heading);
  const geom::Point2D ego_v_world = EgoVelocityWorld(ego);
  const geom::Point2D ego_a_world = EgoAccelerationWorld(ego);

  // No / empty perception acceleration: differentiate velocity + LPF, then
  // form relative accel. Otherwise use reported ax/ay.
  if (NeedsVelocityBasedAcceleration(*obstacle)) {
    double estimated_ax = 0.0;
    double estimated_ay = 0.0;
    UpdateVelocityBasedAcceleration(timestamp_sec, obstacle->vx, obstacle->vy,
                                    options, accel_filter, &estimated_ax,
                                    &estimated_ay);
    obstacle->ax = estimated_ax;
    obstacle->ay = estimated_ay;
    // Keep has_acceleration false so downstream knows this is estimated.
  } else if (accel_filter != nullptr) {
    // Seed filter from reported accel so a later dropout stays continuous.
    accel_filter->has_prev = true;
    accel_filter->prev_time_sec = timestamp_sec;
    accel_filter->prev_vx = obstacle->vx;
    accel_filter->prev_vy = obstacle->vy;
    accel_filter->filtered_ax = obstacle->ax;
    accel_filter->filtered_ay = obstacle->ay;
  }

  const geom::Point2D rel_v_world = {obstacle->vx - ego_v_world.x,
                                     obstacle->vy - ego_v_world.y};
  const geom::Point2D rel_a_world = {obstacle->ax - ego_a_world.x,
                                     obstacle->ay - ego_a_world.y};
  const geom::Point2D rel_v_ego =
      WorldVectorToEgo(rel_v_world.x, rel_v_world.y, axes);
  const geom::Point2D rel_a_ego =
      WorldVectorToEgo(rel_a_world.x, rel_a_world.y, axes);
  obstacle->vel_x_rel = rel_v_ego.x;
  obstacle->vel_y_rel = rel_v_ego.y;
  obstacle->accel_x_rel = rel_a_ego.x;
  obstacle->accel_y_rel = rel_a_ego.y;

  // ----- 3) Frenet (s, l) on ego_history + predicted path -----
  // Local window around previous SL_s when available; validate |Δs|,
  // otherwise fall back to a full-path projection.
  PathProjection projection;
  bool has_frenet = false;
  if (ProjectPointToPathWithWarmStart(obstacle->x, obstacle->y, frenet_path,
                                      options, prev_sl_s, &projection)) {
    obstacle->sl_coordinate.SL_s = projection.s;
    obstacle->sl_coordinate.SL_l = projection.l;
    // Path is in the current vehicle frame, so use ego-relative velocity.
    obstacle->sl_coordinate.SL_s_dot =
        obstacle->vel_x_rel * projection.tangent_x +
        obstacle->vel_y_rel * projection.tangent_y;
    obstacle->sl_coordinate.SL_l_dot =
        obstacle->vel_x_rel * (-projection.tangent_y) +
        obstacle->vel_y_rel * projection.tangent_x;
    has_frenet = true;
    if (frenet_projected != nullptr) {
      *frenet_projected = true;
    }
  }

  // ----- 4) SL longitudinal risk (TTC / THW) -----
  // Gap / closing use the stitched-path Frenet (SL_s, SL_l, SL_s_dot).
  if (!has_frenet || !std::isfinite(obstacle->sl_coordinate.SL_s) ||
      !std::isfinite(obstacle->sl_coordinate.SL_l) ||
      !std::isfinite(obstacle->sl_coordinate.SL_s_dot)) {
    obstacle->ttc_sec = options.no_risk_time_sec;
    obstacle->thw_sec = options.no_risk_time_sec;
  } else {
    const double path_heading =
        std::atan2(projection.tangent_y, projection.tangent_x);
    const double heading_rel =
        geom::NormalizeAngle(obstacle->heading - path_heading);
    const double obs_half_extent = ObstacleLongitudinalHalfExtent(
        heading_rel, obstacle->length, obstacle->width);
    // Positive gap => obstacle front face is still ahead of ego bumper along s.
    const double gap_m =
        obstacle->sl_coordinate.SL_s -
        std::max(0.0, options.ego_front_offset_m) - obs_half_extent;
    const bool in_front_corridor =
        gap_m > kEps &&
        std::fabs(obstacle->sl_coordinate.SL_l) <=
            std::max(options.ego_half_width_m,
                     options.longitudinal_risk_lat_gate_m);

    if (!in_front_corridor) {
      obstacle->ttc_sec = options.no_risk_time_sec;
      obstacle->thw_sec = options.no_risk_time_sec;
    } else {
      // SL_s_dot < 0 => gap shrinking along the path => closing_speed > 0.
      const double closing_speed = -obstacle->sl_coordinate.SL_s_dot;
      const geom::Point2D ego_a_world = EgoAccelerationWorld(ego);
      const double obs_a_along =
          obstacle->ax * projection.tangent_x +
          obstacle->ay * projection.tangent_y;
      const double ego_a_along =
          ego_a_world.x * projection.tangent_x +
          ego_a_world.y * projection.tangent_y;
      const double closing_accel = -(obs_a_along - ego_a_along);
      obstacle->ttc_sec =
          SolveClosingTime(gap_m, closing_speed, closing_accel,
                           options.no_risk_time_sec);
      // Classical headway uses ego speed, not relative speed.
      const double speed = std::max(0.0, ego_speed_mps);
      obstacle->thw_sec =
          speed > kEps ? std::min(options.no_risk_time_sec, gap_m / speed)
                       : options.no_risk_time_sec;
    }
  }

  // ----- 5) Region map overlap flags (+ velocity gates for crossing/cut-in)
  const geom::Point2D obs_v_ego =
      WorldVectorToEgo(obstacle->vx, obstacle->vy, axes);
  if (region_map != nullptr) {
    ClassifyRegions(obstacle_polygon, *region_map, obstacle->vel_y_rel,
                    obs_v_ego.x, options, &obstacle->region);
  } else {
    obstacle->region = WorldModelObstacle::Region{};
  }

  // ----- 6) Temporary fixed confidence -----
  obstacle->confidence = options.default_confidence;
}

void PruneObstacleAccelFilters(
    const std::vector<WorldModelObstacle>& obstacles,
    ObstacleAccelFilterMap* filters) {
  if (filters == nullptr || filters->empty()) {
    return;
  }
  std::unordered_map<uint32_t, bool> alive;
  alive.reserve(obstacles.size());
  for (const auto& obstacle : obstacles) {
    alive[obstacle.id] = true;
  }
  for (auto it = filters->begin(); it != filters->end();) {
    if (alive.find(it->first) == alive.end()) {
      it = filters->erase(it);
    } else {
      ++it;
    }
  }
}

void PruneObstacleSlWarmStarts(
    const std::vector<WorldModelObstacle>& obstacles,
    ObstacleSlWarmStartMap* warm_starts) {
  if (warm_starts == nullptr || warm_starts->empty()) {
    return;
  }
  std::unordered_map<uint32_t, bool> alive;
  alive.reserve(obstacles.size());
  for (const auto& obstacle : obstacles) {
    alive[obstacle.id] = true;
  }
  for (auto it = warm_starts->begin(); it != warm_starts->end();) {
    if (alive.find(it->first) == alive.end()) {
      it = warm_starts->erase(it);
    } else {
      ++it;
    }
  }
}

}  // namespace safety_guardian
}  // namespace deepway
