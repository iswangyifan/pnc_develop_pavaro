/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/builders/prediction_obstacle_enrichment.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <unordered_map>
#include <utility>
#include <vector>

#include "common/geometry/geometry2d.h"
#include "common/logger.h"
#include "common/risk/lon_brake_decel.h"

namespace deepway {
namespace safety_guardian {
namespace {

namespace geom = geometry;

constexpr double kEps = 1.0e-6;
// Interior samples along each contour edge. Corners are always included.
constexpr double kFrontGapEdgeSampleStepM = 0.5;
// Boxes have four edges: at most 320 interior samples per target.
constexpr int kMaxFrontGapEdgeSamples = 80;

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

// Ego-frame vector -> world / localization axes.
geom::Point2D EgoVectorToWorld(double ego_x, double ego_y,
                               const EgoFrameAxes& axes) {
  return {ego_x * axes.cos_h - ego_y * axes.sin_h,
          ego_x * axes.sin_h + ego_y * axes.cos_h};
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

struct PathProjection {
  bool valid = false;
  bool clamped_to_endpoint = false;
  double s = 0.0;
  double l = 0.0;
  double distance_m = std::numeric_limits<double>::infinity();
  double tangent_x = 1.0;
  double tangent_y = 0.0;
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
  std::size_t best_segment = 0;
  double best_raw_t = 0.0;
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
    best.clamped_to_endpoint = raw_t < 0.0 || raw_t > 1.0;
    best_segment = i;
    best_raw_t = raw_t;
    best.s = start.s + t * (end.s - start.s);
    best.tangent_x = dx / length;
    best.tangent_y = dy / length;
    // Left-positive lateral: rotate tangent by +90 deg -> (-ty, tx).
    best.l = err_x * (-best.tangent_y) + err_y * best.tangent_x;
    best.distance_m = std::sqrt(distance_sq);
    best_distance_sq = distance_sq;
  }

  if (!best.valid) {
    return false;
  }
  // Select the nearest finite segment first. Only then extend a true path
  // endpoint, so a distant tangent ray cannot override an interior projection.
  // Keep distance_m as distance to the finite path for coverage checks.
  if (!use_s_window &&
      ((best_segment == 1U && best_raw_t < 0.0) ||
       (best_segment == path.size() - 1U && best_raw_t > 1.0))) {
    const auto& endpoint = best_raw_t < 0.0 ? path.front() : path.back();
    best.s = endpoint.s + (px - endpoint.x) * best.tangent_x +
             (py - endpoint.y) * best.tangent_y;
  }
  *projection = best;
  return true;
}

std::pair<geom::Point2D, geom::Point2D> EgoFrontEdge(
    const EgoState& ego, const PredictionObstacleEnrichmentOptions& options) {
  const double c = std::cos(ego.loc_heading);
  const double s = std::sin(ego.loc_heading);
  const double front = std::max(0.0, options.ego_front_offset_m);
  const double half = std::max(0.0, options.ego_half_width_m);
  const geom::Point2D center{ego.loc_x + front * c, ego.loc_y + front * s};
  return {{center.x - half * s, center.y + half * c},
          {center.x + half * s, center.y - half * c}};
}

EgoFrontProjection ComputeEgoFrontProjection(
    const EgoState& ego,
    const std::vector<WorldModelTrajectoryPoint>& path,
    const PredictionObstacleEnrichmentOptions& options) {
  EgoFrontProjection front;
  front.s = std::max(0.0, options.ego_front_offset_m);
  front.ego_path_heading = ego.loc_heading;
  const auto edge = EgoFrontEdge(ego, options);
  PathProjection left, right, origin;
  if (ProjectPointToPath(edge.first.x, edge.first.y, path, &left) &&
      ProjectPointToPath(edge.second.x, edge.second.y, path, &right) &&
      ProjectPointToPath(ego.loc_x, ego.loc_y, path, &origin)) {
    front.on_path = true;
    front.s = std::max(left.s, right.s);
    front.ego_path_heading = std::atan2(origin.tangent_y, origin.tangent_x);
  }
  return front;
}

struct ContourStation {
  double x = 0.0;
  double y = 0.0;
  double s = 0.0;
  double lateral_m = 0.0;
};

bool StationOfContourPoint(double px, double py, const EgoState& ego,
                           const std::vector<WorldModelTrajectoryPoint>& path,
                           const EgoFrontProjection& front,
                           ContourStation* station) {
  if (station == nullptr || !std::isfinite(px) || !std::isfinite(py)) {
    return false;
  }
  station->x = px;
  station->y = py;
  if (front.on_path) {
    PathProjection projected;
    if (!ProjectPointToPath(px, py, path, &projected) || !projected.valid) {
      return false;
    }
    station->s = projected.s;
    station->lateral_m = projected.l;
    return std::isfinite(station->s) && std::isfinite(station->lateral_m);
  }
  const double c = std::cos(ego.loc_heading);
  const double s = std::sin(ego.loc_heading);
  const double dx = px - ego.loc_x;
  const double dy = py - ego.loc_y;
  station->s = dx * c + dy * s;
  station->lateral_m = -dx * s + dy * c;
  return std::isfinite(station->s) && std::isfinite(station->lateral_m);
}

// Rank contour points by distance to the path origin. The longitudinal gap
// stays the selected point's station minus the front bumper station.
double FrontContourDistanceM(const ContourStation& station) {
  return std::hypot(station.s, station.lateral_m);
}

WorldModelObstacle::FrontGapProjection ComputeFrontGap(
    const EgoState& ego, const geom::Polygon2D& polygon,
    const std::vector<WorldModelTrajectoryPoint>& path,
    const PredictionObstacleEnrichmentOptions& options,
    const EgoFrontProjection& front) {
  WorldModelObstacle::FrontGapProjection gap;
  gap.evaluated = true;
  if (polygon.empty() || !std::isfinite(options.ego_front_offset_m) ||
      !std::isfinite(options.ego_half_width_m) || !std::isfinite(front.s)) {
    return gap;
  }
  gap.ego_front_s = front.s;
  gap.on_path = front.on_path;
  const std::size_t count = polygon.size();
  ContourStation best;
  double best_distance = std::numeric_limits<double>::infinity();
  bool have_best = false;
  auto consider = [&](double px, double py) {
    ContourStation station;
    if (!StationOfContourPoint(px, py, ego, path, front, &station)) {
      have_best = false;
      best_distance = std::numeric_limits<double>::quiet_NaN();
      return;
    }
    const double distance = FrontContourDistanceM(station);
    if (!have_best || distance < best_distance) {
      best = station;
      best_distance = distance;
      have_best = true;
    }
  };
  for (std::size_t i = 0; i < count; ++i) {
    const auto& start = polygon[i];
    if (!geom::IsFinitePoint(start)) return gap;
    consider(start.x, start.y);
    if (!std::isfinite(best_distance)) return gap;
    if (count < 2U) continue;
    const auto& end = polygon[(i + 1U) % count];
    if (!geom::IsFinitePoint(end)) return gap;
    const double edge_x = end.x - start.x;
    const double edge_y = end.y - start.y;
    const double edge_length = std::hypot(edge_x, edge_y);
    // Check in floating point before converting: an out-of-range double to
    // int is undefined and can turn a corrupt box into billions of samples.
    const double requested_steps =
        std::floor(edge_length / kFrontGapEdgeSampleStepM);
    if (!std::isfinite(requested_steps) ||
        requested_steps > kMaxFrontGapEdgeSamples) {
      return gap;  // Invalid, not a partially sampled positive clearance.
    }
    if (!(edge_length > kFrontGapEdgeSampleStepM)) continue;
    const int steps = static_cast<int>(requested_steps);
    ContourStation previous;
    if (!StationOfContourPoint(start.x, start.y, ego, path, front, &previous)) {
      return gap;
    }
    auto consider_crossing = [&](const ContourStation& next) {
      const double previous_gap = previous.s - gap.ego_front_s;
      const double next_gap = next.s - gap.ego_front_s;
      if (!(previous_gap * next_gap < 0.0)) return;
      const double span = previous_gap - next_gap;
      const double mix = previous_gap / span;
      consider(previous.x + mix * (next.x - previous.x),
               previous.y + mix * (next.y - previous.y));
    };
    for (int step = 1; step <= steps; ++step) {
      const double travel = step * kFrontGapEdgeSampleStepM;
      if (travel >= edge_length - kEps) break;
      const double ratio = travel / edge_length;
      consider(start.x + ratio * edge_x, start.y + ratio * edge_y);
      if (!std::isfinite(best_distance)) return gap;
      ContourStation current;
      if (!StationOfContourPoint(start.x + ratio * edge_x,
                                 start.y + ratio * edge_y, ego, path, front,
                                 &current)) {
        return gap;
      }
      // A long edge can cross the bumper station between samples. Keep that
      // crossing so an overlapping body is not reported as a positive gap.
      consider_crossing(current);
      if (!std::isfinite(best_distance)) return gap;
      previous = current;
    }
    ContourStation endpoint;
    if (!StationOfContourPoint(end.x, end.y, ego, path, front, &endpoint)) {
      return gap;
    }
    consider_crossing(endpoint);
    if (!std::isfinite(best_distance)) return gap;
  }
  if (!have_best || !std::isfinite(best_distance)) return gap;
  gap.near_x = best.x;
  gap.near_y = best.y;
  gap.near_s = best.s;
  gap.gap_m = best.s - gap.ego_front_s;
  gap.valid = std::isfinite(gap.gap_m);
  return gap;
}

bool AcceptLocalFrenetProjection(const PathProjection& projection,
                                 double prev_sl_s,
                                 const PredictionObstacleEnrichmentOptions&
                                     options) {
  if (!projection.valid || projection.clamped_to_endpoint) {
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
  (void)obstacle_forward_speed_mps;

  // Obstacle AABB computed once; each region rejects via AABB before precise
  // DistancePolygonToPolygon (up to ~12 region checks per obstacle).
  const geom::Aabb2D obstacle_aabb = geom::ComputeAabb(obstacle_polygon);
  if (!obstacle_aabb.valid) {
    return;
  }
  const auto overlaps = [&](const geom::Polygon2D& region_polygon) {
    return PolygonsOverlap(obstacle_polygon, obstacle_aabb, region_polygon);
  };
  const auto overlaps_any =
      [&](const std::vector<geom::Polygon2D>& region_polygons) {
        for (const auto& part : region_polygons) {
          if (overlaps(part)) {
            return true;
          }
        }
        return false;
      };

  region->ego_body_area =
      overlaps(region_map.tractor_polygon) ||
      overlaps(region_map.trailer_polygon);
  // Body overlap is a perception ghost on the tractor/trailer. Do not also
  // tag it as blind / side / high-risk / driving / crossing.
  if (region->ego_body_area) {
    return;
  }

  region->front_blind_area = overlaps(region_map.front_blind_area);
  region->front_driving_area = overlaps(region_map.front_driving_area);
  region->ego_rear_area = overlaps(region_map.ego_rear_area);
  region->ego_left_area = overlaps_any(region_map.ego_left_area);
  region->ego_right_area = overlaps_any(region_map.ego_right_area);
  region->ego_left_high_risk_area =
      overlaps_any(region_map.ego_left_high_risk_area);
  region->ego_right_high_risk_area =
      overlaps_any(region_map.ego_right_high_risk_area);

  // Crossing: geometry first, then relative-velocity second gate.
  const bool left_crossing_geom = overlaps_any(region_map.left_crossing_area);
  const bool right_crossing_geom = overlaps_any(region_map.right_crossing_area);

  region->left_crossing_area =
      left_crossing_geom &&
      PassesCrossingVelocityGate(true, vel_y_rel, options);
  region->right_crossing_area =
      right_crossing_geom &&
      PassesCrossingVelocityGate(false, vel_y_rel, options);
}

struct AxisKalmanOptions {
  double jerk_std = 5.0;
  double pos_std = 0.5;
  double vel_std = 2.0;
  double vel_gate = 6.0;
  double accel_limit = 5.0;
};

void ZeroMat3(double m[3][3]) {
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      m[i][j] = 0.0;
    }
  }
}

void CopyMat3(const double src[3][3], double dst[3][3]) {
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      dst[i][j] = src[i][j];
    }
  }
}

void MulMat3(const double a[3][3], const double b[3][3], double c[3][3]) {
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      c[i][j] = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j];
    }
  }
}

void TransposeMat3(const double a[3][3], double at[3][3]) {
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      at[j][i] = a[i][j];
    }
  }
}

void SymmetrizeMat3(double m[3][3]) {
  m[0][1] = m[1][0] = 0.5 * (m[0][1] + m[1][0]);
  m[0][2] = m[2][0] = 0.5 * (m[0][2] + m[2][0]);
  m[1][2] = m[2][1] = 0.5 * (m[1][2] + m[2][1]);
}

void InitAxisKalman(ObstacleAxisKalmanState* state, double p, double v,
                    const AxisKalmanOptions& options) {
  if (state == nullptr) {
    return;
  }
  state->initialized = true;
  state->p = p;
  state->v = v;
  state->a = 0.0;
  ZeroMat3(state->P);
  const double pos_var = options.pos_std * options.pos_std;
  const double vel_var = options.vel_std * options.vel_std;
  const double acc_var =
      options.accel_limit * options.accel_limit * 0.25;
  state->P[0][0] = std::max(pos_var, 0.01);
  state->P[1][1] = std::max(vel_var, 0.25);
  state->P[2][2] = std::max(acc_var, 1.0);
}

void PropagateAxisCovariance(ObstacleAxisKalmanState* state, double dt,
                             const AxisKalmanOptions& options) {
  if (state == nullptr || !state->initialized || dt <= kEps) {
    return;
  }
  const double dt2 = dt * dt;
  const double dt3 = dt2 * dt;
  const double dt4 = dt2 * dt2;
  const double dt5 = dt4 * dt;
  double F[3][3] = {{1.0, dt, 0.5 * dt2}, {0.0, 1.0, dt}, {0.0, 0.0, 1.0}};
  double FP[3][3];
  double Ft[3][3];
  double FPFt[3][3];
  MulMat3(F, state->P, FP);
  TransposeMat3(F, Ft);
  MulMat3(FP, Ft, FPFt);

  const double q = options.jerk_std * options.jerk_std;
  FPFt[0][0] += q * dt5 / 20.0;
  FPFt[0][1] += q * dt4 / 8.0;
  FPFt[0][2] += q * dt3 / 6.0;
  FPFt[1][0] += q * dt4 / 8.0;
  FPFt[1][1] += q * dt3 / 3.0;
  FPFt[1][2] += q * dt2 / 2.0;
  FPFt[2][0] += q * dt3 / 6.0;
  FPFt[2][1] += q * dt2 / 2.0;
  FPFt[2][2] += q * dt;
  SymmetrizeMat3(FPFt);
  CopyMat3(FPFt, state->P);
}

void PredictAxisKalman(ObstacleAxisKalmanState* state, double dt,
                       const AxisKalmanOptions& options) {
  if (state == nullptr || !state->initialized || dt <= kEps) {
    return;
  }
  const double dt2 = dt * dt;
  state->p += state->v * dt + 0.5 * state->a * dt2;
  state->v += state->a * dt;
  PropagateAxisCovariance(state, dt, options);
}

// Scalar measurement with H selecting state index 0 (position) or 1 (velocity).
void UpdateAxisScalar(ObstacleAxisKalmanState* state, int index, double z,
                      double r) {
  if (state == nullptr || !state->initialized || index < 0 || index > 1 ||
      !std::isfinite(z) || r <= kEps) {
    return;
  }
  const double x[3] = {state->p, state->v, state->a};
  const double y = z - x[index];
  const double s = state->P[index][index] + r;
  if (s <= kEps) {
    return;
  }
  const double k0 = state->P[0][index] / s;
  const double k1 = state->P[1][index] / s;
  const double k2 = state->P[2][index] / s;
  state->p += k0 * y;
  state->v += k1 * y;
  state->a += k2 * y;

  double IKH[3][3] = {{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}};
  IKH[0][index] -= k0;
  IKH[1][index] -= k1;
  IKH[2][index] -= k2;
  double Pnew[3][3];
  MulMat3(IKH, state->P, Pnew);
  // Joseph: P = (I-KH)P(I-KH)' + K R K'
  double IKHt[3][3];
  double tmp[3][3];
  TransposeMat3(IKH, IKHt);
  MulMat3(Pnew, IKHt, tmp);
  tmp[0][0] += k0 * k0 * r;
  tmp[0][1] += k0 * k1 * r;
  tmp[0][2] += k0 * k2 * r;
  tmp[1][0] += k1 * k0 * r;
  tmp[1][1] += k1 * k1 * r;
  tmp[1][2] += k1 * k2 * r;
  tmp[2][0] += k2 * k0 * r;
  tmp[2][1] += k2 * k1 * r;
  tmp[2][2] += k2 * k2 * r;
  SymmetrizeMat3(tmp);
  CopyMat3(tmp, state->P);
}

void SuppressAdjacentLaneLateralAccel(
    bool has_frenet, const PredictionObstacleEnrichmentOptions& options,
    WorldModelObstacle* obstacle) {
  if (obstacle == nullptr) {
    return;
  }
  double abs_l = 0.0;
  bool has_lat = false;
  if (has_frenet && std::isfinite(obstacle->sl_coordinate.SL_l)) {
    abs_l = std::fabs(obstacle->sl_coordinate.SL_l);
    has_lat = true;
  } else if (std::isfinite(obstacle->y)) {
    abs_l = std::fabs(obstacle->y);
    has_lat = true;
  }
  const bool far_laterally =
      has_lat && options.kinematic_zero_ay_abs_l_m > kEps &&
      abs_l >= options.kinematic_zero_ay_abs_l_m;
  const bool adjacent_lane =
      obstacle->region.ego_left_area || obstacle->region.ego_right_area;
  if (far_laterally || adjacent_lane) {
    // Suppress the legacy normal component, retaining signed tangential
    // acceleration even when the motion direction is rotated in the ego frame.
    const double heading = std::atan2(obstacle->vy, obstacle->vx);
    const double along = obstacle->ax * std::cos(heading) +
                         obstacle->ay * std::sin(heading);
    obstacle->ax = along * std::cos(heading);
    obstacle->ay = along * std::sin(heading);
  }
}

void ClampAxisAccel(ObstacleAxisKalmanState* state, double limit) {
  if (state == nullptr || !state->initialized || limit <= kEps) {
    return;
  }
  state->a = std::max(-limit, std::min(limit, state->a));
}

void UpdateAxisKalman(ObstacleAxisKalmanState* state, double dt, double z_p,
                      double z_v, const AxisKalmanOptions& options) {
  if (state == nullptr) {
    return;
  }
  const double v_init =
      (std::isfinite(z_v) && std::fabs(z_v) <= options.vel_gate) ? z_v : 0.0;
  if (!state->initialized) {
    InitAxisKalman(state, std::isfinite(z_p) ? z_p : 0.0, v_init, options);
    return;
  }
  if (std::isfinite(dt) && dt > kEps) {
    PredictAxisKalman(state, dt, options);
  }
  if (std::isfinite(z_p)) {
    UpdateAxisScalar(state, 0, z_p, options.pos_std * options.pos_std);
  }
  if (std::isfinite(z_v) &&
      std::fabs(z_v - state->v) <= options.vel_gate) {
    UpdateAxisScalar(state, 1, z_v, options.vel_std * options.vel_std);
  }
  ClampAxisAccel(state, options.accel_limit);
}

bool EgoPoseFinite(const EgoState& ego) {
  return std::isfinite(ego.world_x) && std::isfinite(ego.world_y) &&
         std::isfinite(ego.world_heading) && std::isfinite(ego.speed_mps) &&
         std::isfinite(ego.lateral_speed_mps) &&
         std::isfinite(ego.acceleration_mps2) &&
         std::isfinite(ego.lateral_acceleration_mps2);
}

void RememberEgoPose(const EgoState& ego, ObstacleAccelFilterState* filter) {
  if (filter == nullptr || !EgoPoseFinite(ego)) {
    return;
  }
  filter->has_ego_pose = true;
  filter->prev_world_x = ego.world_x;
  filter->prev_world_y = ego.world_y;
  filter->prev_world_heading = ego.world_heading;
  filter->prev_speed_mps = ego.speed_mps;
  filter->prev_lateral_speed_mps = ego.lateral_speed_mps;
  filter->prev_acceleration_mps2 = ego.acceleration_mps2;
  filter->prev_lateral_acceleration_mps2 = ego.lateral_acceleration_mps2;
}

// Move the previous vehicle-frame state through ego motion into the current
// vehicle frame. Absolute motion is integrated in the old frame, then position
// and velocity are re-expressed at the new ego pose. Relative velocity is
// recovered by subtracting the current ego velocity.
bool PredictFilterIntoCurrentVehicleFrame(ObstacleAccelFilterState* filter,
                                          const EgoState& ego, double dt) {
  if (filter == nullptr || !filter->has_ego_pose || !EgoPoseFinite(ego) ||
      !filter->lon.initialized || !filter->lat.initialized || dt <= kEps) {
    return false;
  }
  const double c0 = std::cos(filter->prev_world_heading);
  const double s0 = std::sin(filter->prev_world_heading);
  const double c1 = std::cos(ego.world_heading);
  const double s1 = std::sin(ego.world_heading);
  const double dt2 = dt * dt;

  const double vax0 = filter->lon.v + filter->prev_speed_mps;
  const double vay0 = filter->lat.v + filter->prev_lateral_speed_mps;
  const double aax0 = filter->lon.a + filter->prev_acceleration_mps2;
  const double aay0 = filter->lat.a + filter->prev_lateral_acceleration_mps2;
  const double px = filter->lon.p + vax0 * dt + 0.5 * aax0 * dt2;
  const double py = filter->lat.p + vay0 * dt + 0.5 * aay0 * dt2;
  const double vax = vax0 + aax0 * dt;
  const double vay = vay0 + aay0 * dt;

  const double world_x = filter->prev_world_x + px * c0 - py * s0;
  const double world_y = filter->prev_world_y + px * s0 + py * c0;
  const double world_vx = vax * c0 - vay * s0;
  const double world_vy = vax * s0 + vay * c0;
  const double world_ax = aax0 * c0 - aay0 * s0;
  const double world_ay = aax0 * s0 + aay0 * c0;

  const double dx = world_x - ego.world_x;
  const double dy = world_y - ego.world_y;
  filter->lon.p = dx * c1 + dy * s1;
  filter->lat.p = -dx * s1 + dy * c1;
  const double v_body_x = world_vx * c1 + world_vy * s1;
  const double v_body_y = -world_vx * s1 + world_vy * c1;
  const double a_body_x = world_ax * c1 + world_ay * s1;
  const double a_body_y = -world_ax * s1 + world_ay * c1;
  filter->lon.v = v_body_x - ego.speed_mps;
  filter->lat.v = v_body_y - ego.lateral_speed_mps;
  filter->lon.a = a_body_x - ego.acceleration_mps2;
  filter->lat.a = a_body_y - ego.lateral_acceleration_mps2;
  return true;
}

void UpdateObstacleKinematicFilter(
    const EgoState& ego, double timestamp_sec,
    const PredictionObstacleEnrichmentOptions& options,
    ObstacleAccelFilterState* filter, WorldModelObstacle* obstacle) {
  if (filter == nullptr || obstacle == nullptr) {
    if (obstacle != nullptr) {
      obstacle->has_acceleration = true;
      obstacle->ax = 0.0;
      obstacle->ay = 0.0;
    }
    return;
  }

  const EgoFrameAxes axes = MakeAxes(ego.loc_heading);
  const geom::Point2D ego_v_world = EgoVelocityWorld(ego);
  const geom::Point2D ego_a_world = EgoAccelerationWorld(ego);
  const geom::Point2D rel_v_world = {obstacle->vx - ego_v_world.x,
                                     obstacle->vy - ego_v_world.y};
  const geom::Point2D z_v =
      WorldVectorToEgo(rel_v_world.x, rel_v_world.y, axes);
  const double z_p_lon = obstacle->x;
  const double z_p_lat = obstacle->y;

  AxisKalmanOptions lon_opt;
  lon_opt.jerk_std = options.kinematic_lon_jerk_std;
  lon_opt.pos_std = options.kinematic_lon_pos_std_m;
  lon_opt.vel_std = options.kinematic_lon_vel_std_mps;
  lon_opt.vel_gate = options.kinematic_lon_vel_gate_mps;
  lon_opt.accel_limit = options.kinematic_lon_accel_limit_mps2;
  AxisKalmanOptions lat_opt;
  lat_opt.jerk_std = options.kinematic_lat_jerk_std;
  lat_opt.pos_std = options.kinematic_lat_pos_std_m;
  lat_opt.vel_std = options.kinematic_lat_vel_std_mps;
  lat_opt.vel_gate = options.kinematic_lat_vel_gate_mps;
  lat_opt.accel_limit = options.kinematic_lat_accel_limit_mps2;

  double dt = 0.0;
  bool reinit = !filter->has_prev || !std::isfinite(timestamp_sec);
  if (filter->has_prev && std::isfinite(timestamp_sec)) {
    dt = timestamp_sec - filter->prev_time_sec;
    if (dt < 0.0 || dt > options.kinematic_max_dt_sec) {
      reinit = true;
    } else if (dt < options.kinematic_min_dt_sec) {
      dt = 0.0;
    }
  }
  if (reinit) {
    dt = 0.0;
    filter->lon.initialized = false;
    filter->lat.initialized = false;
    filter->has_ego_pose = false;
  }

  const bool transported =
      PredictFilterIntoCurrentVehicleFrame(filter, ego, dt);
  if (transported) {
    PropagateAxisCovariance(&filter->lon, dt, lon_opt);
    PropagateAxisCovariance(&filter->lat, dt, lat_opt);
    UpdateAxisKalman(&filter->lon, 0.0, z_p_lon, z_v.x, lon_opt);
    UpdateAxisKalman(&filter->lat, 0.0, z_p_lat, z_v.y, lat_opt);
  } else {
    UpdateAxisKalman(&filter->lon, dt, z_p_lon, z_v.x, lon_opt);
    UpdateAxisKalman(&filter->lat, dt, z_p_lat, z_v.y, lat_opt);
  }
  RememberEgoPose(ego, filter);
  filter->has_prev = true;
  if (std::isfinite(timestamp_sec)) {
    filter->prev_time_sec = timestamp_sec;
  }

  const geom::Point2D v_abs_ego = {filter->lon.v + ego.speed_mps,
                                   filter->lat.v + ego.lateral_speed_mps};
  const geom::Point2D a_abs_ego = {filter->lon.a + ego.acceleration_mps2,
                                   filter->lat.a +
                                       ego.lateral_acceleration_mps2};
  const geom::Point2D v_world =
      EgoVectorToWorld(v_abs_ego.x, v_abs_ego.y, axes);
  const geom::Point2D a_world =
      EgoVectorToWorld(a_abs_ego.x, a_abs_ego.y, axes);
  obstacle->vx = v_world.x;
  obstacle->vy = v_world.y;
  obstacle->ax = a_world.x;
  obstacle->ay = a_world.y;
  obstacle->has_acceleration = true;
}

bool AppendObstacleHistorySample(
    double timestamp_sec, const EgoState& ego,
    const WorldModelObstacle& obstacle,
    const PredictionObstacleEnrichmentOptions& options,
    ObstacleHistoryBuffer* history) {
  if (history == nullptr || !std::isfinite(timestamp_sec)) {
    if (history != nullptr) *history = ObstacleHistoryBuffer{};
    return false;
  }
  if (history->has_last_sample) {
    const double dt = timestamp_sec - history->last_sample_time_sec;
    if (std::abs(dt) <= kEps) return false;
    if (dt < 0.0 || dt > options.history_max_sample_gap_sec) {
      *history = ObstacleHistoryBuffer{};
    }
  }
  history->has_last_sample = true;
  history->last_sample_time_sec = timestamp_sec;
  if (!ego.valid || !IsFiniteWorldPose(ego) || !std::isfinite(obstacle.x) ||
      !std::isfinite(obstacle.y)) {
    // Observation is fresh, but cannot provide position evidence. Keep the
    // confirmed state; rebuild the fit after pose/position recovery.
    history->samples.clear();
    return true;
  }
  ObstacleHistorySample sample;
  sample.t = timestamp_sec;
  sample.ego_world_x = ego.world_x;
  sample.ego_world_y = ego.world_y;
  sample.ego_world_heading = ego.world_heading;
  // History is stamped with the measurement time: undo the time alignment.
  sample.obstacle_x = obstacle.x - obstacle.time_alignment_dx_m;
  sample.obstacle_y = obstacle.y - obstacle.time_alignment_dy_m;
  sample.raw_obstacle_x = sample.obstacle_x;
  sample.raw_obstacle_y = sample.obstacle_y;
  sample.length = obstacle.length;
  sample.width = obstacle.width;
  sample.obstacle_heading = obstacle.heading;
  // Detect backward jumps in world coordinates, never in ego-relative x.
  // Keep temporal displacement by aligning the old predicted position to the
  // new measurement, rather than aligning the last point to the measurement.
  if (history->has_trend_velocity && history->samples.size() >= 3U) {
    const auto& last = history->samples.back();
    const double dt = timestamp_sec - last.t;
    const double vx = history->trend_world_vx;
    const double vy = history->trend_world_vy;
    const double speed = std::hypot(vx, vy);
    const double measured_speed = std::hypot(obstacle.native_vx, obstacle.native_vy);
    const auto measured_world = EgoVectorToWorld(
        obstacle.native_vx, obstacle.native_vy, MakeAxes(ego.world_heading));
    const bool consistent = speed > 10.0 / 3.6 &&
        measured_speed > 10.0 / 3.6 &&
        (vx * measured_world.x + vy * measured_world.y) /
            (speed * measured_speed) >= std::cos(M_PI / 6.0) &&
        last.length > 0.0 && last.width > 0.0 &&
        std::abs(sample.length - last.length) <= 0.2 * last.length &&
        std::abs(sample.width - last.width) <= 0.2 * last.width;
    if (consistent && dt > kEps && dt <= options.history_max_sample_gap_sec) {
      const double old_c = std::cos(last.ego_world_heading);
      const double old_s = std::sin(last.ego_world_heading);
      const double new_c = std::cos(sample.ego_world_heading);
      const double new_s = std::sin(sample.ego_world_heading);
      const double old_x = last.ego_world_x + old_c * last.obstacle_x -
                           old_s * last.obstacle_y;
      const double old_y = last.ego_world_y + old_s * last.obstacle_x +
                           old_c * last.obstacle_y;
      const double new_x = sample.ego_world_x + new_c * sample.obstacle_x -
                           new_s * sample.obstacle_y;
      const double new_y = sample.ego_world_y + new_s * sample.obstacle_x +
                           new_c * sample.obstacle_y;
      const double retreat = ((old_x - new_x) * vx + (old_y - new_y) * vy) / speed;
      if (std::isfinite(retreat) && retreat > 0.6) {
        const double shift_x = new_x - (old_x + vx * dt);
        const double shift_y = new_y - (old_y + vy * dt);
        for (auto& point : history->samples) {
          const double c = std::cos(point.ego_world_heading);
          const double s = std::sin(point.ego_world_heading);
          point.obstacle_x += c * shift_x + s * shift_y;
          point.obstacle_y += -s * shift_x + c * shift_y;
        }
        AINFO << "HISTORY_POSITION_SHIFT id=" << obstacle.id
              << " retreat=" << retreat << " dx=" << shift_x
              << " dy=" << shift_y << " dt=" << dt;
      }
    }
  }
  history->samples.push_back(sample);

  const double window = std::max(0.0, options.history_window_sec);
  while (!history->samples.empty() &&
         (timestamp_sec - history->samples.front().t > window + kEps ||
          history->samples.size() > 128U)) {
    history->samples.erase(history->samples.begin());
  }
  return true;
}

geom::Point2D HistorySampleToCurrentEgo(const ObstacleHistorySample& sample,
                                        const EgoState& ego_now) {
  const EgoFrameAxes prev_axes = MakeAxes(sample.ego_world_heading);
  const geom::Point2D p_ego = {sample.obstacle_x, sample.obstacle_y};
  const geom::Point2D p_world_offset =
      EgoVectorToWorld(p_ego.x, p_ego.y, prev_axes);
  return WorldPointToEgo(sample.ego_world_x + p_world_offset.x,
                         sample.ego_world_y + p_world_offset.y, ego_now.world_x,
                         ego_now.world_y, MakeAxes(ego_now.world_heading));
}

void FitObstacleDirectionFromHistory(
    const EgoState& ego, const ObstacleHistoryBuffer& history,
    const PredictionObstacleEnrichmentOptions& options,
    WorldModelObstacle* obstacle) {
  obstacle->has_fitted_direction = false;
  obstacle->fitted_heading = 0.0;
  obstacle->history_ego_frame.clear();
  obstacle->history_motion_valid = false;
  obstacle->history_dimensions_stable = false;
  obstacle->history_speed_mps = 0.0;
  obstacle->history_displacement_m = 0.0;
  obstacle->history_fit_residual_m = 0.0;
  obstacle->history_span_sec = 0.0;
  obstacle->history_timestamp_sec =
      history.has_last_sample ? history.last_sample_time_sec : 0.0;
  if (history.samples.empty() || !IsFiniteWorldPose(ego)) {
    return;
  }
  double min_length = std::numeric_limits<double>::infinity();
  double max_length = 0.0;
  double min_width = std::numeric_limits<double>::infinity();
  double max_width = 0.0;
  bool dimensions_valid = true;
  for (const auto& sample : history.samples) {
    dimensions_valid = dimensions_valid && std::isfinite(sample.length) &&
                       sample.length > 0.0 && std::isfinite(sample.width) &&
                       sample.width > 0.0;
    min_length = std::min(min_length, sample.length);
    max_length = std::max(max_length, sample.length);
    min_width = std::min(min_width, sample.width);
    max_width = std::max(max_width, sample.width);
  }
  const auto stable_dimension = [&options](double min_value, double max_value) {
    return max_value - min_value <=
           std::max(options.history_max_dimension_change_m,
                    options.history_max_dimension_change_ratio * min_value);
  };
  obstacle->history_dimensions_stable =
      dimensions_valid && stable_dimension(min_length, max_length) &&
      stable_dimension(min_width, max_width);

  std::vector<geom::Point2D> points;
  points.reserve(history.samples.size());
  obstacle->history_ego_frame.reserve(history.samples.size());
  for (const auto& sample : history.samples) {
    const geom::Point2D p = HistorySampleToCurrentEgo(sample, ego);
    if (!std::isfinite(p.x) || !std::isfinite(p.y)) {
      return;
    }
    points.push_back(p);
    WorldModelObstacle::HistoryEgoPoint debug_point;
    debug_point.x = p.x;
    debug_point.y = p.y;
    obstacle->history_ego_frame.push_back(debug_point);
  }

  const std::size_t min_points =
      std::max<std::size_t>(2, options.fitted_min_points);
  obstacle->history_timestamp_sec = history.samples.back().t;
  obstacle->history_span_sec =
      history.samples.back().t - history.samples.front().t;
  if (points.size() < min_points) {
    return;
  }
  const double dt = obstacle->history_span_sec;
  if (!std::isfinite(dt) || dt <= kEps ||
      dt + kEps < std::max(0.0, options.fitted_min_dt_sec)) {
    return;
  }
  // Fit all samples at their actual observation times. Residuals are
  // diagnostics only: they neither filter samples nor reject a fit.
  std::vector<double> times;
  times.reserve(points.size());
  double mean_t = 0.0, mean_x = 0.0, mean_y = 0.0;
  for (std::size_t i = 0; i < points.size(); ++i) {
    const double t = history.samples[i].t - history.samples.front().t;
    if (!std::isfinite(t)) return;
    times.push_back(t);
    mean_t += t;
    mean_x += points[i].x;
    mean_y += points[i].y;
  }
  mean_t /= points.size();
  mean_x /= points.size();
  mean_y /= points.size();
  double variance_t = 0.0, covariance_x = 0.0, covariance_y = 0.0;
  for (std::size_t i = 0; i < points.size(); ++i) {
    const double t = times[i] - mean_t;
    variance_t += t * t;
    covariance_x += t * (points[i].x - mean_x);
    covariance_y += t * (points[i].y - mean_y);
  }
  if (!std::isfinite(variance_t) || variance_t <= kEps) return;
  const double vx = covariance_x / variance_t, vy = covariance_y / variance_t;
  double residual_sq = 0.0, displacement = 0.0;
  for (std::size_t i = 0; i < points.size(); ++i) {
    const double rx = points[i].x - mean_x - vx * (times[i] - mean_t);
    const double ry = points[i].y - mean_y - vy * (times[i] - mean_t);
    residual_sq += rx * rx + ry * ry;
    for (std::size_t j = 0; j < points.size(); ++j) {
      displacement = std::max(
          displacement,
          std::hypot(points[i].x - points[j].x, points[i].y - points[j].y));
    }
  }
  // Historical speed uses endpoint displacement over the observation span.
  // Keep the all-sample regression for direction and residual diagnostics.
  obstacle->history_speed_mps =
      std::hypot(points.back().x - points.front().x,
                 points.back().y - points.front().y) / dt;
  obstacle->history_displacement_m = displacement;
  obstacle->history_fit_residual_m = std::sqrt(residual_sq / points.size());
  obstacle->history_motion_valid =
      obstacle->history_dimensions_stable &&
      std::isfinite(obstacle->history_speed_mps) &&
      std::isfinite(obstacle->history_fit_residual_m) &&
      std::isfinite(obstacle->history_displacement_m);
  if (!obstacle->history_motion_valid ||
      std::hypot(vx, vy) <= kEps ||
      obstacle->history_speed_mps <= options.fitted_min_speed_mps ||
      obstacle->history_speed_mps * dt < options.fitted_min_displacement_m)
    return;
  obstacle->fitted_heading = std::atan2(vy, vx);
  obstacle->has_fitted_direction = true;
}

// Regresses the unwrapped world body heading over the same history window as
// the direction fit. Requires a fitted direction (moving target) and a body
// heading that agrees with it, which also rejects a box flipped by pi. The
// reference tangent comes from the ego path projection when available.
void FitObstacleYawRateFromHistory(
    const EgoState& ego, const ObstacleHistoryBuffer& history,
    const PredictionObstacleEnrichmentOptions& options,
    const PathProjection* projection, WorldModelObstacle* obstacle) {
  obstacle->has_history_yaw_rate = false;
  obstacle->history_yaw_rate_radps = 0.0;
  obstacle->history_yaw_rate_residual_rad = 0.0;
  obstacle->history_heading = obstacle->heading;
  obstacle->history_reference_heading =
      projection != nullptr && projection->valid
          ? std::atan2(projection->tangent_y, projection->tangent_x)
          : 0.0;
  if (!options.yaw_rate_fit_enabled || !obstacle->has_fitted_direction ||
      !IsFiniteWorldPose(ego)) {
    return;
  }
  // Consecutive body headings jumping more than this are noise or a flip.
  constexpr double kMaxHeadingStepRad = 10.0 * M_PI / 180.0;
  const auto& samples = history.samples;
  const std::size_t min_points =
      std::max<std::size_t>(2, options.fitted_min_points);
  if (samples.size() < min_points) return;
  std::vector<double> times, headings;
  times.reserve(samples.size());
  headings.reserve(samples.size());
  for (const auto& sample : samples) {
    const double world_heading =
        sample.obstacle_heading + sample.ego_world_heading;
    if (!std::isfinite(world_heading) || !std::isfinite(sample.t)) return;
    double unwrapped = world_heading;
    if (!headings.empty()) {
      const double step = std::remainder(world_heading - headings.back(),
                                         2.0 * M_PI);
      if (std::abs(step) > kMaxHeadingStepRad) return;
      unwrapped = headings.back() + step;
    }
    times.push_back(sample.t - samples.front().t);
    headings.push_back(unwrapped);
  }
  const double span = times.back();
  if (!std::isfinite(span) || span <= kEps ||
      span + kEps < std::max(0.0, options.fitted_min_dt_sec)) {
    return;
  }
  const double n = static_cast<double>(times.size());
  double mean_t = 0.0, mean_h = 0.0;
  for (std::size_t i = 0; i < times.size(); ++i) {
    mean_t += times[i];
    mean_h += headings[i];
  }
  mean_t /= n;
  mean_h /= n;
  double variance_t = 0.0, covariance = 0.0;
  for (std::size_t i = 0; i < times.size(); ++i) {
    variance_t += (times[i] - mean_t) * (times[i] - mean_t);
    covariance += (times[i] - mean_t) * (headings[i] - mean_h);
  }
  if (!(variance_t > kEps)) return;
  const double yaw_rate = covariance / variance_t;
  double residual_sq = 0.0;
  for (std::size_t i = 0; i < times.size(); ++i) {
    const double r = headings[i] - mean_h - yaw_rate * (times[i] - mean_t);
    residual_sq += r * r;
  }
  const double residual = std::sqrt(residual_sq / n);
  // Smoothed body heading at the latest sample, in the current ego frame.
  const double heading_now = std::remainder(
      mean_h + yaw_rate * (span - mean_t) - ego.world_heading, 2.0 * M_PI);
  obstacle->history_yaw_rate_residual_rad = residual;
  if (!std::isfinite(yaw_rate) || !std::isfinite(residual) ||
      residual > options.yaw_rate_fit_residual_gate_rad ||
      std::abs(std::remainder(heading_now - obstacle->fitted_heading,
                              2.0 * M_PI)) >
          options.yaw_rate_max_heading_motion_diff_rad) {
    return;
  }
  obstacle->has_history_yaw_rate = true;
  obstacle->history_yaw_rate_radps = yaw_rate;
  obstacle->history_heading = heading_now;
}

void UpdateHistoryMotionState(
    bool new_sample, const PredictionObstacleEnrichmentOptions& options,
    ObstacleHistoryBuffer* history, WorldModelObstacle* obstacle) {
  using State = ObstacleHistoryBuffer::MotionState;
  if (new_sample) {
    const bool stationary =
        obstacle->history_motion_valid &&
        obstacle->history_speed_mps <= options.history_static_speed_mps &&
        obstacle->history_displacement_m <=
            options.history_static_max_displacement_m;
    const bool moving =
        obstacle->history_motion_valid &&
        obstacle->history_speed_mps >= options.history_moving_speed_mps;
    history->static_streak = stationary ? history->static_streak + 1 : 0;
    history->moving_streak = moving ? history->moving_streak + 1 : 0;
    if (history->static_streak >= options.history_static_confirm_samples) {
      history->motion_state = State::kStatic;
      history->motion_state_source = "history";
    } else if (history->moving_streak >=
               options.history_moving_confirm_samples) {
      history->motion_state = State::kMoving;
      history->motion_state_source = "history";
    }
  }
  obstacle->history_is_static = history->motion_state == State::kStatic;
  obstacle->history_motion_state_source = history->motion_state_source;
  obstacle->history_motion_state = obstacle->history_is_static ? "static"
                                   : history->motion_state == State::kMoving
                                       ? "moving"
                                       : "unknown";
}

// Soft history direction used only to referee heading vs (vx,vy). Full fitted
// gates are not required: endpoint displacement of the ego-frame history is
// enough to tell which raw direction agrees with recent motion.
bool HistoryDirectionReferee(const WorldModelObstacle& obstacle,
                             double* referee_heading) {
  if (referee_heading == nullptr) return false;
  if (obstacle.has_fitted_direction &&
      std::isfinite(obstacle.fitted_heading)) {
    *referee_heading = obstacle.fitted_heading;
    return true;
  }
  constexpr double kMinRefereeDisplacementM = 0.2;
  if (obstacle.history_ego_frame.size() < 2) return false;
  const auto& a = obstacle.history_ego_frame.front();
  const auto& b = obstacle.history_ego_frame.back();
  if (!std::isfinite(a.x) || !std::isfinite(a.y) || !std::isfinite(b.x) ||
      !std::isfinite(b.y))
    return false;
  const double dx = b.x - a.x;
  const double dy = b.y - a.y;
  if (std::hypot(dx, dy) < kMinRefereeDisplacementM) return false;
  *referee_heading = std::atan2(dy, dx);
  return true;
}

double AbsHeadingDiff(double a, double b) {
  return std::fabs(geom::NormalizeAngle(a - b));
}

// Among body heading and native velocity, pick the one closer to history XY.
// Magnitude stays native. Used for native source and fitted→raw fallback.
void ApplyHistoryRefereedRawDirection(WorldModelObstacle* obstacle) {
  const double native_speed =
      std::hypot(obstacle->native_vx, obstacle->native_vy);
  auto use_unit = [&](double ux, double uy, const char* source) {
    if (std::isfinite(native_speed) && native_speed > kEps &&
        std::isfinite(ux) && std::isfinite(uy) &&
        std::hypot(ux, uy) > kEps) {
      const double n = std::hypot(ux, uy);
      obstacle->vx = native_speed * (ux / n);
      obstacle->vy = native_speed * (uy / n);
      obstacle->direction_source = source;
      return true;
    }
    return false;
  };
  double referee = 0.0;
  const bool have_referee = HistoryDirectionReferee(*obstacle, &referee);
  const bool have_heading = std::isfinite(obstacle->heading);
  const bool have_velocity = std::isfinite(obstacle->native_vx) &&
                             std::isfinite(obstacle->native_vy) &&
                             native_speed > kEps;
  if (have_referee && have_heading && have_velocity) {
    const double vel_dir =
        std::atan2(obstacle->native_vy, obstacle->native_vx);
    if (AbsHeadingDiff(referee, obstacle->heading) + kEps <
        AbsHeadingDiff(referee, vel_dir)) {
      if (use_unit(std::cos(obstacle->heading), std::sin(obstacle->heading),
                   "heading"))
        return;
    }
  } else if (have_referee && have_heading && !have_velocity) {
    if (use_unit(std::cos(obstacle->heading), std::sin(obstacle->heading),
                 "heading"))
      return;
  }
  obstacle->vx = obstacle->native_vx;
  obstacle->vy = obstacle->native_vy;
  obstacle->direction_source = "native";
}

void ApplySelectedObstacleDirection(
    const PredictionObstacleEnrichmentOptions& options,
    WorldModelObstacle* obstacle) {
  const char* source_name = ObstacleDirectionSourceName(options.direction_source);
  // The source selects direction only. Position/time fits must never replace
  // the measured speed magnitude used by risk and collision prediction.
  const auto use_direction = [obstacle, source_name](double vx, double vy) {
    const double direction_speed = std::hypot(vx, vy);
    const double native_speed =
        std::hypot(obstacle->native_vx, obstacle->native_vy);
    if (std::isfinite(direction_speed) && direction_speed > kEps &&
        std::isfinite(native_speed)) {
      obstacle->vx = native_speed * (vx / direction_speed);
      obstacle->vy = native_speed * (vy / direction_speed);
      obstacle->direction_source = source_name;
    } else {
      ApplyHistoryRefereedRawDirection(obstacle);
    }
  };
  switch (options.direction_source) {
    case ObstacleDirectionSource::kNative:
      ApplyHistoryRefereedRawDirection(obstacle);
      break;
    case ObstacleDirectionSource::kFitted:
      if (obstacle->has_fitted_direction) {
        use_direction(std::cos(obstacle->fitted_heading),
                      std::sin(obstacle->fitted_heading));
      } else {
        // Fitted gates failed: still let history XY choose heading vs (vx,vy).
        ApplyHistoryRefereedRawDirection(obstacle);
      }
      break;
    case ObstacleDirectionSource::kKalman:
    default:
      use_direction(obstacle->kalman_vx, obstacle->kalman_vy);
      break;
  }
}

}  // namespace

void ApplyLegacyStaticEvidence(bool legacy_static,
                               ObstacleHistoryBuffer* history,
                               WorldModelObstacle* obstacle) {
  if (history == nullptr || obstacle == nullptr || !legacy_static ||
      !history->has_last_sample)
    return;
  history->motion_state = ObstacleHistoryBuffer::MotionState::kStatic;
  history->motion_state_source = "legacy";
  history->static_streak = 0;
  history->moving_streak = 0;
  obstacle->history_is_static = true;
  obstacle->history_motion_state = "static";
  obstacle->history_motion_state_source = "legacy";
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
  // A stopped planning path may end behind the measured ego pose. Appending
  // that prefix after the history creates a backward segment and makes the
  // current pose an interior endpoint, preventing forward SL extrapolation.
  // Trim only the leading past geometry; keep subsequent curves intact.
  bool reached_future = path.empty();
  for (const auto& point : predicted_path) {
    if (!reached_future) {
      const double forward = (point.x - ego.loc_x) * std::cos(ego.loc_heading) +
                             (point.y - ego.loc_y) * std::sin(ego.loc_heading);
      if (forward < -kEps) {
        continue;
      }
      reached_future = true;
    }
    AppendFrenetPathPoint(point, &path);
  }
  RecomputeFrenetPathS(&path);
  return path;
}

void PrepareEgoFrontProjection(
    const EgoState& ego,
    const std::vector<WorldModelTrajectoryPoint>& frenet_path,
    PredictionObstacleEnrichmentOptions* options) {
  if (options != nullptr) {
    options->ego_front_projection =
        ComputeEgoFrontProjection(ego, frenet_path, *options);
  }
}

bool ProjectHistoryFitLead(const std::vector<WorldModelTrajectoryPoint>& path,
                           double x, double y, double* s) {
  PathProjection projection;
  if (s == nullptr || !std::isfinite(x) || !std::isfinite(y) ||
      !ProjectPointToPath(x, y, path, &projection) || !projection.valid ||
      projection.distance_m > 10.0) return false;
  *s = projection.s;
  return true;
}

void EnrichPredictionObstacle(
    const EgoState& ego, double ego_speed_mps, double timestamp_sec,
    const std::vector<WorldModelTrajectoryPoint>& frenet_path,
    const EgoRegionMap* region_map,
    const PredictionObstacleEnrichmentOptions& options,
    ObstacleAccelFilterState* accel_filter, const double* prev_sl_s,
    WorldModelObstacle* obstacle, bool* frenet_projected,
    ObstacleHistoryBuffer* history, const EgoState* measurement_ego,
    double measurement_timestamp_sec) {
  if (frenet_projected != nullptr) {
    *frenet_projected = false;
  }
  if (obstacle == nullptr || !ego.valid) {
    return;
  }

  obstacle->native_vx = obstacle->vx;
  obstacle->native_vy = obstacle->vy;
  obstacle->kalman_vx = 0.0;
  obstacle->kalman_vy = 0.0;
  obstacle->has_fitted_direction = false;
  obstacle->fitted_heading = 0.0;
  obstacle->history_ego_frame.clear();
  obstacle->direction_source.clear();
  obstacle->has_history_yaw_rate = false;
  obstacle->history_yaw_rate_radps = 0.0;
  obstacle->history_yaw_rate_residual_rad = 0.0;
  obstacle->history_heading = obstacle->heading;
  obstacle->history_reference_heading = 0.0;

  // ----- 1) Geometry: oriented box + named corners -----
  const geom::Polygon2D obstacle_polygon = BuildObstaclePolygon(*obstacle);
  FillBoxCornersFromPolygon(obstacle_polygon, obstacle);
  const auto front_projection = options.ego_front_projection.has_value()
      ? *options.ego_front_projection
      : ComputeEgoFrontProjection(ego, frenet_path, options);
  obstacle->front_gap = ComputeFrontGap(ego, obstacle_polygon, frenet_path,
                                        options, front_projection);

  // ----- 2) Native speed, historical direction, CA Kalman diagnostics
  PathProjection projection;
  const bool has_frenet = ProjectPointToPathWithWarmStart(
      obstacle->x, obstacle->y, frenet_path, options, prev_sl_s, &projection);
  obstacle->history_fit_skipped = options.fit_lead_s.has_value() && has_frenet &&
      obstacle->type == WorldModelObstacle::ObstacleType::VEHICLE &&
      std::isfinite(obstacle->heading) && std::isfinite(options.fit_lead_heading) &&
      std::cos(obstacle->heading - options.fit_lead_heading) >= std::cos(M_PI / 6.0) &&
      projection.s > *options.fit_lead_s + 20.0;
  const bool new_sample = !options.use_provided_kinematics &&
      AppendObstacleHistorySample(
          measurement_timestamp_sec == -1.0 ? timestamp_sec
                                            : measurement_timestamp_sec,
          measurement_ego != nullptr ? *measurement_ego : ego, *obstacle,
          options, history);
  if (!options.use_provided_kinematics && history != nullptr &&
      !obstacle->history_fit_skipped) {
    FitObstacleDirectionFromHistory(ego, *history, options, obstacle);
    FitObstacleYawRateFromHistory(ego, *history, options,
                                  has_frenet ? &projection : nullptr, obstacle);
    if (obstacle->has_fitted_direction) {
      history->has_trend_velocity = true;
      const double native_speed =
          std::hypot(obstacle->native_vx, obstacle->native_vy);
      const auto trend_world = EgoVectorToWorld(
          native_speed * std::cos(obstacle->fitted_heading),
          native_speed * std::sin(obstacle->fitted_heading),
          MakeAxes(ego.world_heading));
      history->trend_world_vx = trend_world.x;
      history->trend_world_vy = trend_world.y;
    } else {
      history->has_trend_velocity = false;
    }
    UpdateHistoryMotionState(new_sample, options, history, obstacle);
  }
  if (options.use_provided_kinematics) {
    obstacle->direction_source = "provided_lead";
    obstacle->speed_accel_filter = {};
  } else {
    UpdateObstacleKinematicFilter(ego, timestamp_sec, options, accel_filter,
                                  obstacle);
    obstacle->kalman_vx = obstacle->vx;
    obstacle->kalman_vy = obstacle->vy;
    ApplySelectedObstacleDirection(options, obstacle);
    if (obstacle->history_fit_skipped) {
      obstacle->vx = obstacle->native_vx;
      obstacle->vy = obstacle->native_vy;
      obstacle->direction_source = "native";
    }
    obstacle->speed_accel_filter = UpdateNativeSpeedKalman(
        obstacle->native_vx, obstacle->native_vy,
        measurement_timestamp_sec == -1.0 ? timestamp_sec : measurement_timestamp_sec,
        options.speed_accel, accel_filter != nullptr ? &accel_filter->speed_accel : nullptr);
    const double motion_heading = std::atan2(obstacle->vy, obstacle->vx);
    const double tx = std::cos(motion_heading), ty = std::sin(motion_heading);
    // Historical XY Kalman remains a normal-motion diagnostic. Only native
    // speed observations determine the signed tangential acceleration.
    const double normal_accel = -obstacle->ax * ty + obstacle->ay * tx;
    const double tangential_accel = obstacle->speed_accel_filter.valid
        ? obstacle->speed_accel_filter.accel_mps2 : 0.0;
    obstacle->ax = tangential_accel * tx - normal_accel * ty;
    obstacle->ay = tangential_accel * ty + normal_accel * tx;
    obstacle->has_acceleration = obstacle->speed_accel_filter.valid;
  }
  const EgoFrameAxes axes = MakeAxes(ego.loc_heading);
  const geom::Point2D ego_v_world = EgoVelocityWorld(ego);
  const geom::Point2D ego_a_world = EgoAccelerationWorld(ego);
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

  obstacle->sl_coordinate.valid = has_frenet;
  // ----- 3) Frenet (s, l) on ego_history + predicted path -----
  // Local window around previous SL_s when available; validate |Δs|,
  // otherwise fall back to a full-path projection.
  if (has_frenet) {
    obstacle->sl_coordinate.SL_s = projection.s;
    obstacle->sl_coordinate.SL_l = projection.l;
    // Absolute longitudinal velocity; independent of path-point speed.
    obstacle->sl_coordinate.SL_s_dot =
        obstacle->vx * projection.tangent_x +
        obstacle->vy * projection.tangent_y;
    // Left-positive dl/dt: obstacle velocity along the path normal.
    // Squeeze lat TTC may use this instead of body-frame vel_y_rel.
    obstacle->sl_coordinate.SL_l_dot =
        obstacle->vx * (-projection.tangent_y) +
        obstacle->vy * projection.tangent_x;
    obstacle->sl_coordinate.path_heading =
        std::atan2(projection.tangent_y, projection.tangent_x);
    obstacle->sl_coordinate.ego_path_heading =
        front_projection.ego_path_heading;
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
    const double gap_m = FrontHardBrakeGapM(*obstacle, options.ego_front_offset_m);
    const bool in_front_corridor =
        gap_m > kEps &&
        std::fabs(obstacle->sl_coordinate.SL_l) <=
            std::max(options.ego_half_width_m,
                     options.longitudinal_risk_lat_gate_m);

    if (!in_front_corridor) {
      obstacle->ttc_sec = options.no_risk_time_sec;
      obstacle->thw_sec = options.no_risk_time_sec;
    } else {
      const double ego_speed_s = EgoLongitudinalSpeedMps(
          ego, ego_speed_mps, obstacle->sl_coordinate);
      const double closing_speed = ego_speed_s - obstacle->sl_coordinate.SL_s_dot;
      const double closing_accel =
          EgoLongitudinalAccelMps2(ego, obstacle->sl_coordinate) -
          ObstacleLongitudinalAccelMps2(*obstacle, ego.loc_heading);
      const double remaining_gap_m =
          gap_m - std::max(0.0, options.ttc_safety_margin_m);
      if (remaining_gap_m <= kEps) {
        obstacle->ttc_sec = 0.0;
      } else {
        obstacle->ttc_sec =
            SolveClosingTime(remaining_gap_m, closing_speed, closing_accel,
                             options.no_risk_time_sec);
      }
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
  if (!options.use_provided_kinematics) {
    SuppressAdjacentLaneLateralAccel(has_frenet, options, obstacle);
  }
  const auto final_relative_a = WorldVectorToEgo(
      obstacle->ax - ego_a_world.x, obstacle->ay - ego_a_world.y, axes);
  obstacle->accel_x_rel = final_relative_a.x;
  obstacle->accel_y_rel = final_relative_a.y;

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

void PruneObstacleHistories(const std::vector<WorldModelObstacle>& obstacles,
                            ObstacleHistoryMap* histories) {
  if (histories == nullptr || histories->empty()) {
    return;
  }
  std::unordered_map<uint32_t, bool> alive;
  alive.reserve(obstacles.size());
  for (const auto& obstacle : obstacles) {
    alive[obstacle.id] = true;
  }
  for (auto it = histories->begin(); it != histories->end();) {
    if (alive.find(it->first) == alive.end()) {
      it = histories->erase(it);
    } else {
      ++it;
    }
  }
}

#ifdef SAFETY_GUARDIAN_ENABLE_TEST_HOOKS
namespace prediction_obstacle_enrichment_test_hooks {

geometry::Point2D WorldVectorToEgoForTest(double x, double y, double heading) {
  return WorldVectorToEgo(x, y, MakeAxes(heading));
}
geometry::Point2D EgoVectorToWorldForTest(double x, double y, double heading) {
  return EgoVectorToWorld(x, y, MakeAxes(heading));
}
geometry::Point2D WorldPointToEgoForTest(double x, double y, double ego_x,
                                         double ego_y, double ego_heading) {
  return WorldPointToEgo(x, y, ego_x, ego_y, MakeAxes(ego_heading));
}
geometry::Point2D EgoVelocityWorldForTest(const EgoState& ego) {
  return EgoVelocityWorld(ego);
}
geometry::Point2D EgoAccelerationWorldForTest(const EgoState& ego) {
  return EgoAccelerationWorld(ego);
}
bool IsFiniteObstaclePoseForTest(const WorldModelObstacle& obstacle) {
  return IsFiniteObstaclePose(obstacle);
}
geometry::Polygon2D BuildObstaclePolygonForTest(
    const WorldModelObstacle& obstacle) {
  return BuildObstaclePolygon(obstacle);
}
double SolveClosingTimeForTest(double gap_m, double closing_speed_mps,
                               double closing_accel_mps2,
                               double no_risk_time_sec) {
  return SolveClosingTime(gap_m, closing_speed_mps, closing_accel_mps2,
                          no_risk_time_sec);
}
bool PolygonsOverlapForTest(const geometry::Polygon2D& lhs, bool lhs_valid,
                            double min_x, double max_x, double min_y,
                            double max_y, const geometry::Polygon2D& rhs) {
  geometry::Aabb2D aabb;
  aabb.valid = lhs_valid;
  aabb.min_x = min_x;
  aabb.max_x = max_x;
  aabb.min_y = min_y;
  aabb.max_y = max_y;
  return PolygonsOverlap(lhs, aabb, rhs);
}
bool PassesCrossingVelocityGateForTest(
    bool left_side, double vel_y_rel,
    const PredictionObstacleEnrichmentOptions& options) {
  return PassesCrossingVelocityGate(left_side, vel_y_rel, options);
}
double AbsHeadingDiffForTest(double lhs, double rhs) {
  return AbsHeadingDiff(lhs, rhs);
}

struct ProjectionForTest {
  bool valid = false;
  bool clamped_to_endpoint = false;
  double s = 0.0;
  double l = 0.0;
  double distance_m = 0.0;
  double tangent_x = 1.0;
  double tangent_y = 0.0;
};

bool ProjectPointToPathForTest(
    double px, double py,
    const std::vector<WorldModelTrajectoryPoint>& path, double s_min,
    double s_max, ProjectionForTest* projection) {
  if (projection == nullptr) {
    return false;
  }
  PathProjection internal;
  const bool ok = ProjectPointToPath(px, py, path, &internal, s_min, s_max);
  projection->valid = internal.valid;
  projection->clamped_to_endpoint = internal.clamped_to_endpoint;
  projection->s = internal.s;
  projection->l = internal.l;
  projection->distance_m = internal.distance_m;
  projection->tangent_x = internal.tangent_x;
  projection->tangent_y = internal.tangent_y;
  return ok;
}

EgoFrontProjection EgoFrontProjectionForTest(
    const EgoState& ego, const std::vector<WorldModelTrajectoryPoint>& path,
    const PredictionObstacleEnrichmentOptions& options) {
  return ComputeEgoFrontProjection(ego, path, options);
}

std::pair<geometry::Point2D, geometry::Point2D> EgoFrontEdgeForTest(
    const EgoState& ego, const PredictionObstacleEnrichmentOptions& options) {
  return EgoFrontEdge(ego, options);
}

}  // namespace prediction_obstacle_enrichment_test_hooks
#endif

}  // namespace safety_guardian
}  // namespace deepway
