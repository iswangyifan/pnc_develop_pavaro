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

struct AxisKalmanOptions {
  double jerk_std = 2.5;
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
    obstacle->ay = 0.0;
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

void AppendObstacleHistorySample(double timestamp_sec, const EgoState& ego,
                                 const WorldModelObstacle& obstacle,
                                 double window_sec,
                                 ObstacleHistoryBuffer* history) {
  if (history == nullptr || !std::isfinite(timestamp_sec) ||
      !IsFiniteWorldPose(ego) || !std::isfinite(obstacle.x) ||
      !std::isfinite(obstacle.y)) {
    return;
  }
  ObstacleHistorySample sample;
  sample.t = timestamp_sec;
  sample.ego_world_x = ego.world_x;
  sample.ego_world_y = ego.world_y;
  sample.ego_world_heading = ego.world_heading;
  sample.obstacle_x = obstacle.x;
  sample.obstacle_y = obstacle.y;
  history->samples.push_back(sample);

  const double window = std::max(0.0, window_sec);
  while (!history->samples.empty() &&
         timestamp_sec - history->samples.front().t > window) {
    history->samples.erase(history->samples.begin());
  }
}

geom::Point2D HistorySampleToCurrentEgo(const ObstacleHistorySample& sample,
                                        const EgoState& ego_now) {
  const EgoFrameAxes prev_axes = MakeAxes(sample.ego_world_heading);
  const geom::Point2D p_ego = {sample.obstacle_x, sample.obstacle_y};
  const geom::Point2D p_world_offset =
      EgoVectorToWorld(p_ego.x, p_ego.y, prev_axes);
  return WorldPointToEgo(sample.ego_world_x + p_world_offset.x,
                         sample.ego_world_y + p_world_offset.y,
                         ego_now.world_x, ego_now.world_y,
                         MakeAxes(ego_now.world_heading));
}

void FitObstacleVelocityFromHistory(
    const EgoState& ego, const ObstacleHistoryBuffer& history,
    const PredictionObstacleEnrichmentOptions& options,
    WorldModelObstacle* obstacle) {
  obstacle->has_fitted_velocity = false;
  obstacle->fitted_vx = 0.0;
  obstacle->fitted_vy = 0.0;
  obstacle->fitted_heading = 0.0;
  obstacle->history_ego_frame.clear();
  if (history.samples.empty() || !IsFiniteWorldPose(ego)) {
    return;
  }

  std::vector<geom::Point2D> points;
  points.reserve(history.samples.size());
  obstacle->history_ego_frame.reserve(history.samples.size());
  for (const auto& sample : history.samples) {
    const geom::Point2D p = HistorySampleToCurrentEgo(sample, ego);
    points.push_back(p);
    WorldModelObstacle::HistoryEgoPoint debug_point;
    debug_point.x = p.x;
    debug_point.y = p.y;
    obstacle->history_ego_frame.push_back(debug_point);
  }

  const std::size_t min_points = std::max<std::size_t>(2, options.fitted_min_points);
  if (points.size() < min_points) {
    return;
  }
  const double dt = history.samples.back().t - history.samples.front().t;
  if (!std::isfinite(dt) || dt < std::max(0.0, options.fitted_min_dt_sec)) {
    return;
  }
  const double dx = points.back().x - points.front().x;
  const double dy = points.back().y - points.front().y;
  if (!std::isfinite(dx) || !std::isfinite(dy)) {
    return;
  }
  const double displacement = std::hypot(dx, dy);
  if (displacement < std::max(0.0, options.fitted_min_displacement_m)) {
    return;
  }

  const double heading = std::atan2(dy, dx);
  const double speed = displacement / dt;
  obstacle->fitted_heading = heading;
  obstacle->fitted_vx = speed * std::cos(heading);
  obstacle->fitted_vy = speed * std::sin(heading);
  obstacle->has_fitted_velocity = true;
}

void ApplySelectedObstacleVelocity(
    const PredictionObstacleEnrichmentOptions& options, bool is_virtual,
    WorldModelObstacle* obstacle) {
  const char* source_name = ObstacleVelocitySourceName(options.velocity_source);
  if (is_virtual) {
    obstacle->vx = obstacle->native_vx;
    obstacle->vy = obstacle->native_vy;
    obstacle->velocity_source = "native";
    return;
  }
  switch (options.velocity_source) {
    case ObstacleVelocitySource::kNative:
      obstacle->vx = obstacle->native_vx;
      obstacle->vy = obstacle->native_vy;
      obstacle->velocity_source = source_name;
      break;
    case ObstacleVelocitySource::kFitted:
      if (obstacle->has_fitted_velocity) {
        obstacle->vx = obstacle->fitted_vx;
        obstacle->vy = obstacle->fitted_vy;
        obstacle->velocity_source = source_name;
      } else {
        obstacle->vx = obstacle->kalman_vx;
        obstacle->vy = obstacle->kalman_vy;
        obstacle->velocity_source = "kalman";
      }
      break;
    case ObstacleVelocitySource::kKalman:
    default:
      obstacle->vx = obstacle->kalman_vx;
      obstacle->vy = obstacle->kalman_vy;
      obstacle->velocity_source = "kalman";
      break;
  }
}

}  // namespace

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
    WorldModelObstacle* obstacle, bool* frenet_projected,
    ObstacleHistoryBuffer* history) {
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
  obstacle->has_fitted_velocity = false;
  obstacle->fitted_vx = 0.0;
  obstacle->fitted_vy = 0.0;
  obstacle->fitted_heading = 0.0;
  obstacle->history_ego_frame.clear();
  obstacle->velocity_source.clear();

  // ----- 1) Geometry: oriented box + named corners -----
  const geom::Polygon2D obstacle_polygon = BuildObstaclePolygon(*obstacle);
  FillBoxCornersFromPolygon(obstacle_polygon, obstacle);

  // ----- 2) Velocity: native snapshot, 1 s history fit, CA Kalman, then switch
  if (!obstacle->is_virtual) {
    AppendObstacleHistorySample(timestamp_sec, ego, *obstacle,
                                options.history_window_sec, history);
    if (history != nullptr) {
      FitObstacleVelocityFromHistory(ego, *history, options, obstacle);
    }
    UpdateObstacleKinematicFilter(ego, timestamp_sec, options, accel_filter,
                                  obstacle);
    obstacle->kalman_vx = obstacle->vx;
    obstacle->kalman_vy = obstacle->vy;
  } else {
    if (history != nullptr) {
      history->samples.clear();
    }
    obstacle->has_acceleration = false;
    obstacle->ax = 0.0;
    obstacle->ay = 0.0;
  }
  ApplySelectedObstacleVelocity(options, obstacle->is_virtual, obstacle);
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
        obstacle->vx * projection.tangent_x +
        obstacle->vy * projection.tangent_y - projection.path_speed;
    // Left-positive dl/dt: obstacle velocity along the path normal.
    // Squeeze / cut-in lat TTC may use this instead of body-frame vel_y_rel.
    obstacle->sl_coordinate.SL_l_dot =
        obstacle->vx * (-projection.tangent_y) +
        obstacle->vy * projection.tangent_x;
    obstacle->sl_coordinate.path_heading =
        std::atan2(projection.tangent_y, projection.tangent_x);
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
    const double path_heading = obstacle->sl_coordinate.path_heading;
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
  SuppressAdjacentLaneLateralAccel(has_frenet, options, obstacle);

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

}  // namespace safety_guardian
}  // namespace deepway
