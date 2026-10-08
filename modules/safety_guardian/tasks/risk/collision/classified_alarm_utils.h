/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_RISK_COLLISION_CLASSIFIED_ALARM_UTILS_H_
#define SAFETY_GUARDIAN_TASKS_RISK_COLLISION_CLASSIFIED_ALARM_UTILS_H_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "common/geometry/collision_query_engine.h"
#include "common/geometry/geometry2d.h"
#include "common/input/input_snapshot.h"
#include "common/logger.h"
#include "common/risk/risk_evidence.h"
#include "common/risk/risk_evidence_builder.h"
#include "common/risk/risk_ledger.h"
#include "common/types/ego_state.h"
#include "common/types/trajectory_point.h"
#include "common/world/world_model.h"

namespace deepway {
namespace safety_guardian {
namespace classified_alarm {

constexpr double kDegToRad = M_PI / 180.0;
// EmObstacle.is_debug_obstacle: 0=reserve, 1=主功能目标, 2=被过滤目标.
constexpr uint32_t kPrimaryDebugObstacle = 1;
// PerceptionObstacle.fusion_state bitmask: 8=occ. Equality means OCC-only.
constexpr int32_t kOccOnlyFusionState = 8;
// Pedestrian / bicycle / cart / motorcycle typical extent. Car and truck
// boxes mislabeled as PEDESTRIAN in this bag were 4.0x1.6 m and 6–12 m.
constexpr double kMaxVruLengthM = 4.0;
constexpr double kMaxVruWidthM = 2.0;

inline bool IsVehicleSubType(
    WorldModelObstacle::ObstacleSubType sub_type) {
  using SubType = WorldModelObstacle::ObstacleSubType;
  switch (sub_type) {
    case SubType::ST_CAR:
    case SubType::ST_LIGHT_TRUCK:
    case SubType::ST_TOW_TRUCK:
    case SubType::ST_TRAILER:
    case SubType::ST_FREIGHT_HAULER:
    case SubType::ST_ENGINEERING_TRUCK:
    case SubType::ST_BUS:
    case SubType::ST_FIRE_ENGINE:
    case SubType::ST_NONSTANDARD_VEHICLE:
      return true;
    default:
      return false;
  }
}

inline bool IsVruSubType(WorldModelObstacle::ObstacleSubType sub_type) {
  using SubType = WorldModelObstacle::ObstacleSubType;
  return sub_type == SubType::ST_PEDESTRIAN || sub_type == SubType::ST_CART ||
         sub_type == SubType::ST_MOTORCYCLE ||
         sub_type == SubType::ST_TRICYCLE;
}

inline bool IsVruType(WorldModelObstacle::ObstacleType type) {
  return type == WorldModelObstacle::ObstacleType::PEDESTRIAN ||
         type == WorldModelObstacle::ObstacleType::BICYCLE;
}

inline bool FitsVruSize(const WorldModelObstacle& obstacle) {
  const bool has_length =
      std::isfinite(obstacle.length) && obstacle.length > 0.0;
  const bool has_width =
      std::isfinite(obstacle.width) && obstacle.width > 0.0;
  if (!has_length && !has_width) {
    return true;
  }
  if (has_length && obstacle.length > kMaxVruLengthM) {
    return false;
  }
  if (has_width && obstacle.width > kMaxVruWidthM) {
    return false;
  }
  return true;
}

inline bool IsVehicle(const WorldModelObstacle& obstacle) {
  if (IsVruSubType(obstacle.sub_type)) {
    return false;
  }
  if (IsVehicleSubType(obstacle.sub_type)) {
    return true;
  }
  return obstacle.type == WorldModelObstacle::ObstacleType::VEHICLE;
}

inline bool IsVru(const WorldModelObstacle& obstacle) {
  if (IsVehicleSubType(obstacle.sub_type) || !FitsVruSize(obstacle)) {
    return false;
  }
  if (IsVruSubType(obstacle.sub_type)) {
    return true;
  }
  return IsVruType(obstacle.type);
}

inline double ObstacleSpeedMps(const WorldModelObstacle& obstacle) {
  return std::hypot(obstacle.vx, obstacle.vy);
}

inline double HeadingAbsDiffDeg(const WorldModelObstacle& obstacle,
                                const EgoState& ego) {
  if (!ego.valid || !std::isfinite(obstacle.heading) ||
      !std::isfinite(ego.loc_heading)) {
    return 180.0;
  }
  return std::fabs(geometry::NormalizeAngle(obstacle.heading -
                                            ego.loc_heading)) /
         kDegToRad;
}

inline bool IsSameDirection(const WorldModelObstacle& obstacle,
                            const EgoState& ego,
                            double max_heading_diff_deg) {
  return HeadingAbsDiffDeg(obstacle, ego) <= max_heading_diff_deg;
}

inline bool IsOppositeDirection(const WorldModelObstacle& obstacle,
                                const EgoState& ego,
                                double min_heading_diff_deg) {
  return HeadingAbsDiffDeg(obstacle, ego) >= min_heading_diff_deg;
}

inline double LateralClosingTowardEgo(bool left_side, double vel_y_rel) {
  return left_side ? -vel_y_rel : vel_y_rel;
}

// Squeeze / cut-in lateral TTC rate. Both frames are left-positive, so
// LateralClosingTowardEgo applies unchanged. Frenet uses planning-path
// SL_l_dot (v · n); body frame uses vel_y_rel.
inline double LateralRateForLatTtc(const WorldModelObstacle& obstacle,
                                   bool use_frenet_lat_ttc) {
  if (use_frenet_lat_ttc) {
    return obstacle.sl_coordinate.SL_l_dot;
  }
  return obstacle.vel_y_rel;
}

// AABB half-size along the path normal. Parallel to the path → width/2.
inline double ObstacleLateralHalfExtent(double heading_rel_rad, double length,
                                        double width) {
  const double half_l =
      0.5 * std::max(0.0, std::isfinite(length) ? length : 0.0);
  const double half_w =
      0.5 * std::max(0.0, std::isfinite(width) ? width : 0.0);
  if (!std::isfinite(heading_rel_rad)) {
    return half_w;
  }
  return std::fabs(half_l * std::sin(heading_rel_rad)) +
         std::fabs(half_w * std::cos(heading_rel_rad));
}

inline double PathRelativeHeading(const WorldModelObstacle& obstacle) {
  if (!std::isfinite(obstacle.heading) ||
      !std::isfinite(obstacle.sl_coordinate.path_heading)) {
    return 0.0;
  }
  return geometry::NormalizeAngle(obstacle.heading -
                                  obstacle.sl_coordinate.path_heading);
}

// Velocity heading vs path tangent. Lane-change targets often yaw-lag: body
// still ~parallel while vx/vy already point inward. Inner-curve parallel
// traffic stays near 0 because Cartesian velocity follows the lane.
inline double VelocityPathRelativeHeading(const WorldModelObstacle& obstacle) {
  if (!std::isfinite(obstacle.vx) || !std::isfinite(obstacle.vy) ||
      !std::isfinite(obstacle.sl_coordinate.path_heading)) {
    return PathRelativeHeading(obstacle);
  }
  if (std::hypot(obstacle.vx, obstacle.vy) < 0.5) {
    return PathRelativeHeading(obstacle);
  }
  return geometry::NormalizeAngle(std::atan2(obstacle.vy, obstacle.vx) -
                                  obstacle.sl_coordinate.path_heading);
}

inline double SignedInwardDeg(bool left_side, double heading_rel_rad) {
  return (left_side ? -heading_rel_rad : heading_rel_rad) / kDegToRad;
}

// Positive when the obstacle's heading points toward the path from that side.
// Left: clockwise (negative yaw). Right: counterclockwise (positive yaw).
inline double InwardHeadingDeg(bool left_side, const WorldModelObstacle& obstacle) {
  return SignedInwardDeg(left_side, PathRelativeHeading(obstacle));
}

inline double InwardVelocityHeadingDeg(bool left_side,
                                       const WorldModelObstacle& obstacle) {
  return SignedInwardDeg(left_side, VelocityPathRelativeHeading(obstacle));
}

// Body inward, or velocity inward when allow_velocity_heading is set.
inline double InwardMotionHeadingDeg(bool left_side,
                                     const WorldModelObstacle& obstacle,
                                     bool allow_velocity_heading) {
  const double body = InwardHeadingDeg(left_side, obstacle);
  if (!allow_velocity_heading) {
    return body;
  }
  return std::max(body, InwardVelocityHeadingDeg(left_side, obstacle));
}

// Legacy body-or-velocity inward gate (45° skip). Squeeze TTC uses
// PassesInwardHeadingBoth / PassesOncomingHeadingBoth instead.
inline bool PassesInwardHeading(bool left_side,
                                const WorldModelObstacle& obstacle,
                                double min_inward_heading_deg,
                                bool allow_velocity_heading = false) {
  if (!(min_inward_heading_deg > 0.0)) {
    return true;
  }
  const double abs_body_deg =
      std::fabs(PathRelativeHeading(obstacle)) / kDegToRad;
  if (abs_body_deg > 45.0) {
    return true;
  }
  if (allow_velocity_heading) {
    const double abs_vel_deg =
        std::fabs(VelocityPathRelativeHeading(obstacle)) / kDegToRad;
    if (abs_vel_deg > 45.0) {
      return true;
    }
  }
  return InwardMotionHeadingDeg(left_side, obstacle, allow_velocity_heading) >=
         min_inward_heading_deg;
}

// Cut-in TTC path (gap > occupancy band): body AND velocity must both point
// inward by at least the threshold (same inward sign). Occupancy skips this.
inline bool PassesInwardHeadingBoth(bool left_side,
                                    const WorldModelObstacle& obstacle,
                                    double min_inward_heading_deg) {
  if (!(min_inward_heading_deg > 0.0)) {
    return true;
  }
  const double body = InwardHeadingDeg(left_side, obstacle);
  const double vel = InwardVelocityHeadingDeg(left_side, obstacle);
  return body >= min_inward_heading_deg && vel >= min_inward_heading_deg;
}

// Path-relative heading in [0, 360). NormalizeAngle is (-180, 180].
inline double HeadingDeg360(double heading_rel_rad) {
  if (!std::isfinite(heading_rel_rad)) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  double deg = heading_rel_rad / kDegToRad;
  while (deg < 0.0) {
    deg += 360.0;
  }
  while (deg >= 360.0) {
    deg -= 360.0;
  }
  return deg;
}

inline bool HeadingDeg360InRange(double heading_rel_rad, double min_deg,
                                 double max_deg) {
  if (!(max_deg >= min_deg)) {
    return false;
  }
  const double deg = HeadingDeg360(heading_rel_rad);
  if (!std::isfinite(deg)) {
    return false;
  }
  return deg >= min_deg && deg <= max_deg;
}

// Oncoming TTC: body AND velocity in a side-dependent 0-360 band.
// Left  (180+tol)~(180+crossing_min) default 184°~225°.
// Right crossing_min~(180-tol)         default 45°~176°.
// Occupancy skips this. min_inward <= 0 disables.
inline bool PassesOncomingHeadingBoth(bool left_side,
                                      const WorldModelObstacle& obstacle,
                                      double min_inward_heading_deg,
                                      double crossing_min_deg) {
  if (!(min_inward_heading_deg > 0.0)) {
    return true;
  }
  const double lo = left_side ? 180.0 + min_inward_heading_deg
                              : crossing_min_deg;
  const double hi = left_side ? 180.0 + crossing_min_deg
                              : 180.0 - min_inward_heading_deg;
  if (!(hi >= lo)) {
    return false;
  }
  return HeadingDeg360InRange(PathRelativeHeading(obstacle), lo, hi) &&
         HeadingDeg360InRange(VelocityPathRelativeHeading(obstacle), lo, hi);
}

// Lateral body-to-body gap in Frenet: |SL_l| minus ego half-width minus the
// obstacle's path-normal half-extent. Unset SL_l must not invent a zero gap.
inline double SideGapM(const WorldModelObstacle& obstacle,
                       double ego_half_width_m) {
  constexpr double kGapEps = 1.0e-3;
  if (obstacle.region.ego_body_area) {
    return 0.0;
  }
  const double abs_l = std::fabs(obstacle.sl_coordinate.SL_l);
  if (!std::isfinite(abs_l) || abs_l < kGapEps) {
    return std::numeric_limits<double>::infinity();
  }
  const double obs_half = ObstacleLateralHalfExtent(
      PathRelativeHeading(obstacle), obstacle.length, obstacle.width);
  return abs_l - std::max(0.0, ego_half_width_m) - obs_half;
}

inline double LongitudinalSFromEgo(double x, double y, const EgoState& ego) {
  const double dx = x - ego.loc_x;
  const double dy = y - ego.loc_y;
  return dx * std::cos(ego.loc_heading) + dy * std::sin(ego.loc_heading);
}

constexpr double kLeadPathQueryEps = 1.0e-6;

inline void ExtendPathPointToS(WorldModelTrajectoryPoint* point, double s) {
  if (point == nullptr || !std::isfinite(s)) {
    return;
  }
  const double ds = s - point->s;
  if (!(std::fabs(ds) > kLeadPathQueryEps)) {
    point->s = s;
    return;
  }
  point->x += ds * std::cos(point->theta);
  point->y += ds * std::sin(point->theta);
  point->s = s;
}

// Clip t from [*t0, *t1] into the slab |coordinate| <= limit.
inline bool ClipLeadPathToSlab(double start, double end, double limit,
                               double* t0, double* t1) {
  const double delta = end - start;
  if (std::fabs(delta) <= kLeadPathQueryEps) {
    return start >= -limit - kLeadPathQueryEps &&
           start <= limit + kLeadPathQueryEps;
  }
  double enter = (-limit - start) / delta;
  double exit = (limit - start) / delta;
  if (enter > exit) {
    std::swap(enter, exit);
  }
  *t0 = std::max(*t0, enter);
  *t1 = std::min(*t1, exit);
  return *t0 <= *t1 + kLeadPathQueryEps;
}

inline bool SegmentEntersLeadAabb(double x0, double y0, double x1, double y1,
                                  double half_length, double half_width,
                                  double* t_enter) {
  double t0 = 0.0;
  double t1 = 1.0;
  if (!ClipLeadPathToSlab(x0, x1, half_length, &t0, &t1) ||
      !ClipLeadPathToSlab(y0, y1, half_width, &t0, &t1)) {
    return false;
  }
  if (t1 < -kLeadPathQueryEps || t0 > 1.0 + kLeadPathQueryEps) {
    return false;
  }
  *t_enter = std::min(1.0, std::max(0.0, t0));
  return true;
}

// First path-s at which the centerline enters the lead oriented box.
inline bool FirstPathSEnteringLeadBox(
    const std::vector<WorldModelTrajectoryPoint>& path,
    const geometry::Point2D& center, double heading, double half_length,
    double half_width, double* entry_s) {
  if (entry_s == nullptr || path.size() < 2U ||
      half_length <= kLeadPathQueryEps) {
    return false;
  }
  const double cos_h = std::cos(heading);
  const double sin_h = std::sin(heading);
  for (std::size_t i = 0; i + 1U < path.size(); ++i) {
    const auto& a = path[i];
    const auto& b = path[i + 1U];
    if (!std::isfinite(a.x) || !std::isfinite(a.y) || !std::isfinite(a.s) ||
        !std::isfinite(b.x) || !std::isfinite(b.y) || !std::isfinite(b.s)) {
      continue;
    }
    const double dx0 = a.x - center.x;
    const double dy0 = a.y - center.y;
    const double dx1 = b.x - center.x;
    const double dy1 = b.y - center.y;
    const double lx0 = dx0 * cos_h + dy0 * sin_h;
    const double ly0 = -dx0 * sin_h + dy0 * cos_h;
    const double lx1 = dx1 * cos_h + dy1 * sin_h;
    const double ly1 = -dx1 * sin_h + dy1 * cos_h;
    double t = 0.0;
    if (!SegmentEntersLeadAabb(lx0, ly0, lx1, ly1, half_length, half_width,
                               &t)) {
      continue;
    }
    *entry_s = a.s + t * (b.s - a.s);
    return true;
  }
  return false;
}

// Path for lead entry. Missing geometry becomes a heading ray so straight-line
// unit tests without a paved trajectory still clamp at the lead box.
inline std::vector<WorldModelTrajectoryPoint> BuildLeadQueryPath(
    const std::vector<WorldModelTrajectoryPoint>& path, const EgoState& ego,
    double query_end_s) {
  std::vector<WorldModelTrajectoryPoint> query;
  if (path.size() >= 2U) {
    query = path;
  } else {
    WorldModelTrajectoryPoint start;
    start.x = ego.loc_x;
    start.y = ego.loc_y;
    start.theta = ego.loc_heading;
    start.s = 0.0;
    WorldModelTrajectoryPoint end = start;
    ExtendPathPointToS(&end, std::max(query_end_s, start.s + 1.0));
    query.push_back(start);
    query.push_back(end);
    return query;
  }
  if (std::isfinite(query_end_s) &&
      query.back().s + kLeadPathQueryEps < query_end_s) {
    auto extended = query.back();
    ExtendPathPointToS(&extended, query_end_s);
    if (extended.s > query.back().s + kLeadPathQueryEps) {
      query.push_back(extended);
    }
  }
  return query;
}

inline bool ParseFollowVehicleId(const std::string& text, int32_t* id) {
  if (id == nullptr || text.empty() || text == "-1") {
    return false;
  }
  char* end = nullptr;
  const long parsed = std::strtol(text.c_str(), &end, 10);
  if (end == text.c_str() || end == nullptr || *end != '\0') {
    return false;
  }
  *id = static_cast<int32_t>(parsed);
  return true;
}

inline const pnc::LeadVehicle* SelectLeadVehicle(
    const InputSnapshot& input) {
  if (!input.lead_vehicles.received ||
      input.lead_vehicles_snapshot.lead_vehicles_size() == 0) {
    return nullptr;
  }
  const auto& lead_vehicles = input.lead_vehicles_snapshot.lead_vehicles();
  const auto& planning = input.planning_snapshot;
  if (!planning.follow_vehicle_id.empty() &&
      planning.follow_vehicle_id != "-1") {
    for (const auto& vehicle : lead_vehicles) {
      if (std::to_string(vehicle.id()) == planning.follow_vehicle_id) {
        return &vehicle;
      }
    }
    int32_t follow_id = 0;
    if (ParseFollowVehicleId(planning.follow_vehicle_id, &follow_id)) {
      for (const auto& vehicle : lead_vehicles) {
        if (vehicle.id() == follow_id) {
          return &vehicle;
        }
      }
    }
  }
  if (lead_vehicles.size() == 1) {
    return &lead_vehicles.Get(0);
  }
  const pnc::LeadVehicle* best = nullptr;
  double best_score = std::numeric_limits<double>::infinity();
  for (const auto& vehicle : lead_vehicles) {
    if (!vehicle.has_position() || !geometry::IsFinite(vehicle.position().x()) ||
        !geometry::IsFinite(vehicle.position().y())) {
      continue;
    }
    const double x = vehicle.position().x();
    const double y = vehicle.position().y();
    if (x <= 0.0) {
      continue;
    }
    const double score = x * x + y * y;
    if (score < best_score) {
      best_score = score;
      best = &vehicle;
    }
  }
  return best;
}

// Lead bound: first path-s where the ego trajectory enters the lead oriented
// box, minus margin. No entry → false (caller treats as no clamp).
inline bool LeadRearPathSFromPose(
    const geometry::Point2D& center, double heading, double length_m,
    double width_m, const EgoState& ego,
    const std::vector<WorldModelTrajectoryPoint>& path, double margin_m,
    double* lead_rear_s) {
  if (lead_rear_s == nullptr || !(length_m > kLeadPathQueryEps)) {
    return false;
  }
  const double half_length = 0.5 * length_m;
  const double half_width = width_m > kLeadPathQueryEps ? 0.5 * width_m : 0.0;
  const double query_end_s = std::max(
      100.0, LongitudinalSFromEgo(center.x, center.y, ego) + half_length + 20.0);
  const auto query = BuildLeadQueryPath(path, ego, query_end_s);
  double entry_s = 0.0;
  if (!FirstPathSEnteringLeadBox(query, center, heading, half_length,
                                 half_width, &entry_s)) {
    return false;
  }
  *lead_rear_s = entry_s - std::max(0.0, margin_m);
  return true;
}

// Current-pose lead entry along the ego trajectory (no motion).
inline bool LeadRearPathS(const InputSnapshot& input, const EgoState& ego,
                          const std::vector<WorldModelTrajectoryPoint>& path,
                          double margin_m, double* lead_rear_s) {
  const pnc::LeadVehicle* lead = SelectLeadVehicle(input);
  if (lead == nullptr || !lead->has_position() ||
      !geometry::IsFinite(lead->position().x()) ||
      !geometry::IsFinite(lead->position().y())) {
    return false;
  }
  const geometry::Point2D center{lead->position().x(), lead->position().y()};
  const double heading =
      lead->position().has_theta() && geometry::IsFinite(lead->position().theta())
          ? lead->position().theta()
          : ego.loc_heading;
  const double length =
      lead->has_length() && lead->length() > 1.0e-6 ? lead->length() : 0.0;
  const double width =
      lead->has_width() && lead->width() > 1.0e-6 ? lead->width() : 0.0;
  return LeadRearPathSFromPose(center, heading, length, width, ego, path,
                               margin_m, lead_rear_s);
}

// CV-propagate lead center by speed * t along lead heading, then path-s entry
// into that pose. t<=0 or missing/non-finite speed → current pose.
inline bool LeadRearPathSAtTime(
    const InputSnapshot& input, const EgoState& ego,
    const std::vector<WorldModelTrajectoryPoint>& path, double time_sec,
    double margin_m, double* lead_rear_s) {
  const pnc::LeadVehicle* lead = SelectLeadVehicle(input);
  if (lead == nullptr || !lead->has_position() ||
      !geometry::IsFinite(lead->position().x()) ||
      !geometry::IsFinite(lead->position().y())) {
    return false;
  }
  const double heading =
      lead->position().has_theta() && geometry::IsFinite(lead->position().theta())
          ? lead->position().theta()
          : ego.loc_heading;
  geometry::Point2D center{lead->position().x(), lead->position().y()};
  const double t = std::isfinite(time_sec) ? time_sec : 0.0;
  if (t > 0.0 && lead->has_speed() && std::isfinite(lead->speed()) &&
      lead->speed() > 0.0) {
    const double dist = lead->speed() * t;
    center.x += dist * std::cos(heading);
    center.y += dist * std::sin(heading);
  }
  const double length =
      lead->has_length() && lead->length() > 1.0e-6 ? lead->length() : 0.0;
  const double width =
      lead->has_width() && lead->width() > 1.0e-6 ? lead->width() : 0.0;
  return LeadRearPathSFromPose(center, heading, length, width, ego, path,
                               margin_m, lead_rear_s);
}

// Body-overlap intercept along the ego trajectory. Prefer collision.path_s
// (same frame as lead path entry). Fallback: heading projection of xy when
// path_s is unset. No soft-TTC intercept.
inline bool PredictedCrossingCollisionS(const WorldModelObstacle& obstacle,
                                        const EgoState& ego,
                                        double* collision_s) {
  if (collision_s == nullptr) {
    return false;
  }
  constexpr double kUnsetSentinel = 1.0e8;
  const auto& collision = obstacle.collision_info;
  if (!collision.has_collision) {
    return false;
  }
  if (std::isfinite(collision.path_s) && collision.path_s >= 0.0 &&
      collision.path_s < kUnsetSentinel) {
    *collision_s = collision.path_s;
    return true;
  }
  if (std::isfinite(collision.collision_x) &&
      std::isfinite(collision.collision_y) &&
      collision.collision_x < kUnsetSentinel &&
      collision.collision_y < kUnsetSentinel) {
    *collision_s = LongitudinalSFromEgo(collision.collision_x,
                                        collision.collision_y, ego);
    return true;
  }
  return false;
}

// Corridor gate: no lead / path never meets lead → pass. With a lead, body
// intercept path_s must sit at or before the *current* lead path entry.
// Unknown intercept → fail closed.
inline bool CrossingCollisionWithinLeadRear(
    const WorldModelObstacle& obstacle, const EgoState& ego,
    const InputSnapshot& input,
    const std::vector<WorldModelTrajectoryPoint>& path, double margin_m) {
  double lead_rear_s = 0.0;
  if (!LeadRearPathS(input, ego, path, margin_m, &lead_rear_s)) {
    return true;
  }
  double collision_s = 0.0;
  if (!PredictedCrossingCollisionS(obstacle, ego, &collision_s)) {
    return false;
  }
  return collision_s <= lead_rear_s + 1.0e-6;
}

// Crossing gate: same as above but lead pose after CV prop by collision TTC.
// Non-finite / unset collision TTC → t=0 (static rear).
inline bool CrossingCollisionWithinLeadRearAtTtc(
    const WorldModelObstacle& obstacle, const EgoState& ego,
    const InputSnapshot& input,
    const std::vector<WorldModelTrajectoryPoint>& path, double margin_m) {
  constexpr double kUnsetSentinel = 1.0e8;
  double lead_rear_s = 0.0;
  const double ttc = obstacle.collision_info.ttc_sec;
  const double prop_t =
      (std::isfinite(ttc) && ttc >= 0.0 && ttc < kUnsetSentinel) ? ttc : 0.0;
  if (!LeadRearPathSAtTime(input, ego, path, prop_t, margin_m, &lead_rear_s)) {
    return true;
  }
  double collision_s = 0.0;
  if (!PredictedCrossingCollisionS(obstacle, ego, &collision_s)) {
    return false;
  }
  return collision_s <= lead_rear_s + 1.0e-6;
}

// Port of eAES IsAEBDecelSufficient to positive required ego deceleration.
// Signed eAES accel a_req maps to decel = -a_req; alarm when each applicable
// method independently satisfies decel_i >= hard_brake_decel_mps2 (AND).
struct RequiredEgoDecelDetail {
  bool valid = false;
  double distance_m = 0.0;
  double effective_dist_m = 0.0;
  double decel_dist_mps2 = 0.0;
  double decel_stop_mps2 = 0.0;
  bool stop_method_used = false;
  // Primary output mirrors eAES req_ego_decel_out (distance method).
  double primary_decel_mps2 = 0.0;
};

inline double ProjectOntoHeading(double vx, double vy, double heading) {
  return vx * std::cos(heading) + vy * std::sin(heading);
}

inline double FrontHardBrakeGapM(const WorldModelObstacle& obstacle,
                                 double ego_front_offset_m) {
  constexpr double kUnsetSentinel = 1.0e8;
  const auto& collision = obstacle.collision_info;
  if (collision.has_collision && std::isfinite(collision.path_s) &&
      collision.path_s >= 0.0 && collision.path_s < kUnsetSentinel) {
    return collision.path_s;
  }
  if (!std::isfinite(obstacle.sl_coordinate.SL_s)) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  return obstacle.sl_coordinate.SL_s - std::max(0.0, ego_front_offset_m);
}

// FCW / platoon hard-brake proximity: SL_s or collision path_s within the
// configured near-distance (same role as PassesHardBrakeProximity in FCW).
inline bool PassesHardBrakeProximity(const WorldModelObstacle& obstacle,
                                     double hard_brake_distance_m) {
  constexpr double kUnsetSentinel = 1.0e8;
  const double s = obstacle.sl_coordinate.SL_s;
  bool distance_ok =
      std::isfinite(s) && s > 0.0 && s <= hard_brake_distance_m;
  const auto& collision = obstacle.collision_info;
  if (collision.has_collision && std::isfinite(collision.path_s) &&
      collision.path_s < kUnsetSentinel) {
    distance_ok =
        distance_ok || (collision.path_s >= 0.0 &&
                        collision.path_s <= hard_brake_distance_m);
  }
  return distance_ok;
}

// Constants from eAES IsAEBDecelSufficient (not exposed in conf).
// Fills positive required-decel methods; returns whether the kinematics are
// valid (approaching with positive gap after response time).
inline bool ComputeRequiredEgoDecel(const WorldModelObstacle& obstacle,
                                    const EgoState& ego,
                                    double ego_front_offset_m,
                                    RequiredEgoDecelDetail* detail) {
  constexpr double kSafetyDistM = 1.0;
  constexpr double kSystemResponseTimeSec = 0.2;
  constexpr double kStationaryAbsSpeedMps = 0.1;

  RequiredEgoDecelDetail local;
  RequiredEgoDecelDetail* out = detail != nullptr ? detail : &local;
  *out = RequiredEgoDecelDetail{};

  if (!ego.valid) {
    return false;
  }

  const double distance = FrontHardBrakeGapM(obstacle, ego_front_offset_m);
  const double rel_vel = obstacle.vel_x_rel;
  if (!std::isfinite(distance) || distance <= 0.0 || !std::isfinite(rel_vel) ||
      rel_vel >= 0.0) {
    return false;
  }

  const double remaining_gap = distance + rel_vel * kSystemResponseTimeSec;
  if (remaining_gap <= 0.0) {
    return false;
  }
  const double effective_dist = std::max(remaining_gap - kSafetyDistM, 0.01);
  out->distance_m = distance;
  out->effective_dist_m = effective_dist;

  const double target_accel =
      ProjectOntoHeading(obstacle.ax, obstacle.ay, ego.loc_heading);
  const double target_abs_speed =
      ProjectOntoHeading(obstacle.vx, obstacle.vy, ego.loc_heading);
  if (!std::isfinite(target_accel) || !std::isfinite(target_abs_speed)) {
    return false;
  }

  out->decel_dist_mps2 =
      -target_accel + (rel_vel * rel_vel) / (2.0 * effective_dist);
  out->primary_decel_mps2 = out->decel_dist_mps2;

  if (std::fabs(target_abs_speed) < kStationaryAbsSpeedMps) {
    const double host_speed = std::max(0.0, ego.speed_mps);
    out->stop_method_used = true;
    out->decel_stop_mps2 = (host_speed * host_speed) / (2.0 * effective_dist);
  }

  out->valid = true;
  return true;
}

struct TtcAndDecelProximityParams {
  // Hit / warning TTC. IMMINENT and CRITICAL require TTC strictly below this.
  double warning_ttc_sec = 3.5;
  double hard_brake_decel_mps2 = 3.0;
  double critical_decel_mps2 = 5.0;
  double hard_brake_distance_m = 40.0;
};

template <typename ConfigT>
inline TtcAndDecelProximityParams MakeTtcAndDecelProximityParams(
    const ConfigT& config, double warning_ttc_sec) {
  TtcAndDecelProximityParams params;
  params.warning_ttc_sec = warning_ttc_sec;
  params.hard_brake_decel_mps2 = config.hard_brake_decel_mps2;
  params.critical_decel_mps2 = config.critical_decel_mps2;
  params.hard_brake_distance_m = config.hard_brake_distance_m;
  return params;
}

// WARNING on a prior hit. Upgrade only when TTC < warning_ttc_sec and the
// target is inside hard_brake_distance_m (SL_s or collision path_s).
// Then IMMINENT / CRITICAL are required deceleration:
//   req >= critical_decel → CRITICAL
//   req >= hard_brake_decel → IMMINENT
// Callers: FrontVehicleCollisionAlarmTask, FrontVruCollisionAlarmTask,
// PlatoonSafetyTask, WrongWayVehicleAlarmTask.
inline RiskSeverity GradeTtcAndDecelProximity(
    const WorldModelObstacle& obstacle, const EgoState& ego,
    double ego_front_offset_m, const TtcAndDecelProximityParams& params) {
  const double ttc = obstacle.collision_info.has_collision
                         ? obstacle.collision_info.ttc_sec
                         : obstacle.ttc_sec;
  const bool ttc_below_warning =
      std::isfinite(ttc) && ttc >= 0.0 && ttc < 1.0e8 &&
      std::isfinite(params.warning_ttc_sec) && ttc < params.warning_ttc_sec;
  if (!ttc_below_warning) {
    AINFO << "fcw grade id=" << obstacle.id << " ttc=" << ttc
          << " warning_ttc=" << params.warning_ttc_sec
          << " severity=WARNING reason=ttc_not_below_warning";
    return RiskSeverity::WARNING;
  }
  if (!PassesHardBrakeProximity(obstacle, params.hard_brake_distance_m)) {
    AINFO << "fcw grade id=" << obstacle.id << " ttc=" << ttc
          << " hard_brake_distance=" << params.hard_brake_distance_m
          << " severity=WARNING reason=beyond_hard_brake_distance";
    return RiskSeverity::WARNING;
  }

  RequiredEgoDecelDetail decel;
  if (!ComputeRequiredEgoDecel(obstacle, ego, ego_front_offset_m, &decel)) {
    AINFO << "fcw grade id=" << obstacle.id << " ttc=" << ttc
          << " warning_ttc=" << params.warning_ttc_sec
          << " severity=WARNING reason=decel_unavailable";
    return RiskSeverity::WARNING;
  }
  double req = decel.decel_dist_mps2;
  if (decel.stop_method_used) {
    req = std::max(req, decel.decel_stop_mps2);
  }
  const char* severity_name = "WARNING";
  RiskSeverity severity = RiskSeverity::WARNING;
  if (req >= params.critical_decel_mps2) {
    severity = RiskSeverity::CRITICAL;
    severity_name = "CRITICAL";
  } else if (req >= params.hard_brake_decel_mps2) {
    severity = RiskSeverity::IMMINENT;
    severity_name = "IMMINENT";
  }
  AINFO << "fcw grade id=" << obstacle.id << " ttc=" << ttc
        << " warning_ttc=" << params.warning_ttc_sec << " req_decel=" << req
        << " hard_brake_decel=" << params.hard_brake_decel_mps2
        << " critical_decel=" << params.critical_decel_mps2
        << " severity=" << severity_name;
  return severity;
}

inline bool PassesRequiredEgoDecel(const WorldModelObstacle& obstacle,
                                   const EgoState& ego,
                                   double ego_front_offset_m,
                                   double hard_brake_decel_mps2,
                                   RequiredEgoDecelDetail* detail = nullptr) {
  RequiredEgoDecelDetail local;
  RequiredEgoDecelDetail* out = detail != nullptr ? detail : &local;
  if (!std::isfinite(hard_brake_decel_mps2) || hard_brake_decel_mps2 <= 0.0) {
    return false;
  }
  if (!ComputeRequiredEgoDecel(obstacle, ego, ego_front_offset_m, out)) {
    return false;
  }
  const bool dist_ok = out->decel_dist_mps2 >= hard_brake_decel_mps2;
  const bool stop_ok =
      !out->stop_method_used || out->decel_stop_mps2 >= hard_brake_decel_mps2;
  return dist_ok && stop_ok;
}

inline const char* Yn(bool value) { return value ? "Y" : "N"; }

inline const char* SeverityName(RiskSeverity severity) {
  switch (severity) {
    case RiskSeverity::CRITICAL:
      return "CRITICAL";
    case RiskSeverity::IMMINENT:
      return "IMMINENT";
    case RiskSeverity::WARNING:
      return "WARNING";
    case RiskSeverity::NONE:
    default:
      return "NONE";
  }
}

inline const char* SideLabel(bool left, bool right) {
  if (left && right) {
    return "LR";
  }
  if (left) {
    return "L";
  }
  if (right) {
    return "R";
  }
  return "-";
}

// Readable metric for logs; non-finite → "inf".
inline std::string MetricStr(double value) {
  if (!std::isfinite(value)) {
    return "inf";
  }
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%.2f", value);
  return buf;
}

// Keep INFO for active classified alarms; demote idle funnel to DEBUG.
inline void LogClassifiedStatus(bool active, const std::string& info) {
  if (active) {
    AINFO << info;
  } else {
    ADEBUG << info;
  }
}

inline const char* ContactRegionName(CollisionContactRegion region) {
  return CollisionContactRegionToString(region);
}

inline bool InSideArea(const WorldModelObstacle& obstacle, bool left) {
  return left ? obstacle.region.ego_left_area
              : obstacle.region.ego_right_area;
}

inline bool InEgoSideArea(const WorldModelObstacle& obstacle) {
  return obstacle.region.ego_left_area || obstacle.region.ego_right_area;
}

inline bool InHighRiskSideArea(const WorldModelObstacle& obstacle, bool left) {
  return left ? obstacle.region.ego_left_high_risk_area
              : obstacle.region.ego_right_high_risk_area;
}

inline bool InCutInArea(const WorldModelObstacle& obstacle, bool left) {
  return left ? obstacle.region.left_front_cut_in_area
              : obstacle.region.right_front_cut_in_area;
}

inline bool InVruNeighborhood(const WorldModelObstacle& obstacle) {
  const auto& region = obstacle.region;
  return region.front_driving_area || region.front_blind_area ||
         region.ego_left_area || region.ego_right_area ||
         region.ego_left_high_risk_area || region.ego_right_high_risk_area ||
         region.left_crossing_area || region.right_crossing_area ||
         region.left_front_cut_in_area || region.right_front_cut_in_area;
}

inline bool IsRearContactRegion(CollisionContactRegion region) {
  return region == CollisionContactRegion::REAR ||
         region == CollisionContactRegion::REAR_LEFT ||
         region == CollisionContactRegion::REAR_RIGHT;
}

// Neighborhood, or a non-rear body hit. Rear contacts (REAR/RL/RR) do not
// substitute for neighborhood on VRU abnormal / multiple-VRU.
inline bool HasNonRearScopeCollision(const WorldModelObstacle& obstacle) {
  return obstacle.collision_info.has_collision &&
         !IsRearContactRegion(obstacle.collision_info.contact_region);
}

inline bool InVruAlarmScope(const WorldModelObstacle& obstacle) {
  return InVruNeighborhood(obstacle) || HasNonRearScopeCollision(obstacle);
}

inline std::size_t RequiredFrames(std::size_t consecutive_frames) {
  return std::max<std::size_t>(1, consecutive_frames);
}

inline bool UpdateConsecutive(bool raw_hit, std::size_t required_frames,
                              std::size_t* consecutive_hit_frames) {
  if (consecutive_hit_frames == nullptr) {
    return false;
  }
  if (raw_hit) {
    ++(*consecutive_hit_frames);
  } else {
    *consecutive_hit_frames = 0;
  }
  return *consecutive_hit_frames >= required_frames;
}

inline RiskDirection DirectionFromSides(bool left, bool right) {
  if (left && !right) {
    return RiskDirection::LEFT;
  }
  if (right && !left) {
    return RiskDirection::RIGHT;
  }
  return left && right ? RiskDirection::NONE : RiskDirection::FRONT;
}

inline RiskDirection DirectionFromRegion(const WorldModelObstacle& obstacle) {
  const auto& region = obstacle.region;
  const bool left = region.ego_left_high_risk_area || region.ego_left_area ||
                    region.left_crossing_area || region.left_front_cut_in_area;
  const bool right = region.ego_right_high_risk_area ||
                     region.ego_right_area || region.right_crossing_area ||
                     region.right_front_cut_in_area;
  if (left || right) {
    return DirectionFromSides(left, right);
  }
  if (region.ego_rear_area) {
    return RiskDirection::REAR;
  }
  return RiskDirection::FRONT;
}

inline const WorldModelObstacle* FindProcessedObstacle(
    const std::vector<WorldModelObstacle>& processed, uint32_t id) {
  for (const auto& obstacle : processed) {
    if (obstacle.id == id) {
      return &obstacle;
    }
  }
  return nullptr;
}

inline bool HasMeaningfulTtc(double ttc_sec) {
  return std::isfinite(ttc_sec) && ttc_sec >= 0.0 && ttc_sec < 1.0e8;
}

// Time for a closing gap to reach 0 under constant relative accel.
// s(t) = gap - v t - 0.5 a t^2. closing_speed > 0 shrinks the gap.
// Non-finite accel falls back to constant-velocity gap / v.
inline double SolveClosingTtcSec(double gap_m, double closing_speed_mps,
                                 double closing_accel_mps2) {
  constexpr double kEps = 1.0e-6;
  constexpr double kAccelEps = 1.0e-3;
  if (!(gap_m > kEps) || !(closing_speed_mps > kEps) ||
      !std::isfinite(gap_m) || !std::isfinite(closing_speed_mps)) {
    return std::numeric_limits<double>::infinity();
  }
  const double accel =
      std::isfinite(closing_accel_mps2) ? closing_accel_mps2 : 0.0;
  if (std::fabs(accel) < kAccelEps) {
    return gap_m / closing_speed_mps;
  }
  const double a = 0.5 * accel;
  const double b = closing_speed_mps;
  const double c = -gap_m;
  const double disc = b * b - 4.0 * a * c;
  if (disc < 0.0) {
    return std::numeric_limits<double>::infinity();
  }
  const double root = std::sqrt(disc);
  if (std::fabs(a) <= kEps) {
    return gap_m / closing_speed_mps;
  }
  const double t1 = (-b - root) / (2.0 * a);
  const double t2 = (-b + root) / (2.0 * a);
  double ttc = std::numeric_limits<double>::infinity();
  if (t1 > kEps) {
    ttc = t1;
  }
  if (t2 > kEps) {
    ttc = std::min(ttc, t2);
  }
  return ttc;
}

// Time to the lateral safety margin, not time to geometric touch.
// remaining = gap - margin; already inside the margin → 0; not closing → inf.
inline double LatTtcFromGap(double gap_m, double v_close,
                            double safety_margin_m) {
  constexpr double kCloseEps = 1.0e-3;
  if (!(v_close > kCloseEps) || !std::isfinite(v_close) ||
      !std::isfinite(gap_m)) {
    return std::numeric_limits<double>::infinity();
  }
  const double remaining = gap_m - std::max(0.0, safety_margin_m);
  if (remaining <= 0.0) {
    return 0.0;
  }
  return remaining / v_close;
}

// Lateral TTC ladder (squeeze / merging / cut-in). Needs min closing speed.
inline bool PassesLatTtc(double v_close, double ttc_lat,
                          double min_closing_mps, double ttc_limit_sec) {
  return v_close >= min_closing_mps && std::isfinite(ttc_lat) &&
         ttc_lat <= ttc_limit_sec;
}

inline bool PassesCollTtc(bool side_coll, double ttc_coll,
                          double ttc_limit_sec) {
  return side_coll && std::isfinite(ttc_coll) && ttc_coll <= ttc_limit_sec;
}

// Merging / cut-in severity. Lateral TTC must be inside the warning band.
// Under that prerequisite, collision TTC selects CRITICAL then IMMINENT.
// No collision, or a collision later than the imminent band, stays WARNING.
template <typename ConfigT>
inline RiskSeverity GradeMergeCutInSeverity(bool side_coll, double ttc_coll,
                                            double v_close, double ttc_lat,
                                            const ConfigT& config) {
  if (!PassesLatTtc(v_close, ttc_lat, config.min_lat_closing_mps,
                    config.warning_ttc_lat_sec)) {
    return RiskSeverity::NONE;
  }
  if (PassesCollTtc(side_coll, ttc_coll, config.critical_ttc_coll_sec)) {
    return RiskSeverity::CRITICAL;
  }
  if (PassesCollTtc(side_coll, ttc_coll, config.imminent_ttc_coll_sec)) {
    return RiskSeverity::IMMINENT;
  }
  return RiskSeverity::WARNING;
}

inline double ClassifiedTtcSec(const WorldModelObstacle* obstacle) {
  if (obstacle == nullptr) {
    return 1.0e9;
  }
  double ttc_sec = HasMeaningfulTtc(obstacle->ttc_sec) ? obstacle->ttc_sec
                                                       : 1.0e9;
  if (obstacle->collision_info.has_collision &&
      HasMeaningfulTtc(obstacle->collision_info.ttc_sec)) {
    ttc_sec = std::min(ttc_sec, obstacle->collision_info.ttc_sec);
  }
  return ttc_sec;
}

inline bool IsSideDodgeFirstHazard(RiskType type) {
  return IsSideDodgeFirstType(type);
}

inline RiskSeverity ClassifiedActionSeverity(
    RiskType type, const WorldModelObstacle* obstacle) {
  if (type == RiskType::FRONT_BLIND_ZONE) {
    return RiskSeverity::WARNING;
  }
  if (IsSideDodgeFirstType(type)) {
    return RiskSeverity::WARNING;
  }
  // Collision overlap alone does not raise IMMINENT; only TTC does.
  constexpr double kImminentTtcSec = 1.5;
  constexpr double kCriticalTtcSec = 0.8;
  const double ttc_sec = ClassifiedTtcSec(obstacle);
  if (HasMeaningfulTtc(ttc_sec) && ttc_sec <= kCriticalTtcSec) {
    return RiskSeverity::CRITICAL;
  }
  if (HasMeaningfulTtc(ttc_sec) && ttc_sec <= kImminentTtcSec) {
    return RiskSeverity::IMMINENT;
  }
  return RiskSeverity::WARNING;
}

inline std::optional<double> OptionalRequiredEgoDecel(
    const WorldModelObstacle& obstacle, const EgoState& ego,
    double ego_front_offset_m) {
  RequiredEgoDecelDetail decel;
  if (!ComputeRequiredEgoDecel(obstacle, ego, ego_front_offset_m, &decel) ||
      !decel.valid) {
    return std::nullopt;
  }
  double req = decel.decel_dist_mps2;
  if (decel.stop_method_used) {
    req = std::max(req, decel.decel_stop_mps2);
  }
  if (!std::isfinite(req) || req <= 0.0) {
    return std::nullopt;
  }
  return req;
}

inline bool IsNearRiskType(RiskType type) {
  return type == RiskType::SIDE_SQUEEZE || type == RiskType::SIDE_MERGING ||
         type == RiskType::SIDE_VRU || type == RiskType::POTENTIAL_CUT_IN;
}

inline bool AllowsImminentObstacleEvidence(
    const WorldModelObstacle* obstacle) {
  return obstacle != nullptr &&
         obstacle->is_debug_obstacle == kPrimaryDebugObstacle &&
         obstacle->fusion_state != kOccOnlyFusionState;
}

inline RiskSeverity CapObstacleEvidenceSeverity(
    RiskSeverity severity, const WorldModelObstacle* obstacle) {
  if (AllowsImminentObstacleEvidence(obstacle)) {
    return severity;
  }
  if (static_cast<int>(severity) >= static_cast<int>(RiskSeverity::IMMINENT)) {
    return RiskSeverity::WARNING;
  }
  return severity;
}

inline bool HasLedgerTypeForTarget(const RiskLedger& ledger, RiskType type,
                                   uint32_t obstacle_id) {
  const std::string target_id = std::to_string(obstacle_id);
  for (const auto& evidence : ledger.evidences()) {
    if (evidence.type == type && EvidenceTargetId(evidence) == target_id) {
      return true;
    }
  }
  return false;
}

// Rear-fast forbids the lane-change side. allow_brake=false would set
// NOT_BRAKE (禁刹); current rear-fast passes allow_brake=true.
inline void ApplyRearFastAxisForbid(RiskEvidence* evidence, bool forbid_left,
                                    bool forbid_right, bool allow_brake) {
  if (evidence == nullptr || evidence->type != RiskType::REAR_FAST_APPROACH) {
    return;
  }
  evidence->suggested_action.lateral_not_action =
      MakeLateralNotAction(forbid_left, forbid_right);
  if (!allow_brake) {
    evidence->suggested_action.lon_not_action = LonNotAction::NOT_BRAKE;
  }
}

// Near risks (squeeze / merge / side VRU / cut-in): forbid the ledgered
// side(s). Both sides → NOT_BOTH. allow_brake=false → NOT_BRAKE.
inline SuggestedAction MakeClassifiedSuggestedAction(bool forbid_left,
                                                     bool forbid_right,
                                                     bool allow_brake) {
  return MakeSuggestedAction(forbid_left, forbid_right, !allow_brake);
}

inline void AppendClassifiedEvidence(
    RiskLedger* ledger, RiskType type, const char* reason,
    RiskDirection direction, bool forbid_left, bool forbid_right,
    bool allow_brake, const WorldModelObstacle* obstacle,
    const EgoState* ego = nullptr) {
  if (ledger == nullptr) {
    return;
  }
  const SuggestedAction action =
      MakeClassifiedSuggestedAction(forbid_left, forbid_right, allow_brake);
  const RiskSeverity severity = CapObstacleEvidenceSeverity(
      ClassifiedActionSeverity(type, obstacle), obstacle);
  if (IsNearRiskType(type)) {
    ledger->AddEvidence(BuildObstacleNearEvidence(
        type, severity, reason, forbid_left, forbid_right, action, obstacle,
        1.0e9, 1.0e9, 0.0));
    return;
  }
  RiskEvidence evidence = BuildObstacleCollisionEvidence(
      type, severity, reason, direction, action, obstacle, ego);
  ApplyRearFastAxisForbid(&evidence, forbid_left, forbid_right, allow_brake);
  ledger->AddEvidence(std::move(evidence));
}

inline void AppendClassifiedEvidenceWithSeverity(
    RiskLedger* ledger, RiskType type, RiskSeverity severity,
    const char* reason, RiskDirection direction, bool forbid_left,
    bool forbid_right, bool allow_brake, const WorldModelObstacle* obstacle,
    std::optional<double> target_deceleration_mps2 = std::nullopt,
    double gap_m = 1.0e9, double ttc_lat_sec = 1.0e9,
    double v_close_mps = 0.0, const EgoState* ego = nullptr) {
  if (ledger == nullptr) {
    return;
  }
  SuggestedAction action =
      MakeClassifiedSuggestedAction(forbid_left, forbid_right, allow_brake);
  action.target_deceleration_mps2 = target_deceleration_mps2;
  const RiskSeverity stored =
      CapObstacleEvidenceSeverity(severity, obstacle);
  if (IsNearRiskType(type)) {
    ledger->AddEvidence(BuildObstacleNearEvidence(
        type, stored, reason, forbid_left, forbid_right, action, obstacle,
        gap_m, ttc_lat_sec, v_close_mps));
    return;
  }
  RiskEvidence evidence = BuildObstacleCollisionEvidence(
      type, stored, reason, direction, action, obstacle, ego);
  ApplyRearFastAxisForbid(&evidence, forbid_left, forbid_right, allow_brake);
  ledger->AddEvidence(std::move(evidence));
}

inline void StampForwardCollisionGrade(
    ObstacleCollisionDetails* details, const WorldModelObstacle& obstacle,
    const EgoState& ego, double ego_front_offset_m,
    const TtcAndDecelProximityParams& params) {
  if (details == nullptr) {
    return;
  }
  (void)params;
  RequiredEgoDecelDetail decel;
  if (!ComputeRequiredEgoDecel(obstacle, ego, ego_front_offset_m, &decel)) {
    return;
  }
  double req = decel.decel_dist_mps2;
  if (decel.stop_method_used) {
    req = std::max(req, decel.decel_stop_mps2);
  }
  if (std::isfinite(req)) {
    details->req_decel_mps2 = req;
  }
}

inline void AppendClassifiedEvidenceWithSeverity(
    RiskLedger* ledger, RiskType type, RiskSeverity severity,
    const char* reason, RiskDirection direction, bool forbid_left,
    bool forbid_right, bool allow_brake, const WorldModelObstacle* obstacle,
    const EgoState* ego,
    std::optional<double> target_deceleration_mps2 = std::nullopt,
    double ego_front_offset_m = 0.0,
    const TtcAndDecelProximityParams* grade_params = nullptr) {
  if (ledger == nullptr) {
    return;
  }
  SuggestedAction action =
      MakeClassifiedSuggestedAction(forbid_left, forbid_right, allow_brake);
  action.target_deceleration_mps2 = target_deceleration_mps2;
  const RiskSeverity stored =
      CapObstacleEvidenceSeverity(severity, obstacle);
  if (IsNearRiskType(type)) {
    ledger->AddEvidence(BuildObstacleNearEvidence(
        type, stored, reason, forbid_left, forbid_right, action, obstacle,
        1.0e9, 1.0e9, 0.0));
    return;
  }
  RiskEvidence evidence = BuildObstacleCollisionEvidence(
      type, stored, reason, direction, action, obstacle, ego);
  if (grade_params != nullptr && obstacle != nullptr && ego != nullptr) {
    if (auto* collision =
            std::get_if<ObstacleCollisionDetails>(&evidence.details)) {
      StampForwardCollisionGrade(collision, *obstacle, *ego,
                                 ego_front_offset_m, *grade_params);
    }
  }
  ApplyRearFastAxisForbid(&evidence, forbid_left, forbid_right, allow_brake);
  ledger->AddEvidence(std::move(evidence));
}

}  // namespace classified_alarm
}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_RISK_COLLISION_CLASSIFIED_ALARM_UTILS_H_
