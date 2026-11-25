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
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "common/config/safety_guardian_config.h"
#include "common/ego/ego_predicted_trajectory.h"
#include "common/geometry/collision_buffer.h"
#include "common/geometry/collision_query_engine.h"
#include "common/geometry/collision_rear_filter.h"
#include "common/geometry/geometry2d.h"
#include "common/geometry/prediction_obstacle_path_collision.h"
#include "common/input/input_snapshot.h"
#include "common/logger.h"
#include "common/risk/lon_brake_decel.h"
#include "common/risk/rear_collision_gate.h"
#include "common/risk/risk_evidence.h"
#include "common/risk/risk_evidence_builder.h"
#include "common/risk/risk_ledger.h"
#include "common/safety_codriver/alarm_output.h"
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
// Observer emergency upgrade: targets farther than this behind the active
// rear bumper stay WARNING-only (same band as the former CapLateral).
constexpr double kObserverUpgradeMaxBehindRearM = 10.0;

// True when rear contact or center is >10 m behind the active rear bumper.
inline bool BlocksObserverEmergencyUpgrade(
    const WorldModelObstacle& obstacle, const EgoGeometryConfig& geometry,
    bool trailer_jointed) {
  if (rear_collision::IsRearCollision(obstacle)) {
    return true;
  }
  const double rear_x = collision_rear_filter::ActiveRearLongitudinalX(
      trailer_jointed, geometry.trailer, geometry.ego_rear_offset_m);
  return !std::isfinite(obstacle.x) ||
         obstacle.x < rear_x - kObserverUpgradeMaxBehindRearM;
}

// Resolve prediction / lead target for observer upgrade gates. Processed
// obstacles take precedence. Returns nullptr when not resolvable (do not block).
inline const WorldModelObstacle* FindObstacleForObserverEvidence(
    const WorldModel& world, const RiskEvidence& evidence) {
  if (!IsObstacleRiskType(evidence.type) ||
      evidence.type == RiskType::OCC_BODY_COLLISION) {
    return nullptr;
  }
  uint32_t id = 0;
  std::string target_id;
  if (const auto* collision =
          std::get_if<ObstacleCollisionDetails>(&evidence.details)) {
    id = collision->obstacle_id;
    target_id = collision->target_id;
  } else if (const auto* near =
                 std::get_if<ObstacleNearDetails>(&evidence.details)) {
    id = near->obstacle_id;
    target_id = near->target_id;
  } else {
    return nullptr;
  }
  for (const auto* obstacles : {&world.QueryProcessedPredictionObstacles(),
                                &world.QueryPredictionObstacles()}) {
    for (const auto& obstacle : *obstacles) {
      if (obstacle.id == id ||
          (obstacle.is_platoon_lead && !target_id.empty() &&
           obstacle.platoon_target_id == target_id)) {
        return &obstacle;
      }
    }
  }
  return nullptr;
}

inline bool EvidenceBlocksObserverEmergencyUpgrade(
    const WorldModel& world, const RiskEvidence& evidence,
    const EgoGeometryConfig& geometry, bool trailer_jointed) {
  const WorldModelObstacle* obstacle =
      FindObstacleForObserverEvidence(world, evidence);
  if (obstacle == nullptr) {
    return false;
  }
  return BlocksObserverEmergencyUpgrade(*obstacle, geometry, trailer_jointed);
}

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

// Bicycle / motorcycle / tricycle. Pedestrians and carts stay out.
inline bool IsCyclist(const WorldModelObstacle& obstacle) {
  using SubType = WorldModelObstacle::ObstacleSubType;
  if (IsVehicleSubType(obstacle.sub_type) || !FitsVruSize(obstacle)) {
    return false;
  }
  if (obstacle.sub_type == SubType::ST_MOTORCYCLE ||
      obstacle.sub_type == SubType::ST_TRICYCLE) {
    return true;
  }
  return obstacle.type == WorldModelObstacle::ObstacleType::BICYCLE;
}

inline double ObstacleSpeedMps(const WorldModelObstacle& obstacle) {
  return std::hypot(obstacle.vx, obstacle.vy);
}

inline bool AllowsWrongWayUpgrade(
    const WorldModelObstacle* /*obstacle*/,
    const WrongWayVehicleAlarmConfig& config) {
  return config.upgrade_enabled;
}

// Tractor rear-axle pose sampled from the ego predicted time trajectory.
struct EgoPredictedPoseSample {
  double x = 0.0;
  double y = 0.0;
  double theta = 0.0;
};

inline bool SampleEgoPredictedPoseAtTime(
    const EgoPredictedTrajectory& trajectory, double time_sec,
    EgoPredictedPoseSample* pose) {
  if (pose == nullptr || !trajectory.HasTimeTrajectory() ||
      !std::isfinite(time_sec) || time_sec < 0.0) {
    return false;
  }
  const auto& samples = trajectory.trajectory_samples;
  if (time_sec <= samples.front().relative_time) {
    pose->x = samples.front().x;
    pose->y = samples.front().y;
    pose->theta = samples.front().theta;
    return std::isfinite(pose->x) && std::isfinite(pose->y) &&
           std::isfinite(pose->theta);
  }
  if (time_sec >= samples.back().relative_time) {
    pose->x = samples.back().x;
    pose->y = samples.back().y;
    pose->theta = samples.back().theta;
    return std::isfinite(pose->x) && std::isfinite(pose->y) &&
           std::isfinite(pose->theta);
  }
  for (std::size_t i = 1; i < samples.size(); ++i) {
    if (time_sec > samples[i].relative_time) {
      continue;
    }
    const auto& a = samples[i - 1];
    const auto& b = samples[i];
    const double dt = b.relative_time - a.relative_time;
    const double alpha =
        dt > geometry::kEpsilon ? (time_sec - a.relative_time) / dt : 0.0;
    pose->x = a.x + alpha * (b.x - a.x);
    pose->y = a.y + alpha * (b.y - a.y);
    pose->theta = a.theta + alpha * (b.theta - a.theta);
    return std::isfinite(pose->x) && std::isfinite(pose->y) &&
           std::isfinite(pose->theta);
  }
  return false;
}

// Same lateral-box formula as FillFutureLateralOverlapInfo, but for an
// explicit ego pose and the obstacle's current box.
inline bool LateralOverlapAtEgoPoseM(const WorldModelObstacle& obstacle,
                                     const EgoPredictedPoseSample& ego_pose,
                                     double ego_half_width_m,
                                     double* overlap_m) {
  if (overlap_m == nullptr || !std::isfinite(ego_pose.x) ||
      !std::isfinite(ego_pose.y) || !std::isfinite(ego_pose.theta) ||
      !std::isfinite(obstacle.x) || !std::isfinite(obstacle.y) ||
      !std::isfinite(obstacle.heading) || !std::isfinite(obstacle.length) ||
      !std::isfinite(obstacle.width) || obstacle.length <= 0.0 ||
      obstacle.width <= 0.0 || !std::isfinite(ego_half_width_m) ||
      ego_half_width_m <= 0.0) {
    return false;
  }
  const double dx = obstacle.x - ego_pose.x;
  const double dy = obstacle.y - ego_pose.y;
  const double center_y =
      -dx * std::sin(ego_pose.theta) + dy * std::cos(ego_pose.theta);
  const double heading = obstacle.heading - ego_pose.theta;
  const double half_y =
      0.5 * (std::abs(obstacle.length * std::sin(heading)) +
             std::abs(obstacle.width * std::cos(heading)));
  const double overlap = std::min(ego_half_width_m, center_y + half_y) -
                         std::max(-ego_half_width_m, center_y - half_y);
  if (!std::isfinite(overlap)) {
    return false;
  }
  *overlap_m = std::max(0.0, overlap);
  return true;
}

// Current collision coverage: ego predicted pose @ collision TTC × obstacle
// current box, divided by ego width. Fails when traj/ttc/geometry invalid.
inline bool ComputeWrongWayCurrentCoverageRatio(
    const WorldModelObstacle& obstacle,
    const EgoPredictedTrajectory& ego_trajectory, double ego_half_width_m,
    double* overlap_m, double* overlap_ratio) {
  if (overlap_m != nullptr) {
    *overlap_m = std::numeric_limits<double>::quiet_NaN();
  }
  if (overlap_ratio != nullptr) {
    *overlap_ratio = std::numeric_limits<double>::quiet_NaN();
  }
  const auto& collision = obstacle.collision_info;
  if (!collision.has_collision || !std::isfinite(collision.ttc_sec) ||
      collision.ttc_sec < 0.0) {
    return false;
  }
  EgoPredictedPoseSample ego_pose;
  if (!SampleEgoPredictedPoseAtTime(ego_trajectory, collision.ttc_sec,
                                    &ego_pose)) {
    return false;
  }
  double local_overlap = 0.0;
  if (!LateralOverlapAtEgoPoseM(obstacle, ego_pose, ego_half_width_m,
                                &local_overlap)) {
    return false;
  }
  const double ego_width_m = 2.0 * ego_half_width_m;
  if (!(std::isfinite(ego_width_m) && ego_width_m > 0.0)) {
    return false;
  }
  const double ratio = local_overlap / ego_width_m;
  if (overlap_m != nullptr) {
    *overlap_m = local_overlap;
  }
  if (overlap_ratio != nullptr) {
    *overlap_ratio = ratio;
  }
  return std::isfinite(ratio);
}

// Wrong-way IMM coverage: current-path overlap / ego_width.
// <=0 min_ratio disables this gate. Invalid coverage fails the gate.
inline bool PassesWrongWayImminentOverlap(
    const WorldModelObstacle& obstacle,
    const EgoPredictedTrajectory& ego_trajectory, double ego_half_width_m,
    double min_overlap_ratio) {
  if (!(std::isfinite(min_overlap_ratio) && min_overlap_ratio > 0.0)) {
    return true;
  }
  double ratio = 0.0;
  if (!ComputeWrongWayCurrentCoverageRatio(obstacle, ego_trajectory,
                                           ego_half_width_m, nullptr, &ratio)) {
    return false;
  }
  return ratio >= min_overlap_ratio;
}

inline bool AllowsWrongWayImminent(
    const WorldModelObstacle& obstacle,
    const EgoPredictedTrajectory& ego_trajectory, double ego_half_width_m,
    const WrongWayVehicleAlarmConfig& config) {
  if (!AllowsWrongWayUpgrade(&obstacle, config)) {
    return false;
  }
  // IMM requires the front driving corridor; FRONT/FL/FR alone stays WARNING.
  if (!obstacle.region.front_driving_area) {
    return false;
  }
  return PassesWrongWayImminentOverlap(obstacle, ego_trajectory,
                                       ego_half_width_m,
                                       config.min_imminent_overlap_ratio);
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

// Body orientation can lag the selected motion direction near the oncoming
// threshold. Use either cue to route moving vehicles consistently between FCW
// and WrongWay. Stationary vehicles remain FCW obstacles regardless of heading.
inline bool IsOncomingVehicle(const WorldModelObstacle& obstacle,
                              const EgoState& ego,
                              const WrongWayVehicleAlarmConfig& config) {
  const double speed = ObstacleSpeedMps(obstacle);
  if (!IsVehicle(obstacle) || !ego.valid || !std::isfinite(ego.loc_heading) ||
      !std::isfinite(speed) || speed <= geometry::kEpsilon ||
      speed < config.min_speed_mps) {
    return false;
  }
  if (IsOppositeDirection(obstacle, ego, config.min_heading_diff_deg)) {
    return true;
  }
  const double motion_diff = std::fabs(geometry::NormalizeAngle(
      std::atan2(obstacle.vy, obstacle.vx) - ego.loc_heading));
  return motion_diff / kDegToRad >= config.min_heading_diff_deg;
}

inline double LateralClosingTowardEgo(bool left_side, double vel_y_rel) {
  return left_side ? -vel_y_rel : vel_y_rel;
}

inline double LateralDepartingFromEgo(bool left_side, double vel_y_rel) {
  return -LateralClosingTowardEgo(left_side, vel_y_rel);
}

inline double FiniteOrInf(double value) {
  return std::isfinite(value) ? value : std::numeric_limits<double>::infinity();
}

// Side-body contact regions shared by side squeeze and side VRU.
// Side-body IMM / side-collision faces: L/R/FL/FR only (no REAR_LEFT/RIGHT).
inline bool IsLeftSideContact(CollisionContactRegion region) {
  return region == CollisionContactRegion::LEFT ||
         region == CollisionContactRegion::FRONT_LEFT;
}

inline bool IsRightSideContact(CollisionContactRegion region) {
  return region == CollisionContactRegion::RIGHT ||
         region == CollisionContactRegion::FRONT_RIGHT;
}

inline bool HasLeftBodyCollision(const WorldModelObstacle& obstacle) {
  return obstacle.collision_info.has_collision &&
         IsLeftSideContact(obstacle.collision_info.contact_region);
}

inline bool HasRightBodyCollision(const WorldModelObstacle& obstacle) {
  return obstacle.collision_info.has_collision &&
         IsRightSideContact(obstacle.collision_info.contact_region);
}

inline bool HasSideBodyCollision(const WorldModelObstacle& obstacle) {
  return HasLeftBodyCollision(obstacle) || HasRightBodyCollision(obstacle);
}

// Squeeze lateral TTC rate. Both frames are left-positive, so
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

// Gap-closing TTC path (gap > occupancy band): body AND velocity must both
// point inward by at least the threshold (same inward sign). Occupancy skips
// this.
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

// Required braking uses current target geometry and needs no future contact.
// Compare its current near face with the current lead rear in the same path-s.
inline bool CurrentForwardTargetWithinLeadRear(
    const WorldModelObstacle& obstacle, const EgoState& ego,
    const InputSnapshot& input,
    const std::vector<WorldModelTrajectoryPoint>& path, double margin_m) {
  double lead_rear_s = 0.0;
  if (!LeadRearPathS(input, ego, path, margin_m, &lead_rear_s)) {
    return true;
  }
  const double target_rear_s = FrontObstacleNearSM(obstacle);
  return std::isfinite(target_rear_s) && target_rear_s < 1.0e8 &&
         target_rear_s <= lead_rear_s + 1.0e-6;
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

inline bool HasEvaluatedFrontCollision(const WorldModelObstacle& obstacle) {
  const auto& collision = obstacle.collision_info;
  const auto contact = collision.contact_region;
  return collision.evaluated && collision.has_collision &&
         std::isfinite(collision.ttc_sec) && collision.ttc_sec >= 0.0 &&
         collision.ttc_sec < 1.0e8 &&
         (contact == CollisionContactRegion::FRONT ||
          contact == CollisionContactRegion::FRONT_LEFT ||
          contact == CollisionContactRegion::FRONT_RIGHT);
}

// Current Frenet lateral body overlap, inflated by the same buffers as the
// collision query: ego collision buffer plus the type-specific prediction
// obstacle buffer (null obstacle config adds none).
inline bool HasCurrentLateralOverlap(
    const WorldModelObstacle& obstacle, double ego_half_width_m,
    double ego_buffer_m,
    const PredictionObstacleCollisionConfig* obstacle_collision) {
  const double l = obstacle.sl_coordinate.SL_l;
  const double heading = obstacle.heading - obstacle.sl_coordinate.path_heading;
  if (!std::isfinite(l) || !std::isfinite(heading) ||
      !std::isfinite(obstacle.length) || !std::isfinite(obstacle.width) ||
      !std::isfinite(ego_half_width_m) || ego_half_width_m <= 0.0) {
    return false;
  }
  const double half =
      ObstacleLateralHalfExtent(heading, obstacle.length, obstacle.width);
  const double obstacle_buffer =
      obstacle_collision != nullptr
          ? CollisionBufferOrZero(
                PredictionObstacleBufferM(*obstacle_collision, obstacle))
          : 0.0;
  return std::fabs(l) <= ego_half_width_m + half +
                             CollisionBufferOrZero(ego_buffer_m) +
                             obstacle_buffer;
}

// Bumper gap already inside d_s at the current ego speed. gap < 0 (overlap /
// unset SL_s=0) is excluded so default-zero Frenet does not false-trigger.
// A finite absolute_gap_limit_m replaces d_s × ratio; it is not a min() with
// the table. The default infinity keeps the table comparison.
inline bool BumperGapInsideSafetyDist(
    const WorldModelObstacle& obstacle, const EgoState& ego,
    double ego_front_offset_m, const std::vector<double>* safety_dist_speed_kph,
    const std::vector<double>* safety_dist_m, double ego_half_width_m,
    double ego_buffer_m,
    const PredictionObstacleCollisionConfig* obstacle_collision,
    double safety_distance_ratio = 1.0,
    double absolute_gap_limit_m = std::numeric_limits<double>::infinity()) {
  if (!ego.valid) {
    return false;
  }
  const double gap = FrontHardBrakeGapM(obstacle, ego_front_offset_m);
  if (!std::isfinite(gap) || gap < 0.0 || gap >= kLonBrakeUnsetGapSentinel) {
    return false;
  }
  if (!HasCurrentLateralOverlap(obstacle, ego_half_width_m, ego_buffer_m,
                                obstacle_collision) &&
      !HasEvaluatedFrontCollision(obstacle)) {
    return false;
  }
  if (std::isfinite(absolute_gap_limit_m)) {
    return absolute_gap_limit_m >= 0.0 && gap < absolute_gap_limit_m;
  }
  static const std::vector<double> kEmpty;
  const double d_s = LonBrakeSafetyDistM(
      std::max(0.0, ego.speed_mps),
      safety_dist_speed_kph != nullptr ? *safety_dist_speed_kph : kEmpty,
      safety_dist_m != nullptr ? *safety_dist_m : kEmpty,
      obstacle.is_platoon_lead);
  return std::isfinite(safety_distance_ratio) && safety_distance_ratio > 0.0 &&
         gap < d_s * safety_distance_ratio;
}

inline bool IsOncomingObstacle(const WorldModelObstacle& obstacle,
                               const EgoState& ego) {
  return IsOncomingObstacleForLonBrake(obstacle, ego);
}

inline bool ComputeGradeReqDecel(
    const WorldModelObstacle& obstacle, const EgoState& ego,
    double ego_front_offset_m, double* req_decel_mps2,
    const std::vector<double>* safety_dist_speed_kph = nullptr,
    const std::vector<double>* safety_dist_m = nullptr,
    double decel_gain = 1.0,
    double response_time_sec = kLonBrakeResponseTimeSec) {
  return ComputeForwardRequiredDecelMps2(
      obstacle, ego, ego_front_offset_m, req_decel_mps2,
      safety_dist_speed_kph, safety_dist_m, decel_gain, response_time_sec);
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

struct TtcAndDecelProximityParams {
  // Collision/soft-TTC eligibility horizon; the gap branch can hit without TTC.
  double warning_ttc_sec = 3.5;
  double hard_brake_decel_mps2 = 3.0;
  double hard_brake_distance_m = 40.0;
  // Intelligent-brake / S-DECEL d_s table. Null → RssSafeDistanceBufferM.
  const std::vector<double>* safety_dist_speed_kph = nullptr;
  const std::vector<double>* safety_dist_m = nullptr;
  double decel_gain = 1.0;
  double response_time_sec = kLonBrakeResponseTimeSec;
  // Negative threshold disables the IMMINENT TTC branch.
  double imminent_ttc_sec = 2.5;
  double imminent_safety_distance_ratio = 1.0;
  double ego_half_width_m = 1.3;
  double oncoming_imminent_ttc_sec = 2.5;
  // Current-overlap buffers, matching the collision query.
  double ego_collision_buffer_m = 0.0;
  const PredictionObstacleCollisionConfig* obstacle_collision = nullptr;
  // Without buffered current lateral overlap, the gap and required-decel
  // upgrades need collision TTC <= this. < 0 disables.
  double side_upgrade_max_ttc_sec = -1.0;
  // required_decel: false = current pose; true = predicted pose.
  bool required_decel_use_current_lateral_overlap = false;
};

inline void ConfigureForwardGrade(const SafetyGuardianConfig& config,
                                  TtcAndDecelProximityParams* params) {
  params->ego_half_width_m = config.ego_geometry.ego_half_width_m;
  params->imminent_safety_distance_ratio =
      config.risk.imminent_safety_distance_ratio;
  params->oncoming_imminent_ttc_sec = config.risk.oncoming_imminent_ttc_sec;
  params->ego_collision_buffer_m = config.ego_geometry.collision_buffer_m;
  params->obstacle_collision = &config.prediction_obstacle_collision;
}

// Use only for severity grading, not warning eligibility: targets needing
// 3..4 m/s^2 must still be observed/confirmed under the original entry rules.
inline TtcAndDecelProximityParams WithPastLeadDecelThreshold(
    const TtcAndDecelProximityParams& params,
    const WorldModelObstacle& obstacle, const EgoState& ego,
    const InputSnapshot& input,
    const std::vector<WorldModelTrajectoryPoint>& path,
    const EgoRegionMapConfig& config) {
  auto adjusted = params;
  if (config.front_driving_clamp_to_lead || obstacle.is_platoon_lead ||
      !std::isfinite(config.front_driving_past_lead_decel_mps2) ||
      config.front_driving_past_lead_decel_mps2 <=
          params.hard_brake_decel_mps2) {
    return adjusted;
  }
  double lead_rear_s = 0.0;
  const double near_s = FrontObstacleNearSM(obstacle);
  if (std::isfinite(near_s) && near_s < 1.0e8 &&
      LeadRearPathS(input, ego, path, config.front_driving_lead_bound_margin_m,
                    &lead_rear_s) &&
      std::isfinite(lead_rear_s) && lead_rear_s < 1.0e8 &&
      near_s > lead_rear_s + 1.0e-6) {
    adjusted.hard_brake_decel_mps2 = config.front_driving_past_lead_decel_mps2;
  }
  return adjusted;
}

// Body-collision TTC trusted for severity upgrades: the main (PREDICTED) ego
// trajectory hit at any TTC, the ego yaw-rate trajectory hit only within
// collision.yaw_rate_upgrade_horizon_sec. collision_info filled outside the
// dual-trajectory evaluator (no per-trajectory TTC) keeps ttc_sec.
inline double CollisionUpgradeTtcSec(const WorldModelObstacle& obstacle,
                                     const TtcAndDecelProximityParams& params) {
  constexpr double kUnset = 1.0e8;
  const auto& collision = obstacle.collision_info;
  if (!collision.has_collision) return collision.ttc_sec;
  if (!(collision.predicted_ttc_sec < kUnset) &&
      !(collision.yaw_rate_ttc_sec < kUnset)) {
    return collision.ttc_sec;
  }
  const double yaw_limit = params.obstacle_collision != nullptr
      ? params.obstacle_collision->yaw_rate_upgrade_horizon_sec
      : std::numeric_limits<double>::infinity();
  double ttc = collision.predicted_ttc_sec;
  if (collision.yaw_rate_ttc_sec <= yaw_limit) {
    ttc = std::min(ttc, collision.yaw_rate_ttc_sec);
  }
  return ttc;
}

inline bool HasCurrentLateralOverlap(const WorldModelObstacle& obstacle,
                                     const TtcAndDecelProximityParams& params) {
  return HasCurrentLateralOverlap(obstacle, params.ego_half_width_m,
                                  params.ego_collision_buffer_m,
                                  params.obstacle_collision);
}

inline bool HasPredictedLateralOverlap(const WorldModelObstacle& obstacle) {
  const auto& collision = obstacle.collision_info;
  return collision.has_collision && collision.future_overlap_valid &&
         std::isfinite(collision.future_lateral_overlap_m) &&
         collision.future_lateral_overlap_m > geometry::kEpsilon;
}

inline bool HasRequiredDecelLateralOverlap(
    const WorldModelObstacle& obstacle,
    const TtcAndDecelProximityParams& params) {
  if (params.required_decel_use_current_lateral_overlap) {
    return HasPredictedLateralOverlap(obstacle);
  }
  return HasCurrentLateralOverlap(obstacle, params);
}

inline bool BumperGapInsideSafetyDist(
    const WorldModelObstacle& obstacle, const EgoState& ego,
    double ego_front_offset_m, const TtcAndDecelProximityParams& params,
    double safety_distance_ratio,
    double absolute_gap_limit_m = std::numeric_limits<double>::infinity()) {
  return BumperGapInsideSafetyDist(
      obstacle, ego, ego_front_offset_m, params.safety_dist_speed_kph,
      params.safety_dist_m, params.ego_half_width_m,
      params.ego_collision_buffer_m, params.obstacle_collision,
      safety_distance_ratio, absolute_gap_limit_m);
}

// Shared by front vehicle / VRU / platoon. Config must expose
// hard_brake_decel_mps2, hard_brake_distance_m, imminent_ttc_sec.
template <typename ConfigT>
inline TtcAndDecelProximityParams MakeTtcAndDecelProximityParams(
    const ConfigT& config, double warning_ttc_sec,
    const std::vector<double>* safety_dist_speed_kph = nullptr,
    const std::vector<double>* safety_dist_m = nullptr,
    double decel_gain = 1.0,
    double response_time_sec = kLonBrakeResponseTimeSec) {
  TtcAndDecelProximityParams params;
  params.warning_ttc_sec = warning_ttc_sec;
  params.hard_brake_decel_mps2 = config.hard_brake_decel_mps2;
  params.hard_brake_distance_m = config.hard_brake_distance_m;
  params.safety_dist_speed_kph = safety_dist_speed_kph;
  params.safety_dist_m = safety_dist_m;
  params.decel_gain = decel_gain;
  params.response_time_sec = response_time_sec;
  params.imminent_ttc_sec = config.imminent_ttc_sec;
  return params;
}

// Wrong-way WARNING already requires body-overlap collision, so soft_near /
// hard_brake_distance never arms; omit that config field.
inline TtcAndDecelProximityParams MakeTtcAndDecelProximityParams(
    const WrongWayVehicleAlarmConfig& config, double warning_ttc_sec,
    const std::vector<double>* safety_dist_speed_kph = nullptr,
    const std::vector<double>* safety_dist_m = nullptr,
    double decel_gain = 1.0,
    double response_time_sec = kLonBrakeResponseTimeSec) {
  TtcAndDecelProximityParams params;
  params.warning_ttc_sec = warning_ttc_sec;
  params.hard_brake_decel_mps2 = config.hard_brake_decel_mps2;
  params.safety_dist_speed_kph = safety_dist_speed_kph;
  params.safety_dist_m = safety_dist_m;
  params.decel_gain = decel_gain;
  params.response_time_sec = response_time_sec;
  params.imminent_ttc_sec = config.imminent_ttc_sec;
  return params;
}

// A physically overlapping forward target can qualify by required braking
// alone; TTC and fixed proximity gates belong to the other entry branches.
inline bool HasIndependentForwardDecelRisk(
    const WorldModelObstacle& obstacle, const EgoState& ego,
    double ego_front_offset_m, const TtcAndDecelProximityParams& params) {
  if (!HasRequiredDecelLateralOverlap(obstacle, params)) return false;
  double req = 0.0;
  if (!ComputeGradeReqDecel(obstacle, ego, ego_front_offset_m, &req,
                            params.safety_dist_speed_kph, params.safety_dist_m,
                            params.decel_gain, params.response_time_sec)) {
    return false;
  }
  return req >= params.hard_brake_decel_mps2;
}

// Eligibility shared; gap OR required-decel OR TTC. Evaluated front collisions
// bypass the fixed distance gate; soft TTC also requires lateral overlap.
// A side target (no buffered current overlap) measures gap/required decel
// against a bumper it may never reach, so those upgrades wait for collision
// TTC <= side_upgrade_max_ttc_sec. proximity_upgrade_exempt drops the gap and
// required-decel upgrades (caller-proven opening target); TTC upgrade remains.
inline RiskSeverity GradeTtcAndDecelProximity(
    const WorldModelObstacle& obstacle, const EgoState& ego,
    double ego_front_offset_m, const TtcAndDecelProximityParams& params,
    bool proximity_upgrade_exempt = false, double* req_decel_mps2 = nullptr) {
  const bool inside_ds = BumperGapInsideSafetyDist(
      obstacle, ego, ego_front_offset_m, params,
      params.imminent_safety_distance_ratio);
  const bool lateral_overlap = HasCurrentLateralOverlap(obstacle, params);
  const bool req_lateral_overlap =
      HasRequiredDecelLateralOverlap(obstacle, params);

  const double ttc = obstacle.collision_info.has_collision
                         ? obstacle.collision_info.ttc_sec
                         : obstacle.ttc_sec;
  const bool ttc_below_warning =
      std::isfinite(ttc) && ttc >= 0.0 && ttc < 1.0e8 &&
      std::isfinite(params.warning_ttc_sec) && ttc < params.warning_ttc_sec;
  const bool collision =
      HasEvaluatedFrontCollision(obstacle) && ttc_below_warning;
  const bool soft_near =
      !obstacle.collision_info.has_collision && ttc_below_warning &&
      PassesHardBrakeProximity(obstacle, params.hard_brake_distance_m) &&
      lateral_overlap;
  double req = 0.0;
  const bool has_req = ComputeGradeReqDecel(
      obstacle, ego, ego_front_offset_m, &req, params.safety_dist_speed_kph,
      params.safety_dist_m, params.decel_gain, params.response_time_sec);
  if (req_decel_mps2 != nullptr && has_req) *req_decel_mps2 = req;
  const bool independent_decel =
      has_req && req_lateral_overlap && req >= params.hard_brake_decel_mps2;
  if (!inside_ds && !collision && !soft_near && !independent_decel) {
    return RiskSeverity::WARNING;
  }
  // Upgrades only trust collision TTCs inside the yaw-rate upgrade horizon;
  // a later yaw-rate-only hit still produced the warning above.
  const double upgrade_ttc = obstacle.collision_info.has_collision
                                 ? CollisionUpgradeTtcSec(obstacle, params)
                                 : ttc;
  const bool side_ttc_ok =
      lateral_overlap || !std::isfinite(params.side_upgrade_max_ttc_sec) ||
      params.side_upgrade_max_ttc_sec < 0.0 ||
      (std::isfinite(upgrade_ttc) && upgrade_ttc >= 0.0 &&
       upgrade_ttc <= params.side_upgrade_max_ttc_sec);
  const bool oncoming = IsOncomingObstacle(obstacle, ego);
  const double ttc_threshold =
      oncoming ? params.oncoming_imminent_ttc_sec : params.imminent_ttc_sec;
  const bool gap_hit =
      !proximity_upgrade_exempt && side_ttc_ok &&
      BumperGapInsideSafetyDist(obstacle, ego, ego_front_offset_m, params,
                                params.imminent_safety_distance_ratio);
  const bool decel_hit =
      !proximity_upgrade_exempt && (side_ttc_ok || req_lateral_overlap) &&
      has_req && req >= params.hard_brake_decel_mps2;
  const bool ttc_hit = (collision || soft_near) &&
                       std::isfinite(ttc_threshold) && ttc_threshold >= 0.0 &&
                       upgrade_ttc <= ttc_threshold;
  const RiskSeverity severity =
      (gap_hit || decel_hit || ttc_hit) ? RiskSeverity::IMMINENT
                                        : RiskSeverity::WARNING;
  AINFO << "fcw grade id=" << obstacle.id << " ttc=" << ttc
        << " upgrade_ttc=" << upgrade_ttc
        << " warning_ttc=" << params.warning_ttc_sec
        << " imminent_ttc=" << params.imminent_ttc_sec
        << " gap_inside_ds=" << (inside_ds ? "Y" : "N")
        << " lat_overlap=" << (lateral_overlap ? "Y" : "N")
        << " side_ttc_ok=" << (side_ttc_ok ? "Y" : "N")
        << " open_exempt=" << (proximity_upgrade_exempt ? "Y" : "N")
        << " req_decel=" << req
        << " has_req=" << (has_req ? "Y" : "N")
        << " hard_brake_decel=" << params.hard_brake_decel_mps2
        << " severity="
        << (severity == RiskSeverity::IMMINENT ? "IMMINENT" : "WARNING");
  return severity;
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

// Longitudinal extents along ego-x; shared by side squeeze and side VRU.
constexpr double kLonExtentEps = 1.0e-3;

inline void PointToEgoX(double world_x, double world_y, const EgoState& ego,
                        double* ego_x) {
  if (ego_x == nullptr) {
    return;
  }
  const double dx = world_x - ego.loc_x;
  const double dy = world_y - ego.loc_y;
  const double cos_h = std::cos(ego.loc_heading);
  const double sin_h = std::sin(ego.loc_heading);
  *ego_x = dx * cos_h + dy * sin_h;
}

inline void ExpandX(double x, double* min_x, double* max_x) {
  if (min_x == nullptr || max_x == nullptr || !std::isfinite(x)) {
    return;
  }
  *min_x = std::min(*min_x, x);
  *max_x = std::max(*max_x, x);
}

inline bool ExpandPolygonX(const geometry::Polygon2D& polygon, double* min_x,
                           double* max_x) {
  bool any = false;
  for (const auto& point : polygon) {
    if (!std::isfinite(point.x)) {
      continue;
    }
    ExpandX(point.x, min_x, max_x);
    any = true;
  }
  return any;
}

inline bool EgoLonExtent(const EgoRegionMap& regions,
                         const EgoGeometryConfig& ego_geometry, double* rear_x,
                         double* front_x) {
  if (rear_x == nullptr || front_x == nullptr) {
    return false;
  }
  double min_x = std::numeric_limits<double>::infinity();
  double max_x = -std::numeric_limits<double>::infinity();
  const bool has_tractor =
      ExpandPolygonX(regions.tractor_polygon, &min_x, &max_x);
  const bool has_trailer =
      ExpandPolygonX(regions.trailer_polygon, &min_x, &max_x);
  const bool any_body = has_tractor || has_trailer;
  if (any_body) {
    *rear_x = min_x;
    *front_x = max_x;
    return std::isfinite(min_x) && std::isfinite(max_x) && max_x >= min_x;
  }
  *front_x = ego_geometry.ego_front_offset_m;
  *rear_x = -ego_geometry.ego_rear_offset_m;
  return std::isfinite(*rear_x) && std::isfinite(*front_x) &&
         *front_x >= *rear_x;
}

inline bool HasBoxCorners(const WorldModelObstacle::BoxCorners& corners) {
  const double xs[4] = {corners.box_lt_x, corners.box_rt_x, corners.box_lb_x,
                        corners.box_rb_x};
  const double ys[4] = {corners.box_lt_y, corners.box_rt_y, corners.box_lb_y,
                        corners.box_rb_y};
  bool any_nonzero = false;
  double min_x = xs[0];
  double max_x = xs[0];
  for (int i = 0; i < 4; ++i) {
    if (!std::isfinite(xs[i]) || !std::isfinite(ys[i])) {
      return false;
    }
    min_x = std::min(min_x, xs[i]);
    max_x = std::max(max_x, xs[i]);
    if (std::fabs(xs[i]) > kLonExtentEps ||
        std::fabs(ys[i]) > kLonExtentEps) {
      any_nonzero = true;
    }
  }
  return any_nonzero || (max_x - min_x > kLonExtentEps);
}

inline double ObstacleLonHalfExtent(double heading_rel_rad, double length,
                                    double width) {
  const double half_l = std::max(0.0, length) * 0.5;
  const double half_w = std::max(0.0, width) * 0.5;
  return std::fabs(half_l * std::cos(heading_rel_rad)) +
         std::fabs(half_w * std::sin(heading_rel_rad));
}

inline bool ObstacleLonExtent(const WorldModelObstacle& obstacle,
                              const EgoState& ego, double* rear_x,
                              double* front_x) {
  if (rear_x == nullptr || front_x == nullptr) {
    return false;
  }
  if (HasBoxCorners(obstacle.box_corners)) {
    const WorldModelObstacle::BoxCorners& c = obstacle.box_corners;
    const double xs[4] = {c.box_lt_x, c.box_rt_x, c.box_lb_x, c.box_rb_x};
    const double ys[4] = {c.box_lt_y, c.box_rt_y, c.box_lb_y, c.box_rb_y};
    double min_x = std::numeric_limits<double>::infinity();
    double max_x = -std::numeric_limits<double>::infinity();
    for (int i = 0; i < 4; ++i) {
      double ego_x = 0.0;
      PointToEgoX(xs[i], ys[i], ego, &ego_x);
      ExpandX(ego_x, &min_x, &max_x);
    }
    if (!std::isfinite(min_x) || !std::isfinite(max_x)) {
      return false;
    }
    *rear_x = min_x;
    *front_x = max_x;
    return max_x >= min_x;
  }
  if (!std::isfinite(obstacle.x) || !std::isfinite(obstacle.y)) {
    return false;
  }
  double center_x = 0.0;
  PointToEgoX(obstacle.x, obstacle.y, ego, &center_x);
  const double heading_rel =
      ego.valid && std::isfinite(obstacle.heading) &&
              std::isfinite(ego.loc_heading)
          ? geometry::NormalizeAngle(obstacle.heading - ego.loc_heading)
          : 0.0;
  const double half = ObstacleLonHalfExtent(heading_rel, obstacle.length,
                                            obstacle.width);
  *rear_x = center_x - half;
  *front_x = center_x + half;
  return std::isfinite(*rear_x) && std::isfinite(*front_x);
}

// true when the bumper-to-bumper gap along ego-x is opening.
inline bool IsLongitudinallyDeparting(const WorldModelObstacle& obstacle,
                                      const EgoState& ego, double ego_rear_x,
                                      double ego_front_x,
                                      double min_departing_mps,
                                      double* gap_rate_out) {
  if (gap_rate_out != nullptr) {
    *gap_rate_out = 0.0;
  }
  if (!std::isfinite(obstacle.vel_x_rel) || !std::isfinite(min_departing_mps) ||
      min_departing_mps < 0.0) {
    return false;
  }
  double obs_rear = 0.0;
  double obs_front = 0.0;
  if (!ObstacleLonExtent(obstacle, ego, &obs_rear, &obs_front)) {
    return false;
  }
  double gap_rate = 0.0;
  if (obs_rear > ego_front_x + kLonExtentEps) {
    gap_rate = obstacle.vel_x_rel;
  } else if (obs_front < ego_rear_x - kLonExtentEps) {
    gap_rate = -obstacle.vel_x_rel;
  } else {
    if (gap_rate_out != nullptr) {
      *gap_rate_out = 0.0;
    }
    return false;
  }
  if (gap_rate_out != nullptr) {
    *gap_rate_out = gap_rate;
  }
  return gap_rate > min_departing_mps;
}

// Cut-out params shared by side squeeze and side VRU (sourced from
// classified_risk.side_squeeze.cutout_*).
struct CutoutParams {
  double cutout_side_coll_confirm_gap_m = 0.30;
  double cutout_min_rel_lon_speed_mps = 2.0;
  double cutout_max_obs_lat_speed_mps = 0.4;
  double cutout_exit_hold_sec = 0.4;
};

inline CutoutParams CutoutParamsFromSideSqueeze(
    const SideSqueezeAlarmConfig& config) {
  CutoutParams params;
  params.cutout_side_coll_confirm_gap_m =
      config.cutout_side_coll_confirm_gap_m;
  params.cutout_min_rel_lon_speed_mps = config.cutout_min_rel_lon_speed_mps;
  params.cutout_max_obs_lat_speed_mps = config.cutout_max_obs_lat_speed_mps;
  params.cutout_exit_hold_sec = config.cutout_exit_hold_sec;
  return params;
}

inline double CutoutObstacleAbsSpeedMps(const WorldModelObstacle& obstacle) {
  if (obstacle.is_static) {
    return 0.0;
  }
  if (std::isfinite(obstacle.history_speed_mps) &&
      obstacle.history_speed_mps >= 0.0) {
    return obstacle.history_speed_mps;
  }
  if (std::isfinite(obstacle.vx) && std::isfinite(obstacle.vy)) {
    return std::hypot(obstacle.vx, obstacle.vy);
  }
  return 0.0;
}

inline double CutoutObstacleLatSpeedAbsMps(
    const WorldModelObstacle& obstacle) {
  const double body = obstacle.is_static ? 0.0 : obstacle.vel_y_rel;
  if (std::isfinite(body)) {
    return std::fabs(body);
  }
  return std::isfinite(obstacle.vy) ? std::fabs(obstacle.vy) : 0.0;
}

// Cut-out: lon overlap + ego much faster longitudinally + target barely
// moving laterally. Obstacles fully behind the bumper fail lon overlap.
inline bool IsCutoutScenario(bool has_lon_extent, double ego_front_x,
                             double obstacle_rear_x, double obstacle_front_x,
                             double ego_speed_mps,
                             const WorldModelObstacle& obstacle,
                             const CutoutParams& params) {
  if (!has_lon_extent) {
    return false;
  }
  const bool lon_overlap =
      ego_front_x > obstacle_rear_x + kLonExtentEps &&
      obstacle_front_x > ego_front_x;
  if (!lon_overlap) {
    return false;
  }
  if (!std::isfinite(ego_speed_mps)) {
    return false;
  }
  const double rel_lon_mps =
      ego_speed_mps - CutoutObstacleAbsSpeedMps(obstacle);
  if (!(std::isfinite(rel_lon_mps) &&
        rel_lon_mps >= params.cutout_min_rel_lon_speed_mps)) {
    return false;
  }
  return CutoutObstacleLatSpeedAbsMps(obstacle) <=
         params.cutout_max_obs_lat_speed_mps;
}

// Raw cut-out plus per-ID exit hold so gap-IMM does not bounce when ContourGap
// is still in (confirm, imminent_gap] right after lon-overlap ends.
inline bool ResolveCutoutScenario(
    bool has_lon_extent, double ego_front_x, double obstacle_rear_x,
    double obstacle_front_x, double ego_speed_mps,
    const WorldModelObstacle& obstacle, const CutoutParams& params,
    double now_sec, std::unordered_map<uint32_t, double>* hold_until_sec,
    std::unordered_set<uint32_t>* hold_seen) {
  const bool raw =
      IsCutoutScenario(has_lon_extent, ego_front_x, obstacle_rear_x,
                       obstacle_front_x, ego_speed_mps, obstacle, params);
  if (hold_until_sec == nullptr) {
    return raw;
  }
  if (hold_seen != nullptr) {
    hold_seen->insert(obstacle.id);
  }
  const double hold_sec = params.cutout_exit_hold_sec;
  if (!(hold_sec > 0.0) || !std::isfinite(now_sec)) {
    hold_until_sec->erase(obstacle.id);
    return raw;
  }
  if (raw) {
    (*hold_until_sec)[obstacle.id] = now_sec + hold_sec;
    return true;
  }
  const auto it = hold_until_sec->find(obstacle.id);
  if (it != hold_until_sec->end() && now_sec <= it->second) {
    return true;
  }
  if (it != hold_until_sec->end()) {
    hold_until_sec->erase(it);
  }
  return false;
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
                    region.left_crossing_area;
  const bool right = region.ego_right_high_risk_area ||
                     region.ego_right_area || region.right_crossing_area;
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

// Lateral TTC ladder (side squeeze). Needs min closing speed.
inline bool PassesLatTtc(double v_close, double ttc_lat,
                          double min_closing_mps, double ttc_limit_sec) {
  return v_close >= min_closing_mps && std::isfinite(ttc_lat) &&
         ttc_lat <= ttc_limit_sec;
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

inline bool AllowsImminentObstacleEvidence(
    const WorldModelObstacle* obstacle,
    bool allow_non_primary_imminent_control = false) {
  if (obstacle == nullptr) {
    return false;
  }
  if (allow_non_primary_imminent_control || obstacle->is_platoon_lead) {
    return true;
  }
  return obstacle->is_debug_obstacle == kPrimaryDebugObstacle &&
         obstacle->fusion_state != kOccOnlyFusionState;
}

// Cap ≥IMMINENT to WARNING unless primary (or switch / platoon lead).
// Does not demote on rear_collision.
inline RiskSeverity CapObstacleEvidenceSeverity(
    RiskSeverity severity, const WorldModelObstacle* obstacle,
    bool allow_non_primary_imminent_control = false) {
  if (AllowsImminentObstacleEvidence(obstacle,
                                     allow_non_primary_imminent_control)) {
    return severity;
  }
  if (static_cast<int>(severity) >= static_cast<int>(RiskSeverity::IMMINENT)) {
    return RiskSeverity::WARNING;
  }
  return severity;
}

inline constexpr const char* kCapReasonNonPrimary = "non_primary";
inline constexpr const char* kCapReasonTrackingTimes = "tracking_times";

// Optional Collision details stamped by Append after Build.
struct ObstacleCollisionExtraFields {
  const char* gate = nullptr;
  const char* contact = nullptr;
  double gap_m = 1.0e9;
  bool has_opening_exempt = false;
  bool opening_exempt = false;
};

inline void ApplyObstacleCollisionExtraFields(
    const ObstacleCollisionExtraFields& extra,
    ObstacleCollisionDetails* details) {
  if (details == nullptr) {
    return;
  }
  if (extra.gate != nullptr && extra.gate[0] != '\0') {
    details->gate = extra.gate;
  }
  if (extra.contact != nullptr && extra.contact[0] != '\0') {
    details->contact = extra.contact;
  }
  if (std::isfinite(extra.gap_m) && extra.gap_m < 1.0e8) {
    details->gap_m = extra.gap_m;
  }
  if (extra.has_opening_exempt) {
    details->has_opening_exempt = true;
    details->opening_exempt = extra.opening_exempt;
  }
}

inline ObstacleCollisionExtraFields MakeCollisionExtra(
    const char* gate, const WorldModelObstacle* obstacle, double gap_m,
    bool has_opening_exempt = false, bool opening_exempt = false) {
  ObstacleCollisionExtraFields extra;
  extra.gate = gate;
  extra.gap_m = gap_m;
  if (obstacle != nullptr && obstacle->collision_info.has_collision) {
    extra.contact =
        ContactRegionName(obstacle->collision_info.contact_region);
  }
  extra.has_opening_exempt = has_opening_exempt;
  extra.opening_exempt = opening_exempt;
  return extra;
}

// Stamp CapObstacle / CapShortTracked demotion onto Near or Collision details.
inline void StampEvidenceSeverityCap(RiskEvidence* evidence, bool capped,
                                     const char* reason) {
  if (evidence == nullptr || !capped) {
    return;
  }
  const std::string reason_str = reason == nullptr ? "" : reason;
  if (auto* near = std::get_if<ObstacleNearDetails>(&evidence->details)) {
    near->capped = true;
    near->cap_reason = reason_str;
    return;
  }
  if (auto* collision =
          std::get_if<ObstacleCollisionDetails>(&evidence->details)) {
    collision->capped = true;
    collision->cap_reason = reason_str;
  }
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
  const double ttc_sec = ClassifiedTtcSec(obstacle);
  if (HasMeaningfulTtc(ttc_sec) && ttc_sec <= kImminentTtcSec) {
    return RiskSeverity::IMMINENT;
  }
  return RiskSeverity::WARNING;
}

inline std::optional<double> OptionalRequiredEgoDecel(
    const WorldModelObstacle& obstacle, const EgoState& ego,
    double ego_front_offset_m,
    const TtcAndDecelProximityParams* grade_params = nullptr) {
  double req = 0.0;
  if (!ComputeGradeReqDecel(
          obstacle, ego, ego_front_offset_m, &req,
          grade_params != nullptr ? grade_params->safety_dist_speed_kph
                                  : nullptr,
          grade_params != nullptr ? grade_params->safety_dist_m : nullptr,
          grade_params != nullptr ? grade_params->decel_gain : 1.0,
          grade_params != nullptr ? grade_params->response_time_sec
                                  : kLonBrakeResponseTimeSec)) {
    return std::nullopt;
  }
  return req;
}

inline bool IsNearRiskType(RiskType type) {
  return type == RiskType::SIDE_SQUEEZE || type == RiskType::SIDE_VRU;
}

inline bool BetterCollisionCandidate(RiskSeverity severity,
                                     const WorldModelObstacle& obstacle,
                                     RiskSeverity best_severity,
                                     const WorldModelObstacle* best) {
  if (best == nullptr || severity != best_severity) {
    return best == nullptr ||
           static_cast<int>(severity) > static_cast<int>(best_severity);
  }
  const double ttc = ClassifiedTtcSec(&obstacle);
  const double best_ttc = ClassifiedTtcSec(best);
  return ttc < best_ttc || (ttc == best_ttc && obstacle.id < best->id);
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

inline bool HasEqualOrHigherLedgerTypeForTarget(const RiskLedger& ledger,
                                                RiskType type,
                                                uint32_t obstacle_id,
                                                RiskSeverity severity) {
  const std::string target_id = std::to_string(obstacle_id);
  for (const auto& evidence : ledger.evidences()) {
    if (evidence.type == type && EvidenceTargetId(evidence) == target_id &&
        static_cast<int>(evidence.severity) >= static_cast<int>(severity)) {
      return true;
    }
  }
  return false;
}

inline bool HasSharedTargetId(const std::unordered_set<std::string>& a,
                              const std::unordered_set<std::string>& b) {
  for (const auto& id : a) {
    if (b.find(id) != b.end()) {
      return true;
    }
  }
  return false;
}

// Same-ID classified HMI priority (ledger unchanged):
// REAR_FAST_APPROACH > SIDE_SQUEEZE > FRONT_VEHICLE/FRONT_VRU.
// Class lamps cleared by priority. Side direction lamps stay as written by
// tasks. When front_veh / front_vru class lamps are suppressed by a higher
// same-id priority, also clear front_warn unless another front class lamp
// remains.
inline void SuppressSameIdClassifiedHmiAlarms(AlarmOutput* alarms,
                                              const RiskLedger& ledger) {
  if (alarms == nullptr) {
    return;
  }
  std::unordered_set<std::string> rear_ids;
  std::unordered_set<std::string> squeeze_ids;
  std::unordered_set<std::string> front_veh_ids;
  std::unordered_set<std::string> front_vru_ids;
  for (const auto& evidence : ledger.evidences()) {
    const std::string target_id = EvidenceTargetId(evidence);
    if (target_id.empty()) {
      continue;
    }
    switch (evidence.type) {
      case RiskType::REAR_FAST_APPROACH:
        rear_ids.insert(target_id);
        break;
      case RiskType::SIDE_SQUEEZE:
        squeeze_ids.insert(target_id);
        break;
      case RiskType::FRONT_VEHICLE:
        front_veh_ids.insert(target_id);
        break;
      case RiskType::FRONT_VRU:
        front_vru_ids.insert(target_id);
        break;
      default:
        break;
    }
  }
  if (HasSharedTargetId(rear_ids, squeeze_ids)) {
    alarms->side_squeeze_warn.active = false;
  }
  const bool suppress_front_veh =
      HasSharedTargetId(squeeze_ids, front_veh_ids);
  if (suppress_front_veh) {
    alarms->front_veh_collision_warn.active = false;
  }
  const bool suppress_front_vru =
      HasSharedTargetId(squeeze_ids, front_vru_ids);
  if (suppress_front_vru) {
    alarms->front_vru_collision_warn.active = false;
  }
  if ((suppress_front_veh || suppress_front_vru) &&
      !alarms->front_veh_collision_warn.active &&
      !alarms->front_vru_collision_warn.active &&
      !alarms->front_blind_zone_warn.active &&
      !alarms->wrong_way_veh_warn.active) {
    alarms->front_warn.active = false;
  }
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

// Near risks (squeeze / side VRU): forbid the ledgered side(s). Both sides →
// NOT_BOTH. allow_brake=false → NOT_BRAKE.
inline SuggestedAction MakeClassifiedSuggestedAction(bool forbid_left,
                                                     bool forbid_right,
                                                     bool allow_brake) {
  return MakeSuggestedAction(forbid_left, forbid_right, !allow_brake);
}

inline void AppendClassifiedEvidence(
    RiskLedger* ledger, RiskType type, const char* reason,
    RiskDirection direction, bool forbid_left, bool forbid_right,
    bool allow_brake, const WorldModelObstacle* obstacle,
    const EgoState* ego = nullptr,
    bool allow_non_primary_imminent_control = false,
    const ObstacleCollisionExtraFields& collision_extra =
        ObstacleCollisionExtraFields{}) {
  if (ledger == nullptr) {
    return;
  }
  const SuggestedAction action =
      MakeClassifiedSuggestedAction(forbid_left, forbid_right, allow_brake);
  const RiskSeverity raw = ClassifiedActionSeverity(type, obstacle);
  const RiskSeverity stored = CapObstacleEvidenceSeverity(
      raw, obstacle, allow_non_primary_imminent_control);
  const bool demoted =
      static_cast<int>(raw) >= static_cast<int>(RiskSeverity::IMMINENT) &&
      stored == RiskSeverity::WARNING;
  if (IsNearRiskType(type)) {
    RiskEvidence evidence = BuildObstacleNearEvidence(
        type, stored, reason, forbid_left, forbid_right, action, obstacle,
        1.0e9, 1.0e9, 0.0);
    StampEvidenceSeverityCap(&evidence, demoted, kCapReasonNonPrimary);
    ledger->AddEvidence(std::move(evidence));
    return;
  }
  RiskEvidence evidence = BuildObstacleCollisionEvidence(
      type, stored, reason, direction, action, obstacle, ego);
  StampEvidenceSeverityCap(&evidence, demoted, kCapReasonNonPrimary);
  if (auto* collision =
          std::get_if<ObstacleCollisionDetails>(&evidence.details)) {
    ApplyObstacleCollisionExtraFields(collision_extra, collision);
  }
  ApplyRearFastAxisForbid(&evidence, forbid_left, forbid_right, allow_brake);
  ledger->AddEvidence(std::move(evidence));
}

inline void AppendClassifiedEvidenceWithSeverity(
    RiskLedger* ledger, RiskType type, RiskSeverity severity,
    const char* reason, RiskDirection direction, bool forbid_left,
    bool forbid_right, bool allow_brake, const WorldModelObstacle* obstacle,
    std::optional<double> target_deceleration_mps2 = std::nullopt,
    double gap_m = 1.0e9, double ttc_lat_sec = 1.0e9,
    double v_close_mps = 0.0, const EgoState* ego = nullptr,
    const ObstacleNearDebugFields& near_dbg = ObstacleNearDebugFields{},
    bool allow_non_primary_imminent_control = false,
    const ObstacleCollisionExtraFields& collision_extra =
        ObstacleCollisionExtraFields{}) {
  if (ledger == nullptr) {
    return;
  }
  SuggestedAction action =
      MakeClassifiedSuggestedAction(forbid_left, forbid_right, allow_brake);
  action.target_deceleration_mps2 = target_deceleration_mps2;
  const RiskSeverity stored = CapObstacleEvidenceSeverity(
      severity, obstacle, allow_non_primary_imminent_control);
  const bool demoted =
      static_cast<int>(severity) >= static_cast<int>(RiskSeverity::IMMINENT) &&
      stored == RiskSeverity::WARNING;
  if (IsNearRiskType(type)) {
    RiskEvidence evidence = BuildObstacleNearEvidence(
        type, stored, reason, forbid_left, forbid_right, action, obstacle,
        gap_m, ttc_lat_sec, v_close_mps, near_dbg);
    StampEvidenceSeverityCap(&evidence, demoted, kCapReasonNonPrimary);
    ledger->AddEvidence(std::move(evidence));
    return;
  }
  RiskEvidence evidence = BuildObstacleCollisionEvidence(
      type, stored, reason, direction, action, obstacle, ego);
  StampEvidenceSeverityCap(&evidence, demoted, kCapReasonNonPrimary);
  if (auto* collision =
          std::get_if<ObstacleCollisionDetails>(&evidence.details)) {
    ApplyObstacleCollisionExtraFields(collision_extra, collision);
  }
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
  double req = 0.0;
  if (!ComputeGradeReqDecel(obstacle, ego, ego_front_offset_m, &req,
                            params.safety_dist_speed_kph,
                            params.safety_dist_m, params.decel_gain,
                            params.response_time_sec)) {
    return;
  }
  details->req_decel_mps2 = req;
}

inline void AppendClassifiedEvidenceWithSeverity(
    RiskLedger* ledger, RiskType type, RiskSeverity severity,
    const char* reason, RiskDirection direction, bool forbid_left,
    bool forbid_right, bool allow_brake, const WorldModelObstacle* obstacle,
    const EgoState* ego,
    std::optional<double> target_deceleration_mps2 = std::nullopt,
    double ego_front_offset_m = 0.0,
    const TtcAndDecelProximityParams* grade_params = nullptr,
    bool allow_non_primary_imminent_control = false,
    const ObstacleCollisionExtraFields& collision_extra =
        ObstacleCollisionExtraFields{}) {
  if (ledger == nullptr) {
    return;
  }
  SuggestedAction action =
      MakeClassifiedSuggestedAction(forbid_left, forbid_right, allow_brake);
  action.target_deceleration_mps2 = target_deceleration_mps2;
  const RiskSeverity stored = CapObstacleEvidenceSeverity(
      severity, obstacle, allow_non_primary_imminent_control);
  const bool demoted =
      static_cast<int>(severity) >= static_cast<int>(RiskSeverity::IMMINENT) &&
      stored == RiskSeverity::WARNING;
  if (IsNearRiskType(type)) {
    RiskEvidence evidence = BuildObstacleNearEvidence(
        type, stored, reason, forbid_left, forbid_right, action, obstacle,
        1.0e9, 1.0e9, 0.0);
    StampEvidenceSeverityCap(&evidence, demoted, kCapReasonNonPrimary);
    ledger->AddEvidence(std::move(evidence));
    return;
  }
  RiskEvidence evidence = BuildObstacleCollisionEvidence(
      type, stored, reason, direction, action, obstacle, ego);
  StampEvidenceSeverityCap(&evidence, demoted, kCapReasonNonPrimary);
  if (auto* collision =
          std::get_if<ObstacleCollisionDetails>(&evidence.details)) {
    if (grade_params != nullptr && obstacle != nullptr && ego != nullptr) {
      StampForwardCollisionGrade(collision, *obstacle, *ego,
                                 ego_front_offset_m, *grade_params);
    } else if (target_deceleration_mps2.has_value()) {
      collision->req_decel_mps2 = *target_deceleration_mps2;
    }
    ApplyObstacleCollisionExtraFields(collision_extra, collision);
  }
  ApplyRearFastAxisForbid(&evidence, forbid_left, forbid_right, allow_brake);
  ledger->AddEvidence(std::move(evidence));
}

}  // namespace classified_alarm
}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_RISK_COLLISION_CLASSIFIED_ALARM_UTILS_H_
