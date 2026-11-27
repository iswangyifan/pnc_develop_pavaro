/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/action/trajectory_search_task.h"

#include "tasks/action/strong_brake_gate.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include "common/config/safety_guardian_config.h"
#include "common/ego/braking_path_collision.h"
#include "common/ego/ego_capability_limits.h"
#include "common/ego/escape_predicted_trajectory.h"
#include "common/ego/planning_path_collision.h"
#include "common/geometry/collision_rear_filter.h"
#include "common/geometry/geometry2d.h"
#include "common/geometry/prediction_obstacle_path_collision.h"
#include "common/logger/logger.h"
#include "common/risk/lon_brake_decel.h"
#include "common/risk/rear_collision_gate.h"
#include "common/risk/risk_evidence.h"
#include "common/world/world_model.h"
#include "tasks/action/lateral_escape/lateral_escape_option.h"
#include "tasks/action/lateral_escape/lateral_escape_path.h"
#include "tasks/action/lateral_escape/lateral_escape_scene.h"
#include "tasks/action/lateral_escape/lateral_escape_search.h"
#include "tasks/action/lateral_escape/lateral_escape_selector.h"
#include "tasks/action/lateral_escape/target_l_slew.h"

namespace deepway {
namespace safety_guardian {
namespace {

namespace geom = ::deepway::safety_guardian::geometry;
using SteadyClock = std::chrono::steady_clock;

constexpr double kLatSearchShiftStepM = 0.2;
constexpr double kSearchTimeBudgetMs = 40.0;
constexpr double kAccelerationLimitedFallbackBudgetMs = 5.0;
constexpr double kInitialTargetHeadingPreviewSec = 0.5;
constexpr double kDefaultEgoHalfWidthM = 1.3;
constexpr double kMinLateralOnlyBrakeMps2 = 2.0;
constexpr double kLateralFallbackBrakeMps2 = 3.0;
constexpr double kSqueezeParallelTimeThresholdSec = 2.0;
constexpr double kLonSafetyMinCmdDecelMps2 = 2.0;
constexpr double kLonSafetyMaxCmdDecelFallbackMps2 = 5.0;

double LonSafetyMaxCmdDecelMps2(const Frame& frame) {
  if (frame.ego_model().HasCapabilityLimits()) {
    return MaxBrakeDecelMagnitudeMps2(frame.ego_model().CapabilityLimits(),
                                      kLonSafetyMaxCmdDecelFallbackMps2);
  }
  return kLonSafetyMaxCmdDecelFallbackMps2;
}

// Remaining longitudinal body overlap. The target holds its current vx; ego
// either holds speed or brakes at the requested magnitude until standstill.
double SqueezeParallelTimeSec(double ego_speed, double target_speed,
                              double ahead_distance, double behind_distance,
                              double deceleration) {
  if (ahead_distance <= 0.0 || behind_distance <= 0.0) return 0.0;
  const double relative_speed = target_speed - ego_speed;
  const double infinity = std::numeric_limits<double>::infinity();
  if (deceleration <= 0.0) {
    if (relative_speed > 0.0) return ahead_distance / relative_speed;
    if (relative_speed < 0.0) return behind_distance / -relative_speed;
    return infinity;
  }

  const double stop_time = ego_speed / deceleration;
  double separation_time = infinity;
  // The target may fall behind before ego braking reverses relative motion.
  // A tangent (zero discriminant) only touches the boundary, then re-overlaps.
  const double discriminant =
      relative_speed * relative_speed - 2.0 * deceleration * behind_distance;
  if (relative_speed < 0.0 && discriminant > 0.0) {
    const double time =
        2.0 * behind_distance / (-relative_speed + std::sqrt(discriminant));
    if (time <= stop_time) separation_time = time;
  }
  const double ahead_time = 2.0 * ahead_distance /
                            (std::sqrt(relative_speed * relative_speed +
                                       2.0 * deceleration * ahead_distance) +
                             relative_speed);
  if (ahead_time <= stop_time) {
    separation_time = std::min(separation_time, ahead_time);
  } else if (target_speed > 0.0) {
    separation_time =
        std::min(separation_time,
                 (ahead_distance + 0.5 * ego_speed * stop_time) / target_speed);
  }
  if (target_speed < 0.0) {
    const double stop_displacement =
        target_speed * stop_time - 0.5 * ego_speed * stop_time;
    const double time =
        stop_time + (-behind_distance - stop_displacement) / target_speed;
    if (time >= stop_time) separation_time = std::min(separation_time, time);
  }
  return separation_time;
}

struct LateralShiftSample {
  int direction = 0;
  double shift_m = 0.0;
  double target_l_m = 0.0;
};

constexpr double kStickySeedAbsMinM = 0.05;

// ── ELKA helpers ──
// Returns the highest-severity EGO_ROAD_DEPARTURE evidence whose severity is
// at or above `min_severity`. EGO_CROSSLANE is intentionally not consumed.
// With the default min_severity == IMMINENT this only returns evidence whose
// predicted TTC is below the IMMINENT threshold (i.e. IMMINENT or CRITICAL);
// WARNING-level (TTC still large) departures never arm ELKA.
const RiskEvidence* FindLaneDepartureEvidence(const Frame& frame,
                                              RiskSeverity min_severity) {
  const RiskEvidence* best = nullptr;
  const int min_severity_value = static_cast<int>(min_severity);
  for (const auto& evidence :
       frame.safety_codriver_model().risk_ledger.evidences()) {
    // Only EGO_ROAD_DEPARTURE (curb / freespace / guardrail) is consumed.
    // EGO_CROSSLANE is excluded because it does not distinguish dashed
    // lane markings (safe lane change) from solid / double-yellow lines.
    if (evidence.type == RiskType::EGO_ROAD_DEPARTURE &&
        static_cast<int>(evidence.severity) >= min_severity_value &&
        (best == nullptr ||
         static_cast<int>(evidence.severity) >
             static_cast<int>(best->severity))) {
      best = &evidence;
    }
  }
  return best;
}

ResponseTrajectoryPoint LerpPathPoint(const ResponseTrajectoryPoint& start,
                                      const ResponseTrajectoryPoint& end,
                                      double ratio, double s) {
  const double t = geom::Clamp(ratio, 0.0, 1.0);
  ResponseTrajectoryPoint point = start;
  point.x = start.x + t * (end.x - start.x);
  point.y = start.y + t * (end.y - start.y);
  point.theta =
      start.theta + t * geom::NormalizeAngle(end.theta - start.theta);
  point.s = s;
  point.curvature = start.curvature + t * (end.curvature - start.curvature);
  point.steering_feedforward =
      start.steering_feedforward +
      t * (end.steering_feedforward - start.steering_feedforward);
  point.trailer_state_valid =
      start.trailer_state_valid && end.trailer_state_valid;
  if (point.trailer_state_valid) {
    point.trailer_x = start.trailer_x + t * (end.trailer_x - start.trailer_x);
    point.trailer_y = start.trailer_y + t * (end.trailer_y - start.trailer_y);
    point.trailer_heading =
        start.trailer_heading +
        t * geom::NormalizeAngle(end.trailer_heading - start.trailer_heading);
    point.articulation_angle =
        start.articulation_angle +
        t * geom::NormalizeAngle(end.articulation_angle -
                                 start.articulation_angle);
  }
  return point;
}

ResponseTrajectoryPoint InterpolatePathAtS(
    const std::vector<ResponseTrajectoryPoint>& path, double s) {
  if (path.empty()) {
    return ResponseTrajectoryPoint{};
  }
  if (path.size() == 1 || s <= path.front().s + geom::kEpsilon) {
    return path.front();
  }
  for (std::size_t i = 1; i < path.size(); ++i) {
    const auto& start = path[i - 1];
    const auto& end = path[i];
    const double ds = end.s - start.s;
    if (ds <= geom::kEpsilon) {
      continue;
    }
    if (s <= end.s + geom::kEpsilon) {
      return LerpPathPoint(start, end, (s - start.s) / ds, s);
    }
  }
  return path.back();
}

std::vector<ResponseTrajectoryPoint> ApplyBrakeAlongGeometry(
    const std::vector<ResponseTrajectoryPoint>& geometry, double speed_mps,
    double deceleration_mps2) {
  std::vector<ResponseTrajectoryPoint> result;
  if (geometry.empty()) {
    return result;
  }
  const double v0 = std::max(0.0, speed_mps);
  const double accel = std::max(0.0, deceleration_mps2);
  const double t_stop =
      accel > geom::kEpsilon ? v0 / accel
                             : std::numeric_limits<double>::infinity();
  const double stop_s =
      accel > geom::kEpsilon ? (v0 * v0) / (2.0 * accel)
                             : std::numeric_limits<double>::infinity();
  result.reserve(geometry.size());
  for (const auto& sample : geometry) {
    double time_sec =
        geom::IsFinite(sample.relative_time) ? sample.relative_time : 0.0;
    if (time_sec <= geom::kEpsilon && sample.s > geom::kEpsilon &&
        v0 > geom::kEpsilon) {
      time_sec = sample.s / v0;
    }
    time_sec = std::max(0.0, time_sec);
    const double speed = std::max(0.0, v0 - accel * time_sec);
    double s = 0.0;
    if (accel <= geom::kEpsilon) {
      s = v0 * time_sec;
    } else if (time_sec >= t_stop) {
      s = stop_s;
    } else {
      s = v0 * time_sec - 0.5 * accel * time_sec * time_sec;
    }
    if (!std::isfinite(s) || s < 0.0) {
      s = 0.0;
    }
    ResponseTrajectoryPoint point = InterpolatePathAtS(geometry, s);
    point.relative_time = time_sec;
    point.v = speed;
    point.acceleration = speed > geom::kEpsilon ? -accel : 0.0;
    point.dynamics_valid = true;
    result.emplace_back(point);
  }
  return result;
}

void AppendSideShifts(int direction, double raw_min_m, double raw_max_m,
                      double step_m, double ego_l,
                      std::vector<LateralShiftSample>* samples) {
  if (samples == nullptr || raw_max_m <= geom::kEpsilon) {
    return;
  }
  const double hi = raw_max_m;
  double lo = raw_min_m > geom::kEpsilon ? raw_min_m : step_m;
  lo = std::min(std::max(lo, geom::kEpsilon), hi);
  for (double shift = lo; shift < hi - geom::kEpsilon; shift += step_m) {
    samples->push_back(LateralShiftSample{
        direction, shift, ego_l + static_cast<double>(direction) * shift});
  }
  samples->push_back(LateralShiftSample{
      direction, hi, ego_l + static_cast<double>(direction) * hi});
}

void MaybeInsertStickySeed(const LateralFreeLSpace& free_l, double seed_l,
                           std::vector<LateralShiftSample>* samples) {
  if (samples == nullptr || !TargetLInLatSearchSpace(seed_l, free_l)) {
    return;
  }
  const double ego_l = free_l.ego_l_m;
  const double shift = std::fabs(seed_l - ego_l);
  if (shift <= geom::kEpsilon) {
    return;
  }
  const int direction = seed_l >= ego_l - geom::kEpsilon ? 1 : -1;
  samples->push_back(LateralShiftSample{direction, shift, seed_l});
}

bool UseStickySearchSeed(double seed_l) {
  return std::isfinite(seed_l) && std::fabs(seed_l) > kStickySeedAbsMinM;
}

// Vehicle-center l in lat_search_space, offset from ego_l. l > 0 is left.
// prefer_seed: sort by |l - seed_l| and try previous sticky first.
std::vector<LateralShiftSample> SampleShiftsFromLatSearch(
    const LateralFreeLSpace& free_l, double step_m, double seed_l,
    bool prefer_seed) {
  std::vector<LateralShiftSample> samples;
  if (!free_l.valid) {
    return samples;
  }
  const double step = std::max(0.1, step_m);
  const double ego_l = free_l.ego_l_m;
  for (const auto& interval : free_l.lat_search_space) {
    if (interval.l_max <= interval.l_min + geom::kEpsilon) {
      continue;
    }
    AppendSideShifts(+1, interval.l_min - ego_l, interval.l_max - ego_l, step,
                     ego_l, &samples);
    AppendSideShifts(-1, ego_l - interval.l_max, ego_l - interval.l_min, step,
                     ego_l, &samples);
  }
  if (prefer_seed) {
    MaybeInsertStickySeed(free_l, seed_l, &samples);
  }
  std::sort(samples.begin(), samples.end(),
            [](const LateralShiftSample& a, const LateralShiftSample& b) {
              if (a.direction != b.direction) {
                return a.direction > b.direction;
              }
              return a.shift_m < b.shift_m;
            });
  samples.erase(std::unique(samples.begin(), samples.end(),
                            [](const LateralShiftSample& a,
                               const LateralShiftSample& b) {
                              return a.direction == b.direction &&
                                     std::fabs(a.shift_m - b.shift_m) <=
                                         geom::kEpsilon;
                            }),
                samples.end());
  if (prefer_seed && std::isfinite(seed_l)) {
    std::sort(samples.begin(), samples.end(),
              [seed_l, ego_l](const LateralShiftSample& a,
                              const LateralShiftSample& b) {
                const double da = std::fabs(a.target_l_m - seed_l);
                const double db = std::fabs(b.target_l_m - seed_l);
                if (std::fabs(da - db) > geom::kEpsilon) {
                  return da < db;
                }
                const double prefer_side = seed_l - ego_l;
                const double a_side = a.target_l_m - seed_l;
                const double b_side = b.target_l_m - seed_l;
                if (a_side * b_side < 0.0 &&
                    std::fabs(prefer_side) > geom::kEpsilon) {
                  return a_side * prefer_side > 0.0;
                }
                if (std::fabs(a.shift_m - b.shift_m) > geom::kEpsilon) {
                  return a.shift_m < b.shift_m;
                }
                return a.direction > b.direction;
              });
  } else {
    std::sort(samples.begin(), samples.end(),
              [](const LateralShiftSample& a, const LateralShiftSample& b) {
                if (std::fabs(a.shift_m - b.shift_m) > geom::kEpsilon) {
                  return a.shift_m < b.shift_m;
                }
                return a.direction > b.direction;
              });
  }
  return samples;
}

double FollowedEscapeTargetL(const FollowedEscapePath& followed,
                             const LateralFreeLSpace& free_l) {
  if (followed.sticky_target_valid &&
      std::isfinite(followed.sticky_target_l_m)) {
    return followed.sticky_target_l_m;
  }
  return free_l.ego_l_m +
         static_cast<double>(followed.direction) * followed.lateral_shift_m;
}

void FillSelectedTimestamps(const Frame& frame, SelectedTrajectory* selected) {
  const auto& predicted = frame.ego_model().PredictedTrajectory();
  selected->trajectory_id = frame.sequence_num();
  selected->create_time_sec = frame.timestamp_sec();
  selected->horizon_sec = predicted.horizon_sec;
  if (selected->horizon_sec <= 0.0 && !predicted.trajectory_samples.empty()) {
    selected->horizon_sec =
        std::max(0.0, predicted.trajectory_samples.back().relative_time);
  }
  selected->valid_until_sec = frame.timestamp_sec() + selected->horizon_sec;
}

const WorldModelObstacle* FindPredictionObstacle(const WorldModel& world_model,
                                                 uint32_t obstacle_id) {
  for (const auto& obstacle : world_model.QueryProcessedPredictionObstacles()) {
    if (obstacle.id == obstacle_id) {
      return &obstacle;
    }
  }
  for (const auto& obstacle : world_model.QueryPredictionObstacles()) {
    if (obstacle.id == obstacle_id) {
      return &obstacle;
    }
  }
  return nullptr;
}

double EgoHalfWidthM(const Frame& frame, const SafetyGuardianConfig& config) {
  const double free_l_half =
      frame.safety_codriver_model()
          .action_workspace.search_space()
          .lateral_free_l.ego_half_width_m;
  if (free_l_half > 0.0) {
    return free_l_half;
  }
  if (config.ego_geometry.ego_half_width_m > 0.0) {
    return config.ego_geometry.ego_half_width_m;
  }
  return kDefaultEgoHalfWidthM;
}

double EgoFrontOffsetM(const SafetyGuardianConfig& config) {
  return config.ego_geometry.ego_front_offset_m > 0.0
             ? config.ego_geometry.ego_front_offset_m
             : 6.521;
}

// Current body geometry in ego heading coordinates, independent of the escape
// path's Frenet l. Only targets centered ahead of the front bumper qualify.
double CurrentFrontBodyOverlapM(const WorldModelObstacle& obstacle,
                               const EgoState& ego, double ego_front_offset_m,
                               double ego_half_width_m) {
  if (!ego.valid || !std::isfinite(ego.loc_x) ||
      !std::isfinite(ego.loc_y) || !std::isfinite(ego.loc_heading) ||
      !std::isfinite(obstacle.x) || !std::isfinite(obstacle.y) ||
      !std::isfinite(obstacle.heading) || !std::isfinite(obstacle.length) ||
      !std::isfinite(obstacle.width) || obstacle.length < 0.0 ||
      obstacle.width < 0.0) {
    return -std::numeric_limits<double>::infinity();
  }
  const double dx = obstacle.x - ego.loc_x;
  const double dy = obstacle.y - ego.loc_y;
  const double cos_h = std::cos(ego.loc_heading);
  const double sin_h = std::sin(ego.loc_heading);
  const double center_x = dx * cos_h + dy * sin_h;
  if (center_x < ego_front_offset_m) {
    return -std::numeric_limits<double>::infinity();
  }
  const double center_y = -dx * sin_h + dy * cos_h;
  const double heading = obstacle.heading - ego.loc_heading;
  const double half = 0.5 *
      (std::abs(obstacle.length * std::sin(heading)) +
       std::abs(obstacle.width * std::cos(heading)));
  return std::min(ego_half_width_m, center_y + half) -
         std::max(-ego_half_width_m, center_y - half);
}

void StampSelectedEvidence(const RiskEvidence* evidence,
                           SelectedTrajectory* selected) {
  if (evidence == nullptr || selected == nullptr) {
    return;
  }
  selected->severity = evidence->severity;
  selected->source = evidence->type;
  selected->target_id = EvidenceTargetId(*evidence);
  if (!evidence->evidence_id.empty()) {
    selected->evidence_ids.push_back(evidence->evidence_id);
  }
}

const RiskEvidence* FindFrontCriticalHeavyOverlapEvidence(
    const Frame& frame, const SafetyGuardianConfig& config) {
  const double overlap_brake_m =
      config.lateral_escape.front_critical_overlap_brake_m;
  if (!std::isfinite(overlap_brake_m) || overlap_brake_m < 0.0) {
    return nullptr;
  }
  const RiskEvidence* chosen = nullptr;
  int best_severity = static_cast<int>(RiskSeverity::IMMINENT);
  double best_overlap = -std::numeric_limits<double>::infinity();
  const double ego_half_width_m = EgoHalfWidthM(frame, config);
  for (const auto& evidence :
       frame.safety_codriver_model().risk_ledger.evidences()) {
    if (static_cast<int>(evidence.severity) <
        static_cast<int>(RiskSeverity::IMMINENT)) {
      continue;
    }
    uint32_t obstacle_id = 0;
    if (const auto* collision =
            std::get_if<ObstacleCollisionDetails>(&evidence.details)) {
      obstacle_id = collision->obstacle_id;
    } else if (const auto* near =
                   std::get_if<ObstacleNearDetails>(&evidence.details)) {
      obstacle_id = near->obstacle_id;
    } else {
      continue;
    }
    const auto* obstacle =
        FindPredictionObstacle(frame.world_model(), obstacle_id);
    if (obstacle == nullptr) {
      continue;
    }
    const double overlap = CurrentFrontBodyOverlapM(
        *obstacle, frame.ego_model().State(), EgoFrontOffsetM(config),
        ego_half_width_m);
    // overlap < threshold: enough lateral clearance to search.
    // >= threshold: brake first.
    if (overlap + geom::kEpsilon < overlap_brake_m) {
      continue;
    }
    const int severity = static_cast<int>(evidence.severity);
    if (chosen == nullptr || severity > best_severity ||
        (severity == best_severity && overlap > best_overlap)) {
      chosen = &evidence;
      best_severity = severity;
      best_overlap = overlap;
    }
  }
  return chosen;
}

std::vector<ResponseTrajectoryPoint> PredictedSamplesAsResponsePath(
    const EgoPredictedTrajectory& predicted) {
  std::vector<ResponseTrajectoryPoint> geometry;
  if (!predicted.HasTimeTrajectory()) {
    return geometry;
  }
  geometry.reserve(predicted.trajectory_samples.size());
  for (const auto& sample : predicted.trajectory_samples) {
    ResponseTrajectoryPoint point;
    point.x = sample.x;
    point.y = sample.y;
    point.theta = sample.theta;
    point.s = sample.path_s;
    point.v = sample.v;
    point.relative_time = sample.relative_time;
    point.acceleration = sample.a;
    point.curvature = sample.kappa;
    point.dynamics_valid = true;
    geometry.emplace_back(point);
  }
  return geometry;
}

bool EvidenceAtLeastImminent(const RiskEvidence& evidence) {
  return static_cast<int>(evidence.severity) >=
         static_cast<int>(RiskSeverity::IMMINENT);
}

bool IsForwardRiskEvidence(const RiskEvidence& evidence) {
  switch (evidence.type) {
    case RiskType::FRONT_VEHICLE:
    case RiskType::FRONT_VRU:
    case RiskType::FRONT_BLIND_ZONE:
    case RiskType::PLATOON_LEAD_FCW:
      return true;
    default:
      break;
  }
  return EvidenceDirection(evidence) == RiskDirection::FRONT;
}

bool HasImminentForwardRisk(const Frame& frame) {
  for (const auto& evidence :
       frame.safety_codriver_model().risk_ledger.evidences()) {
    if (EvidenceAtLeastImminent(evidence) && IsForwardRiskEvidence(evidence)) {
      return true;
    }
  }
  return false;
}

bool IsLateralRiskEvidence(const RiskEvidence& evidence) {
  if (IsForwardRiskEvidence(evidence)) {
    return false;
  }
  if (const auto* near = std::get_if<ObstacleNearDetails>(&evidence.details)) {
    return near->hit_left || near->hit_right;
  }
  const auto direction = EvidenceDirection(evidence);
  return direction == RiskDirection::LEFT || direction == RiskDirection::RIGHT;
}

// A retained obstacle WARNING may continue an ACTIVE braking response. Road
// departure WARNING and an empty ledger are not longitudinal brake requests.
const RiskEvidence* FindBrakeEvidence(const Frame& frame) {
  const RiskEvidence* obstacle = nullptr;
  const RiskEvidence* other = nullptr;
  for (const auto& evidence :
       frame.safety_codriver_model().risk_ledger.evidences()) {
    if (evidence.severity < RiskSeverity::WARNING) continue;
    if (rear_collision::IsRearCollisionEvidence(frame.world_model(), evidence))
      continue;
    if (IsForwardRiskEvidence(evidence) || IsLateralRiskEvidence(evidence)) {
      if (obstacle == nullptr || evidence.severity > obstacle->severity) {
        obstacle = &evidence;
      }
    } else if (EvidenceAtLeastImminent(evidence) &&
               (other == nullptr || evidence.severity > other->severity)) {
      other = &evidence;
    }
  }
  // A road-departure TTC is not a front-obstacle gap. Use the actual obstacle
  // request when present; road-only failed planning retains its failsafe.
  if (obstacle != nullptr &&
      (other == nullptr ||
       (EvidenceAtLeastImminent(*obstacle) &&
        (other->type == RiskType::EGO_ROAD_DEPARTURE ||
         obstacle->severity >= other->severity)))) {
    return obstacle;
  }
  return other;
}

// Match the response evidence used by StampSelectedEvidence. Do not remove
// margins from unrelated obstacles or from stale WARNING-only triggers.
std::string LateralSearchTriggerObstacleId(const Frame& frame) {
  const auto* evidence = FindBrakeEvidence(frame);
  if (evidence == nullptr || !EvidenceAtLeastImminent(*evidence) ||
      !IsLateralSteeringRiskType(evidence->type) ||
      evidence->type == RiskType::OCC_BODY_COLLISION) {
    return {};
  }
  if (const auto* details =
          std::get_if<ObstacleNearDetails>(&evidence->details)) {
    return std::to_string(details->obstacle_id);
  }
  if (const auto* details =
          std::get_if<ObstacleCollisionDetails>(&evidence->details)) {
    return std::to_string(details->obstacle_id);
  }
  return {};
}

// severity>=IMMINENT and EvidenceDirection==FRONT (any RiskType).
const RiskEvidence* FindImminentFrontDirectionEvidence(const Frame& frame) {
  const RiskEvidence* chosen = nullptr;
  int best_severity = static_cast<int>(RiskSeverity::WARNING);
  for (const auto& evidence :
       frame.safety_codriver_model().risk_ledger.evidences()) {
    if (!EvidenceAtLeastImminent(evidence)) {
      continue;
    }
    if (EvidenceDirection(evidence) != RiskDirection::FRONT) {
      continue;
    }
    const int severity = static_cast<int>(evidence.severity);
    if (chosen == nullptr || severity > best_severity) {
      chosen = &evidence;
      best_severity = severity;
    }
  }
  return chosen;
}

// Any evidence at or above IMMINENT that is NOT a road departure. Road
// departure is the one risk type whose response is ELKA, and elka.brake_enabled
// is off, so a ledger holding nothing else must never be converted into a
// longitudinal demand while the ELKA entry is still unconfirmed.
bool HasNonRoadDepartureImminentRisk(const Frame& frame) {
  for (const auto& evidence :
       frame.safety_codriver_model().risk_ledger.evidences()) {
    if (!EvidenceAtLeastImminent(evidence)) {
      continue;
    }
    if (evidence.type == RiskType::EGO_ROAD_DEPARTURE) {
      continue;
    }
    return true;
  }
  return false;
}

// Explicit lateral evidence can admit a new search without a front brake test.
bool HasImminentLateralCollisionOrSqueeze(const Frame& frame) {
  for (const auto& evidence :
       frame.safety_codriver_model().risk_ledger.evidences()) {
    if (!EvidenceAtLeastImminent(evidence)) {
      continue;
    }
    if (!IsLateralSteeringRiskType(evidence.type)) continue;
    if (IsSideDodgeFirstType(evidence.type)) {
      return true;
    }
    if (EvidenceDirection(evidence) == RiskDirection::LEFT ||
        EvidenceDirection(evidence) == RiskDirection::RIGHT) {
      return true;
    }
  }
  return false;
}

bool IsLowSpeedFrontBrakeOnly(const Frame& frame,
                              const LateralEscapeConfig& escape) {
  if (!(escape.low_speed_front_brake_only_kph >= 0.0)) {
    return false;
  }
  if (FindImminentFrontDirectionEvidence(frame) == nullptr) {
    return false;
  }
  const double speed_mps = std::max(0.0, frame.ego_model().SpeedMpsOr(0.0));
  const double limit_mps = escape.low_speed_front_brake_only_kph / 3.6;
  return speed_mps <= limit_mps + geom::kEpsilon;
}

const RiskEvidence* FindFutureFrontOverlapEvidence(
    const Frame& frame, const SafetyGuardianConfig& config) {
  const double threshold = config.lateral_escape.future_front_overlap_brake_m;
  if (!std::isfinite(threshold) || threshold < 0.0) {
    return nullptr;
  }
  const RiskEvidence* chosen = nullptr;
  double best_overlap = -1.0;
  for (const auto& evidence :
       frame.safety_codriver_model().risk_ledger.evidences()) {
    if (!EvidenceAtLeastImminent(evidence)) {
      continue;
    }
    const auto* details =
        std::get_if<ObstacleCollisionDetails>(&evidence.details);
    if (details == nullptr) {
      continue;
    }
    const auto* obstacle =
        FindPredictionObstacle(frame.world_model(), details->obstacle_id);
    if (obstacle == nullptr) {
      continue;
    }
    const auto& collision = obstacle->collision_info;
    const bool front_contact =
        collision.contact_region == CollisionContactRegion::FRONT ||
        collision.contact_region == CollisionContactRegion::FRONT_LEFT ||
        collision.contact_region == CollisionContactRegion::FRONT_RIGHT;
    if (!collision.has_collision || collision.contact_body != "TRACTOR" ||
        !front_contact || !collision.future_overlap_valid ||
        !std::isfinite(collision.future_lateral_overlap_m) ||
        collision.future_lateral_overlap_m + geom::kEpsilon < threshold) {
      continue;
    }
    if (chosen == nullptr || evidence.severity > chosen->severity ||
        (evidence.severity == chosen->severity &&
         collision.future_lateral_overlap_m > best_overlap)) {
      chosen = &evidence;
      best_overlap = collision.future_lateral_overlap_m;
    }
  }
  return chosen;
}

// C4: low-speed front risk, current overlap, or future front overlap.
const RiskEvidence* FindFrontBrakeOnlyEvidence(
    const Frame& frame, const SafetyGuardianConfig& config,
    std::string* reason) {
  if (IsLowSpeedFrontBrakeOnly(frame, config.lateral_escape)) {
    if (reason != nullptr) {
      *reason = "low-speed front imminent: brake only, skip lateral";
    }
    return FindImminentFrontDirectionEvidence(frame);
  }
  if (const RiskEvidence* heavy =
          FindFrontCriticalHeavyOverlapEvidence(frame, config)) {
    if (reason != nullptr) {
      *reason = "front critical heavy-overlap: brake only, skip lateral";
    }
    return heavy;
  }
  if (const RiskEvidence* future = FindFutureFrontOverlapEvidence(frame, config)) {
    if (reason != nullptr) {
      *reason = "future front overlap: brake only, skip lateral";
    }
    return future;
  }
  return nullptr;
}

// Forward imminent risk still couples lon brake. Lateral-only risk uses a
// fixed fallback brake when lat_search is unavailable.
bool ShouldCoupleLonBrake(const Frame& frame, bool lat_search_available) {
  if (!HasRiskAtLeastImminent(frame)) {
    return false;
  }
  if (HasImminentForwardRisk(frame)) {
    return true;
  }
  return !lat_search_available;
}

const WorldModelObstacle* FindWorldObstacleById(const Frame& frame,
                                                uint32_t obstacle_id) {
  if (obstacle_id == 0) {
    return nullptr;
  }
  const auto& world_model = frame.world_model();
  const auto& obstacles = world_model.HasProcessedPredictionObstacles()
                              ? world_model.QueryProcessedPredictionObstacles()
                              : world_model.QueryPredictionObstacles();
  for (const auto& obstacle : obstacles) {
    if (obstacle.id == obstacle_id) {
      return &obstacle;
    }
  }
  return nullptr;
}

const WorldModelObstacle* FindBrakeObstacle(const Frame& frame,
                                            const RiskEvidence& evidence) {
  uint32_t obstacle_id = 0;
  std::string target_id;
  if (const auto* collision =
          std::get_if<ObstacleCollisionDetails>(&evidence.details)) {
    obstacle_id = collision->obstacle_id;
    target_id = collision->target_id;
  } else if (const auto* near =
                 std::get_if<ObstacleNearDetails>(&evidence.details)) {
    obstacle_id = near->obstacle_id;
    target_id = near->target_id;
  }
  if (const auto* obstacle = FindWorldObstacleById(frame, obstacle_id)) {
    return obstacle;
  }
  if (!target_id.empty()) {
    const auto& world = frame.world_model();
    const auto& obstacles = world.HasProcessedPredictionObstacles()
                                ? world.QueryProcessedPredictionObstacles()
                                : world.QueryPredictionObstacles();
    for (const auto& obstacle : obstacles) {
      if (obstacle.is_platoon_lead && obstacle.platoon_target_id == target_id) {
        return &obstacle;
      }
    }
  }
  return nullptr;
}

double InsideSafetyDistanceBrakeFloorMps2(const WorldModelObstacle& obstacle,
                                          double gap_m, double ego_speed_mps,
                                          const LonBrakeConfig& config) {
  const double safety_dist_m =
      LonBrakeSafetyDistM(ego_speed_mps, config.safety_dist_speed_kph,
                          config.safety_dist_m, obstacle.is_platoon_lead);
  return std::isfinite(gap_m) && gap_m < kLonBrakeUnsetGapSentinel &&
                 gap_m <= safety_dist_m + geom::kEpsilon
             ? config.inside_safety_dist_min_decel_mps2
             : 0.0;
}

double ForwardStopHoldDecelMps2(const Frame& frame,
                                const SafetyInternal& internal) {
  const auto& config = internal.config();
  const auto* obstacle =
      FindBrakeObstacle(frame, internal.forward_stop_hold.evidence);
  // Use the current target geometry, never a historical evidence gap.
  const double floor =
      obstacle != nullptr
          ? InsideSafetyDistanceBrakeFloorMps2(
                *obstacle,
                FrontHardBrakeGapM(*obstacle, EgoFrontOffsetM(config)),
                std::max(0.0, frame.ego_model().SpeedMpsOr(0.0)),
                config.lon_brake)
          : 0.0;
  return std::max(config.lon_brake.stop_hold_decel_mps2, floor);
}

double ClampLonSafetyBrakeDecelMps2(const Frame& frame, double decel,
                                    double min_decel_mps2,
                                    double command_cap_mps2 = -1.0) {
  if (std::isfinite(min_decel_mps2) && min_decel_mps2 > 0.0) {
    decel = std::max(decel, min_decel_mps2);
  }
  const double max_cmd = command_cap_mps2 > 0.0
      ? command_cap_mps2 : LonSafetyMaxCmdDecelMps2(frame);
  decel = std::min(max_cmd, std::max(kLonSafetyMinCmdDecelMps2, decel));
  return std::max(0.0, decel);
}

// Avoidance command (positive m/s^2): a_req = (a_kin - a_lead) * decel_gain,
// with positive demand clamped to [2, |max_brake_deceleration_mps2|].
// Inside d_s(v_ego), apply the configured command floor even at low/zero speed.
// Outside d_s, valid zero demand remains zero.
// Same a_req as S-DECEL grade (unclamped).
double ForwardLonBrakeDecelMps2(const Frame& frame,
                                const RiskEvidence* evidence,
                                double min_decel_mps2,
                                double ego_front_offset_m,
                                const LonBrakeConfig& lon_brake,
                                double command_cap_mps2 = -1.0,
                                double* raw_request_mps2 = nullptr) {
  if (raw_request_mps2) *raw_request_mps2 =
      std::numeric_limits<double>::quiet_NaN();
  const double ego_speed = std::max(0.0, frame.ego_model().SpeedMpsOr(0.0));
  const double max_cmd = command_cap_mps2 > 0.0
      ? command_cap_mps2 : LonSafetyMaxCmdDecelMps2(frame);
  if (evidence == nullptr) {
    return 0.0;
  }
  const WorldModelObstacle* obstacle = FindBrakeObstacle(frame, *evidence);
  double gap_m = EvidenceLongitudinalDistanceM(*evidence);
  WorldModelObstacle fallback_obstacle;
  fallback_obstacle.is_platoon_lead =
      evidence->type == RiskType::PLATOON_LEAD_FCW;
  if (obstacle != nullptr) {
    gap_m = FrontHardBrakeGapM(*obstacle, ego_front_offset_m);
  }
  const EgoState ego =
      frame.ego_model().HasState() ? frame.ego_model().State() : EgoState{};
  const LonBrakeKinematics kin = ComputeObstacleLonBrakeKinematics(
      ego, ego_speed, obstacle != nullptr ? *obstacle : fallback_obstacle,
      gap_m, lon_brake.safety_dist_speed_kph, lon_brake.safety_dist_m,
      lon_brake.decel_gain, lon_brake.response_time_sec,
      lon_brake.response_decel_credit_cap_mps2);
  if (!kin.valid) {
    // A non-obstacle evidence (EGO_ROAD_DEPARTURE, EGO_SWAY, EGO_CROSSLANE,
    // ...) has no obstacle to measure a gap/TTC against, so the kinematics are
    // invalid by construction rather than because the sensor data is bad.
    // Falling back to the full command limit there turned "the body is 5 cm
    // over the line" into a -5 m/s^2 emergency brake: road departure is
    // answered laterally by ELKA, with elka.brake_enabled off, so it must never
    // be converted into a strong longitudinal demand. Only an obstacle
    // evidence with unusable kinematics keeps the fail-safe full command.
    const bool obstacle_evidence =
        IsForwardRiskEvidence(*evidence) || IsLateralRiskEvidence(*evidence);
    if (!obstacle_evidence) {
      // min_decel_mps2 already encodes the context floor (0 with a forward
      // risk in the ledger, 2.0 lateral-only otherwise). A non-positive floor
      // means "no longitudinal demand at all".
      return min_decel_mps2 > 0.0
          ? ClampLonSafetyBrakeDecelMps2(frame, min_decel_mps2, min_decel_mps2)
          : 0.0;
    }
    return ClampLonSafetyBrakeDecelMps2(frame, max_cmd, min_decel_mps2);
  }

  if (raw_request_mps2) *raw_request_mps2 = kin.a_req_mps2;
  double decel = kin.a_req_mps2;
  if (kin.s_brake_at_min && ego_speed > 1.0) {
    decel = std::max(decel, lon_brake.inside_safety_dist_min_decel_mps2);
  }
  if (!std::isfinite(decel)) {
    decel = max_cmd;
  }
  decel =
      std::max(decel, InsideSafetyDistanceBrakeFloorMps2(
                          obstacle != nullptr ? *obstacle : fallback_obstacle,
                          gap_m, ego_speed, lon_brake));
  // Apply per target before aggregation, including exhausted-distance requests.
  // Use the signed, unclipped longitudinal motion, not nonnegative v_rel or
  // the deadbanded/clamped acceleration used by a_req. Missing motion never
  // qualifies for a weaker brake. Keep smaller/zero requests unchanged.
  if (obstacle != nullptr && ego.valid && std::isfinite(ego.speed_mps) &&
      obstacle->type == WorldModelObstacle::ObstacleType::VEHICLE &&
      (obstacle->speed_accel_filter.valid || obstacle->has_acceleration) &&
      decel > lon_brake.inside_safety_dist_min_decel_mps2) {
    const double ego_v =
        EgoLongitudinalSpeedMps(ego, ego_speed, obstacle->sl_coordinate);
    const double obstacle_v =
        ObstacleLongitudinalSpeedMps(*obstacle, ego.loc_heading);
    const double obstacle_a =
        ObstacleLongitudinalAccelMps2(*obstacle, ego.loc_heading);
    const double advantage = obstacle_v - ego_v;
    const double future_advantage =
        advantage + std::min(obstacle_a, 0.0) *
                        lon_brake.mild_brake_preview_time_sec;
    if (std::isfinite(ego_v) && std::isfinite(obstacle_v) &&
        std::isfinite(obstacle_a) &&
        advantage > lon_brake.mild_brake_speed_advantage_mps &&
        future_advantage > lon_brake.mild_brake_speed_advantage_mps) {
      AINFO << "forward mild brake target=" << obstacle->id
            << " speed_advantage=" << advantage
            << " future_speed_advantage=" << future_advantage
            << " target_accel=" << obstacle_a << " original_decel=" << decel
            << " limited_decel="
            << lon_brake.inside_safety_dist_min_decel_mps2;
      decel = lon_brake.inside_safety_dist_min_decel_mps2;
    }
  }
  // Outside the safety distance, valid zero demand is not a failed calculation.
  if (decel <= geom::kEpsilon) return 0.0;
  return ClampLonSafetyBrakeDecelMps2(
      frame, decel, min_decel_mps2, command_cap_mps2);
}

double IntelligentLonBrakeDecelMps2(const Frame& frame,
                                    const RiskEvidence* evidence,
                                    double min_decel_mps2,
                                    double ego_front_offset_m,
                                    const LonBrakeConfig& lon_brake,
                                    bool lat_search_available = false,
                                    const RiskEvidence** controlling = nullptr) {
  evidence = FindBrakeEvidence(frame);
  if (controlling != nullptr) *controlling = evidence;
  if (evidence == nullptr) return 0.0;
  // Preserve confirmed non-obstacle failsafes, but do not let a road-departure
  // evidence mask the actual obstacle braking requests in the same frame.
  if (!IsForwardRiskEvidence(*evidence) && !IsLateralRiskEvidence(*evidence)) {
    return ForwardLonBrakeDecelMps2(frame, evidence, min_decel_mps2,
                                    ego_front_offset_m, lon_brake);
  }

  bool has_forward = false;
  bool has_lateral = IsLateralRiskEvidence(*evidence);
  double decel = 0.0;
  if (evidence->severity == RiskSeverity::WARNING &&
      IsForwardRiskEvidence(*evidence)) {
    has_forward = true;
    decel = ForwardLonBrakeDecelMps2(
        frame, evidence, min_decel_mps2, ego_front_offset_m, lon_brake);
  }
  for (const auto& candidate :
       frame.safety_codriver_model().risk_ledger.evidences()) {
    if (!EvidenceAtLeastImminent(candidate) ||
        rear_collision::IsRearCollisionEvidence(frame.world_model(), candidate)) {
      continue;
    }
    has_lateral = has_lateral || IsLateralRiskEvidence(candidate);
    if (IsForwardRiskEvidence(candidate)) {
      has_forward = true;
      const double target_decel = ForwardLonBrakeDecelMps2(
          frame, &candidate, min_decel_mps2, ego_front_offset_m, lon_brake);
      if (target_decel > decel) {
        decel = target_decel;
        if (controlling != nullptr) *controlling = &candidate;
      }
    }
  }
  if (has_lateral && !lat_search_available) {
    // A side-by-side negative front gap does not mean maximum braking.
    decel = std::max(decel, kLateralFallbackBrakeMps2);
  }
  if (has_forward || has_lateral) {
    // Keep valid zero demand through aggregation. A side-only fallback, when
    // required, has already been applied above.
    if (decel <= geom::kEpsilon) return 0.0;
    return ClampLonSafetyBrakeDecelMps2(frame, decel, min_decel_mps2);
  }
  return 0.0;
}

double LonBrakeMinDecelMps2(const Frame& frame) {
  for (const auto& evidence :
       frame.safety_codriver_model().risk_ledger.evidences()) {
    if (evidence.severity >= RiskSeverity::WARNING &&
        IsForwardRiskEvidence(evidence)) {
      return 0.0;
    }
  }
  return kMinLateralOnlyBrakeMps2;
}

void FillIntelligentLonBrake(const Frame& frame, const RiskEvidence* evidence,
                             const std::string& reason,
                             SelectedTrajectory* selected,
                             double min_decel_mps2, double ego_front_offset_m,
                             const SafetyGuardianConfig& config,
                             double fixed_decel_mps2 = -1.0) {
  if (fixed_decel_mps2 <= 0.0) evidence = FindBrakeEvidence(frame);
  const double speed = std::max(0.0, frame.ego_model().SpeedMpsOr(0.0));
  double decel = fixed_decel_mps2 > 0.0
      ? std::min(LonSafetyMaxCmdDecelMps2(frame), fixed_decel_mps2)
      : IntelligentLonBrakeDecelMps2(
          frame, evidence, min_decel_mps2, ego_front_offset_m, config.lon_brake,
          /*lat_search_available=*/false, &evidence);
  if (decel <= geom::kEpsilon) {
    *selected = SelectedTrajectory{};
    selected->reason = "no brake demand: " + reason;
    return;
  }
  if (fixed_decel_mps2 <= 0.0 && evidence != nullptr &&
      evidence->type == RiskType::SIDE_SQUEEZE) {
    double forward_decel = 0.0;
    for (const auto& candidate :
         frame.safety_codriver_model().risk_ledger.evidences()) {
      if (candidate.severity < RiskSeverity::WARNING ||
          !IsForwardRiskEvidence(candidate) ||
          rear_collision::IsRearCollisionEvidence(frame.world_model(), candidate)) {
        continue;
      }
      const double demand = ForwardLonBrakeDecelMps2(
          frame, &candidate, 0.0, ego_front_offset_m, config.lon_brake);
      if (demand > forward_decel) {
        forward_decel = demand;
        evidence = &candidate;
      }
    }
    if (forward_decel > geom::kEpsilon) {
      decel = forward_decel;
    } else {
      const auto rear = EvaluateBrakingRearCollision(frame, config, decel);
      if (rear.valid && rear.has_collision) {
        const auto target = std::min_element(
            rear.targets.begin(), rear.targets.end(),
            [](const PathCollisionTarget& a, const PathCollisionTarget& b) {
              return a.time_sec < b.time_sec;
            });
        *selected = SelectedTrajectory{};
        selected->rear_collision_vetoed_brake = true;
        selected->reason = "side squeeze fallback veto: rear collision target=" +
                           std::to_string(target->obstacle_id) +
                           " ttc=" + std::to_string(target->time_sec);
        AINFO << selected->reason;
        return;
      }
      if (!rear.valid) {
        ADEBUG << "side squeeze fallback rear check unavailable: " << rear.reason;
      }
    }
  }
  const auto geometry =
      PredictedSamplesAsResponsePath(frame.ego_model().PredictedTrajectory());
  selected->valid = true;
  selected->collision_avoidable = true;
  selected->type = ResponseTrajectoryType::BRAKE;
  selected->direction = 0;
  selected->lateral_band = LateralBand::NONE;
  selected->dynamics_valid = true;
  selected->trailer_jointed = frame.ego_model().HasChassis() &&
                              frame.ego_model().Chassis().trailer_jointed;
  selected->deceleration_mps2 = decel;
  StampSelectedEvidence(evidence, selected);
  selected->reason = reason;
  if (evidence == nullptr && fixed_decel_mps2 > 0.0) {
    selected->reason += ", unsafe followed path failsafe";
  }
  if (evidence != nullptr && IsLateralRiskEvidence(*evidence) &&
      !HasImminentForwardRisk(frame)) {
    selected->reason += ", lateral fallback brake";
  }
  if (!geometry.empty()) {
    selected->points = ApplyBrakeAlongGeometry(geometry, speed, decel);
  }
  selected->check.valid = true;
  selected->check.dynamics_valid = true;
  selected->check.control_reachable = true;
  FillSelectedTimestamps(frame, selected);
}

bool FillContinuedForwardBrake(Frame* frame, SafetyInternal* internal,
                               SelectedTrajectory* selected) {
  const auto& hold = internal->forward_stop_hold;
  if (!hold.armed || hold.holding || internal->followed_escape_path().valid ||
      HasRiskAtLeastImminent(*frame) || FindBrakeEvidence(*frame) != nullptr ||
      rear_collision::IsRearCollisionEvidence(frame->world_model(), hold.evidence) ||
      ForbidsBrake(hold.evidence.suggested_action.lon_not_action)) {
    return false;
  }
  const auto* original =
      std::get_if<ObstacleCollisionDetails>(&hold.evidence.details);
  if (original == nullptr) return false;
  const auto& config = internal->config();
  const auto& planning = EvaluatePlanningPathCollision(*frame, config);
  const auto hit = std::find_if(planning.targets.begin(), planning.targets.end(),
      [original](const PathCollisionTarget& target) {
        if (target.source != PathCollisionTargetSource::PREDICTION ||
            target.obstacle_id != original->obstacle_id) return false;
        const auto region = target.contact_detail.region;
        return region == CollisionContactRegion::FRONT ||
               region == CollisionContactRegion::FRONT_LEFT ||
               region == CollisionContactRegion::FRONT_RIGHT;
      });
  if (!planning.has_imminent_collision || hit == planning.targets.end()) {
    return false;
  }
  // No fallback to historical obstacle motion if the current target is absent.
  const auto* obstacle = FindWorldObstacleById(*frame, original->obstacle_id);
  if (obstacle == nullptr) return false;

  RiskEvidence retained = hold.evidence;
  retained.severity = RiskSeverity::NONE;  // Do not invent a current risk grade.
  ObstacleCollisionDetails details;
  details.obstacle_id = obstacle->id;
  details.target_id = std::to_string(obstacle->id);
  details.obstacle_type = static_cast<uint32_t>(obstacle->type);
  details.direction = RiskDirection::FRONT;
  details.ttc_sec = details.time_to_overlap_sec = hit->time_sec;
  details.longitudinal_distance_m =
      FrontHardBrakeGapM(*obstacle, EgoFrontOffsetM(config));
  retained.details = details;
  retained.reason = "continue front brake: current planning collision";
  const double decel = ForwardLonBrakeDecelMps2(
      *frame, &retained, 0.0, EgoFrontOffsetM(config), config.lon_brake);
  if (decel <= geom::kEpsilon) return false;
  // fixed_decel here is this frame's newly calculated command, not a held
  // value.
  FillIntelligentLonBrake(*frame, &retained, retained.reason, selected, 0.0,
                          EgoFrontOffsetM(config), config, decel);
  internal->set_search_fsm_mode(SearchFsmMode::BRAKE_ONLY);
  internal->set_search_fsm_reason(retained.reason);
  return true;
}

void FillAvoidanceFsmDebug(const SafetyInternal& internal,
                           LateralEscapeDebug* debug) {
  if (debug == nullptr) {
    return;
  }
  debug->avoidance_state =
      SearchFsmStateName(internal.search_fsm_state());
  debug->avoidance_mode =
      SearchFsmModeName(internal.search_fsm_mode());
  debug->avoidance_reason = internal.search_fsm_reason();
  debug->planning_clear_exit_count = internal.planning_clear_exit_count();
}

void ApplyLonBrakeIfNeeded(Frame* frame, SelectedTrajectory* selected,
                           bool lat_search_available, double ego_front_offset_m,
                           const LonBrakeConfig& lon_brake,
                           double separation_brake_mps2 = 0.0,
                           double admitted_brake_mps2 = -1.0) {
  if (frame == nullptr || selected == nullptr || !selected->valid ||
      (!ShouldCoupleLonBrake(*frame, lat_search_available) &&
       separation_brake_mps2 <= 0.0)) {
    return;
  }
  const auto* evidence = frame->safety_codriver_model()
                             .risk_ledger.HighestSeverityEvidence();
  const double speed = std::max(0.0, frame->ego_model().SpeedMpsOr(0.0));
  const double existing_decel =
      admitted_brake_mps2 >= 0.0 ? admitted_brake_mps2
      : ShouldCoupleLonBrake(*frame, lat_search_available)
          ? IntelligentLonBrakeDecelMps2(
                *frame, evidence, LonBrakeMinDecelMps2(*frame),
                ego_front_offset_m, lon_brake, lat_search_available)
          : 0.0;
  const double decel = std::min(LonSafetyMaxCmdDecelMps2(*frame),
      std::max(separation_brake_mps2, existing_decel));
  selected->deceleration_mps2 = decel;
  selected->points = ApplyBrakeAlongGeometry(selected->points, speed, decel);
  if (selected->reason.find("lon brake") == std::string::npos) {
    selected->reason += ", with lon brake";
  }
}

void FillFollowedEscapeDebug(const SelectedTrajectory& selected,
                             const SafetyGuardianConfig& config,
                             LateralEscapeDebug* debug) {
  if (debug == nullptr || !selected.valid ||
      !IsLateralEscapeType(selected.type)) {
    return;
  }
  debug->enabled = config.lateral_escape.enabled;
  debug->evaluated = true;
  debug->selected_direction = LateralEscapeDirectionName(selected.direction);
  debug->selected_candidate_id =
      std::string("FOLLOWED:") +
      LateralEscapeCandidateId(selected.direction, selected.sticky_target_l_m);
  debug->trajectory_point_count = selected.points.size();

  LateralEscapeSideDebug side;
  side.candidate_id = debug->selected_candidate_id;
  side.direction = debug->selected_direction;
  side.selected = true;
  side.evaluated = true;
  side.drivable = true;
  side.valid = true;
  side.dynamics_valid = selected.dynamics_valid;
  side.trailer_trajectory_valid = selected.trailer_trajectory_valid;
  side.lateral_shift_m = selected.lateral_shift_m;
  side.avoidance_path = selected.points;
  side.blocked_reason = selected.reason;
  debug->candidates.push_back(side);
  if (selected.direction > 0) {
    debug->left = side;
  } else if (selected.direction < 0) {
    debug->right = side;
  }
}

bool SearchFirstFeasibleLatSearch(
    Frame* frame, const SafetyGuardianConfig& config,
    const std::vector<LateralShiftSample>& samples, double search_origin_l,
    SelectedTrajectory* selected, LateralEscapeQuinticStitch* stitch,
    double separation_brake_mps2,
    const LateralEscapeQuinticStitch& prev_stitch = {},
    double admitted_brake_mps2 = -1.0) {
  if (frame == nullptr || selected == nullptr || samples.empty()) {
    return false;
  }

  auto* debug = &frame->mutable_safety_codriver_model()->lateral_escape_debug;
  debug->enabled = config.lateral_escape.enabled;
  const auto trajectory = BuildLateralEscapeSearchTrajectoryPoints(
      CollectLateralEscapeTrajectoryPoints(
          frame->ego_model().PredictedTrajectory()),
      config.lateral_escape);
  debug->search_trajectory_point_count = trajectory.size();
  const auto trigger_obstacle_id = LateralSearchTriggerObstacleId(*frame);
  const auto obstacles = FilterLateralEscapeObstaclePolygonsForSearch(
      CollectLateralEscapeObstaclePolygons(frame->world_model(), config,
                                           trigger_obstacle_id),
      trajectory, config.lateral_escape, config.ego_geometry);
  if (!trigger_obstacle_id.empty()) {
    AINFO << "lat_search unbuffered target: frame=" << frame->sequence_num()
          << " id=" << trigger_obstacle_id
          << " ego_buffer_m=" << config.ego_geometry.collision_buffer_m;
  }
  debug->filtered_obstacle_polygon_count = obstacles.size();
  const auto& limits = frame->ego_model().CapabilityLimits();
  const auto deadline =
      SteadyClock::now() + std::chrono::duration_cast<SteadyClock::duration>(
                                std::chrono::duration<double, std::milli>(
                                    kSearchTimeBudgetMs));
  const double speed = std::max(0.0, frame->ego_model().SpeedMpsOr(0.0));
  const auto path_geometry =
      frame->ego_model().PredictedTrajectory().PathPointsAsTrajectory();

  bool skip_l_up = false;
  bool skip_l_down = false;
  const double origin_l =
      std::isfinite(search_origin_l) ? search_origin_l : 0.0;
  for (const auto& sample : samples) {
    const double dl = sample.target_l_m - origin_l;
    if ((dl > geom::kEpsilon && skip_l_up) ||
        (dl < -geom::kEpsilon && skip_l_down)) {
      continue;
    }
    auto* side_debug =
        sample.direction > 0 ? &debug->left : &debug->right;
    LateralEscapeQuinticStitch candidate_stitch;
    auto option = EvaluateLateralEscapeOptionWithDynamics(
        frame->world_model(), frame->ego_model(), path_geometry, trajectory,
        obstacles, config.lateral_escape, config.ego_geometry,
        limits, config.ego_geometry.trailer, sample.direction, sample.shift_m,
        deadline, side_debug, prev_stitch,
        &candidate_stitch);
    LateralEscapeSideDebug candidate_debug;
    FillLateralEscapeSideDebug(option, &candidate_debug);
    debug->candidates.emplace_back(candidate_debug);
    debug->evaluated = true;
    if (!option.valid) {
      if (OptionRejectedForLateralAcceleration(option)) {
        if (dl > geom::kEpsilon) {
          skip_l_up = true;
        } else if (dl < -geom::kEpsilon) {
          skip_l_down = true;
        }
        if (side_debug->blocked_reason.find("side pruned") ==
            std::string::npos) {
          side_debug->blocked_reason =
              option.blocked_reason +
              "; side pruned: excessive lateral acceleration";
        }
      }
      continue;
    }
    selected->stitch = candidate_stitch;
    selected->sticky_target_valid = true;
    selected->sticky_target_l_m = option.target_l_m;
    selected->valid = true;
    selected->collision_avoidable = true;
    selected->type = sample.direction > 0 ? ResponseTrajectoryType::LATERAL_LEFT
                                          : ResponseTrajectoryType::LATERAL_RIGHT;
    selected->direction = sample.direction;
    selected->lateral_band = LateralBand::NONE;
    selected->dynamics_valid = option.dynamics_valid;
    selected->trailer_jointed = frame->ego_model().HasChassis() &&
                                frame->ego_model().Chassis().trailer_jointed;
    selected->trailer_trajectory_valid = option.trailer_trajectory_valid;
    selected->lateral_shift_m = option.lateral_shift_m;
    selected->points = option.avoidance_path;
    selected->deceleration_mps2 = 0.0;
    if (separation_brake_mps2 > 0.0 ||
        ShouldCoupleLonBrake(*frame, /*lat_search_available=*/true)) {
      const auto* evidence = frame->safety_codriver_model()
                                 .risk_ledger.HighestSeverityEvidence();
      const double existing_decel =
          admitted_brake_mps2 >= 0.0 ? admitted_brake_mps2
          : ShouldCoupleLonBrake(*frame, true)
              ? IntelligentLonBrakeDecelMps2(
                    *frame, evidence, LonBrakeMinDecelMps2(*frame),
                    EgoFrontOffsetM(config), config.lon_brake,
                    /*lat_search_available=*/true)
              : 0.0;
      const double decel = std::min(LonSafetyMaxCmdDecelMps2(*frame),
          std::max(separation_brake_mps2, existing_decel));
      selected->deceleration_mps2 = decel;
      selected->points =
          ApplyBrakeAlongGeometry(option.avoidance_path, speed, decel);
      selected->reason = "first feasible lat_search dodge with lon brake";
    } else {
      selected->reason = "first feasible lat_search dodge";
    }
    if (stitch != nullptr) {
      *stitch = candidate_stitch;
    }
    selected->check.valid = true;
    selected->check.collision_free = true;
    selected->check.road_boundary_valid = option.drivable;
    selected->check.dynamics_valid = option.dynamics_valid;
    selected->check.trailer_valid = option.trailer_trajectory_valid;
    selected->check.control_reachable = true;
    selected->check.min_distance_m = option.clearance_m;
    FillSelectedTimestamps(*frame, selected);
    debug->selected_direction = sample.direction > 0 ? "LEFT" : "RIGHT";
    debug->selected_candidate_id = candidate_debug.candidate_id;
    return true;
  }
  return false;
}

// Check the new fallback against hard road edges/guardrails over its complete
// braking horizon, even when generic candidate OCC checking is disabled.
bool AccelerationLimitedPathRespectsBoundaries(
    const EgoPredictedTrajectory& predicted, const WorldModel& world,
    const SteadyClock::time_point& deadline) {
  std::vector<std::pair<geom::Point2D, geom::Point2D>> segments;
  for (const auto& line : world.QueryLaneLines()) {
    if (line.source.find("road_boundary") == std::string::npos &&
        line.type.find("ROAD_BOUNDARY") == std::string::npos &&
        line.type.find("CURB") == std::string::npos &&
        line.type.find("GUARDRAIL") == std::string::npos)
      continue;
    for (std::size_t i = 1; i < line.points.size(); ++i) {
      const auto& a = line.points[i - 1];
      const auto& b = line.points[i];
      if (!IsHardRoadBoundarySegment(a, b)) continue;
      segments.push_back({{a.x, a.y}, {b.x, b.y}});
    }
  }
  const auto& occ = world.HasProcessedOccPolygons()
                        ? world.QueryProcessedOccPolygons()
                        : world.QueryOccPolygons();
  for (const auto& rail : occ) {
    if (!IsOccGuardrail(rail)) continue;
    for (std::size_t i = 1; i < rail.points.size(); ++i) {
      segments.push_back({{rail.points[i - 1].x, rail.points[i - 1].y},
                          {rail.points[i].x, rail.points[i].y}});
    }
  }
  const auto& samples = predicted.trajectory_samples;
  for (std::size_t i = 0; i < samples.size(); ++i) {
    if (SteadyClock::now() >= deadline) return false;
    const auto& previous = samples[i == 0 ? 0 : i - 1];
    const auto& current = samples[i];
    auto tractor = previous.tractor_polygon;
    tractor.insert(tractor.end(), current.tractor_polygon.begin(),
                   current.tractor_polygon.end());
    tractor = geom::ConvexHull(std::move(tractor));
    auto trailer = previous.trailer_polygon;
    trailer.insert(trailer.end(), current.trailer_polygon.begin(),
                   current.trailer_polygon.end());
    trailer = geom::ConvexHull(std::move(trailer));
    for (const auto& segment : segments) {
      if (!geom::IsFinitePoint(segment.first) ||
          !geom::IsFinitePoint(segment.second) ||
          geom::DistanceSegmentToPolygon(segment.first, segment.second,
                                         tractor) <= geom::kEpsilon ||
          (!trailer.empty() &&
           geom::DistanceSegmentToPolygon(segment.first, segment.second,
                                          trailer) <= geom::kEpsilon)) {
        return false;
      }
    }
  }
  return true;
}

bool EvaluateAccelerationLimitedEscape(
    Frame* frame, const SafetyGuardianConfig& config, double target_l,
    double decel, const LateralEscapeQuinticStitch& previous,
    const SteadyClock::time_point& deadline, SelectedTrajectory* selected) {
  const auto& ego = frame->ego_model();
  const auto& limits = ego.CapabilityLimits();
  const auto& free_l = frame->safety_codriver_model()
                           .action_workspace.search_space()
                           .lateral_free_l;
  if (!config.lateral_escape.enabled || !free_l.valid || !limits.valid ||
      !config.lateral_escape.dynamics_validation_enabled ||
      !std::isfinite(limits.max_abs_steering_deg) ||
      limits.max_abs_steering_deg <= geom::kEpsilon ||
      !std::isfinite(limits.max_abs_steering_rate_degps) ||
      limits.max_abs_steering_rate_degps <= geom::kEpsilon ||
      !std::isfinite(decel) || decel <= geom::kEpsilon ||
      SteadyClock::now() >= deadline)
    return false;
  const double delta = target_l - free_l.ego_l_m;
  if (!std::isfinite(delta) || std::fabs(delta) <= geom::kEpsilon) return false;
  const int direction = delta > 0.0 ? 1 : -1;
  const auto fallback = ego.PredictedTrajectory().PathPointsAsTrajectory();
  const auto path_start = SteadyClock::now();
  auto plan = PlanAccelerationLimitedEscapePathToTargetL(
      frame->world_model(), ego, fallback, target_l, config.lateral_escape,
      previous, limits.max_lateral_acceleration_mps2);
  const double build_ms =
      std::chrono::duration<double, std::milli>(SteadyClock::now() - path_start)
          .count();
  LateralEscapeOption option;
  option.direction = direction;
  option.lateral_shift_m = std::fabs(delta);
  option.target_l_m = target_l;
  option.max_lateral_acceleration_mps2 = plan.max_frenet_ay_mps2;
  option.avoidance_path = plan.points;
  option.blocked_reason = plan.reject_reason;
  if (plan.reject_reason.empty() && plan.points.size() >= 2U) {
    const auto check = EvaluateBrakingEscapePathCollision(
        *frame, config, decel, EscapePointsToPath(plan.points));
    if (!check.valid || check.has_collision) {
      option.blocked_reason = "acceleration-limited escape: " + check.reason;
    } else if (!AccelerationLimitedPathRespectsBoundaries(
                   check.trajectory, frame->world_model(), deadline)) {
      option.blocked_reason =
          "acceleration-limited escape: boundary or timeout";
    } else {
      // Validate the exact delayed-braking trajectory that will be published;
      // do not retime it again after selection or rebuild a shorter quintic.
      plan.points = PredictedSamplesAsResponsePath(check.trajectory);
      auto escape_config = config.lateral_escape;
      escape_config.candidate_collision_horizon_sec = check.horizon_sec;
      const auto obstacles = CollectLateralEscapeObstaclePolygons(
          frame->world_model(), config, LateralSearchTriggerObstacleId(*frame));
      option = EvaluateLateralEscapeOptionWithDynamics(
          frame->world_model(), ego, fallback, EscapePointsToPath(plan.points),
          obstacles, escape_config, config.ego_geometry, limits,
          config.ego_geometry.trailer, direction, std::fabs(delta), deadline,
          nullptr, previous, nullptr, &plan);
      if (option.valid && (option.max_abs_steering_feedforward_deg >
                               limits.max_abs_steering_deg ||
                           option.max_abs_steering_rate_degps >
                               limits.max_abs_steering_rate_degps)) {
        option.valid = false;
        option.blocked_reason = "acceleration-limited escape: steering limit";
      }
    }
  }
  if (SteadyClock::now() >= deadline) {
    option.valid = false;
    option.blocked_reason = "acceleration-limited escape: timeout";
  }
  auto* debug = &frame->mutable_safety_codriver_model()->lateral_escape_debug;
  LateralEscapeSideDebug candidate;
  FillLateralEscapeSideDebug(option, &candidate);
  candidate.candidate_id = "AY_LIMITED:" + candidate.candidate_id;
  candidate.avoidance_path_build_ms = build_ms;
  candidate.selected = option.valid;
  debug->candidates.push_back(candidate);
  if (!option.valid || SteadyClock::now() >= deadline) return false;

  *selected = SelectedTrajectory{};
  selected->valid = true;
  selected->collision_avoidable = true;
  selected->type = direction > 0 ? ResponseTrajectoryType::LATERAL_LEFT
                                 : ResponseTrajectoryType::LATERAL_RIGHT;
  selected->direction = direction;
  selected->sticky_target_valid = true;
  selected->sticky_target_l_m = target_l;
  selected->current_target_valid = true;
  selected->current_target_l_m = target_l;
  selected->lateral_shift_m = std::fabs(delta);
  selected->deceleration_mps2 = decel;
  selected->stitch = plan.stitch;
  selected->points = option.avoidance_path;
  selected->dynamics_valid = option.dynamics_valid;
  selected->trailer_jointed = ego.HasChassis() && ego.Chassis().trailer_jointed;
  selected->trailer_trajectory_valid = option.trailer_trajectory_valid;
  selected->check.valid = true;
  selected->check.collision_free = true;
  selected->check.road_boundary_valid = true;
  selected->check.dynamics_valid = option.dynamics_valid;
  selected->check.trailer_valid = option.trailer_trajectory_valid;
  selected->check.control_reachable = true;
  selected->check.min_distance_m = option.clearance_m;
  selected->reason = "acceleration-limited fallback with lon brake";
  StampSelectedEvidence(FindBrakeEvidence(*frame), selected);
  FillSelectedTimestamps(*frame, selected);
  debug->selected_direction = candidate.direction;
  debug->selected_candidate_id = candidate.candidate_id;
  debug->trajectory_point_count = selected->points.size();
  return true;
}

bool SearchAccelerationLimitedFallback(
    Frame* frame, const SafetyGuardianConfig& config, double decel,
    const LateralEscapeQuinticStitch& previous,
    bool continuing_lateral_response, SelectedTrajectory* selected) {
  auto& debug = frame->mutable_safety_codriver_model()->lateral_escape_debug;
  auto& admission = debug.admission;
  if ((!admission.brake_check_valid && !continuing_lateral_response) ||
      (admission.brake_check_valid && !admission.brake_has_collision))
    return false;
  const auto deadline =
      SteadyClock::now() + std::chrono::duration_cast<SteadyClock::duration>(
                               std::chrono::duration<double, std::milli>(
                                   kAccelerationLimitedFallbackBudgetMs));
  // At most the first acceleration-rejected candidate on each side. Other
  // failures (collision, missing geometry, etc.) never enable this fallback.
  std::vector<double> targets;
  bool tried_left = false;
  bool tried_right = false;
  for (const auto& candidate : debug.candidates) {
    LateralEscapeOption rejected;
    rejected.valid = candidate.valid;
    rejected.blocked_reason = candidate.blocked_reason;
    if (!OptionRejectedForLateralAcceleration(rejected)) continue;
    const int direction = candidate.direction == "LEFT" ? 1 : -1;
    bool& tried = direction > 0 ? tried_left : tried_right;
    if (tried) continue;
    tried = true;
    targets.push_back(frame->safety_codriver_model()
                          .action_workspace.search_space()
                          .lateral_free_l.ego_l_m +
                      direction * candidate.lateral_shift_m);
    if (tried_left && tried_right) break;
  }
  if (targets.empty()) return false;
  if (!admission.brake_check_valid) {
    // Continued lateral admission deliberately skips the initial brake check.
    // If HOLD is no longer usable and ordinary search failed on ay, obtain a
    // fresh proof on the primary path rather than treating "not checked" as
    // "braking is sufficient" or reusing a previous frame's collision proof.
    decel =
        std::min(LonSafetyMaxCmdDecelMps2(*frame),
                 std::max(decel, IntelligentLonBrakeDecelMps2(
                                     *frame, FindBrakeEvidence(*frame),
                                     LonBrakeMinDecelMps2(*frame),
                                     EgoFrontOffsetM(config), config.lon_brake,
                                     /*lat_search_available=*/false)));
    if (!std::isfinite(decel) || decel <= geom::kEpsilon ||
        SteadyClock::now() >= deadline)
      return false;
    const auto check = EvaluateBrakingPathCollision(*frame, config, decel);
    admission.brake_check_valid = check.valid;
    admission.brake_has_collision = check.has_collision;
    admission.brake_deceleration_mps2 = check.deceleration_mps2;
    admission.brake_response_time_sec = check.response_time_sec;
    admission.brake_horizon_sec = check.horizon_sec;
    admission.remaining_targets = check.targets;
    admission.reason = "continuation fallback brake recheck: " + check.reason;
    if (!check.valid || !check.has_collision) return false;
  }
  // Collect offsets before evaluation appends debug entries. Avoid copying all
  // rejected candidates and their trajectories just to keep iterators valid.
  for (double target_l : targets) {
    if (EvaluateAccelerationLimitedEscape(frame, config, target_l, decel,
                                          previous, deadline, selected)) {
      return true;
    }
  }
  return false;
}

}  // namespace

TrajectorySearchTask::TrajectorySearchTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "TrajectorySearchTask";
}

bool TrajectorySearchTask::Init() { return true; }

void TrajectorySearchTask::Reset() {
  stitch_ = {};
  ClearTargetLSlewState();
  ResetElkaState();
  ResetElkaConfirmProgress();
  squeeze_brake_mps2_ = 0.0;
  squeeze_brake_evidence_ = RiskEvidence{};
}

void TrajectorySearchTask::UpdateSqueezeSeparationBrake(Frame& frame,
                                                        bool active) {
  squeeze_brake_mps2_ = 0.0;
  squeeze_brake_evidence_ = RiskEvidence{};
  if (!active || injector_ == nullptr || injector_->internal() == nullptr)
    return;
  const auto& obstacles = frame.world_model().processed_prediction_obstacles;
  const auto& ego = frame.ego_model().State();
  const double ego_speed = frame.ego_model().SpeedMpsOr(ego.speed_mps);
  if (!ego.valid || !std::isfinite(ego_speed) || ego_speed < 0.0) return;
  const auto& config = injector_->internal()->config();
  const double ego_front = EgoFrontOffsetM(config);
  const double ego_rear = collision_rear_filter::ActiveRearLongitudinalX(
      frame.ego_model().HasChassis() &&
          frame.ego_model().Chassis().trailer_jointed,
      config.ego_geometry.trailer, config.ego_geometry.ego_rear_offset_m);
  for (const auto& evidence :
       frame.safety_codriver_model().risk_ledger.evidences()) {
    if (evidence.type != RiskType::SIDE_SQUEEZE ||
        evidence.severity < RiskSeverity::IMMINENT)
      continue;
    const auto* near = std::get_if<ObstacleNearDetails>(&evidence.details);
    if (near == nullptr) continue;
    const auto target = std::find_if(obstacles.begin(), obstacles.end(),
                                     [&](const WorldModelObstacle& obstacle) {
                                       return obstacle.id == near->obstacle_id;
                                     });
    if (target == obstacles.end() || rear_collision::IsRearCollision(*target) ||
        !std::isfinite(target->x) ||
        !std::isfinite(target->vx) || !std::isfinite(target->heading) ||
        !std::isfinite(target->length) || target->length <= 0.0 ||
        !std::isfinite(target->width) || target->width <= 0.0 ||
        std::cos(target->heading) < std::cos(M_PI / 6.0))
      continue;
    const double half = ObstacleLongitudinalHalfExtentM(
        target->heading, target->length, target->width);
    const double target_front = target->x + half;
    if (target_front <= ego_front) continue;
    const double ahead_distance = ego_front - (target->x - half);
    const double behind_distance = target_front - ego_rear;
    const double parallel_time = SqueezeParallelTimeSec(
        ego_speed, target->vx, ahead_distance, behind_distance, 0.0);
    const double brake_parallel_time =
        SqueezeParallelTimeSec(ego_speed, target->vx, ahead_distance,
                               behind_distance, kLateralFallbackBrakeMps2);
    const bool brake = parallel_time > kSqueezeParallelTimeThresholdSec &&
                       brake_parallel_time < parallel_time;
    AINFO << "squeeze separation id=" << target->id
          << " parallel_sec=" << parallel_time
          << " brake_parallel_sec=" << brake_parallel_time
          << " brake=" << brake;
    if (!brake) continue;
    squeeze_brake_mps2_ = kLateralFallbackBrakeMps2;
    squeeze_brake_evidence_ = evidence;
    return;
  }
}

void TrajectorySearchTask::ClearTargetLSlewState() {
  current_target_valid_ = false;
  current_target_l_m_ = 0.0;
  has_slew_timestamp_ = false;
  last_slew_timestamp_sec_ = 0.0;
}

// Clears the tracking state only. The entry-confirmation counter is owned by
// ResolveElkaTrigger and survives this call on purpose: SelectTrajectory calls
// ResetElkaState() every frame that does not arm ELKA, and clearing the
// confirmation here would keep a new entry unarmed forever.
void TrajectorySearchTask::ResetElkaState() {
  elka_active_ = false;
  elka_side_.clear();
}

void TrajectorySearchTask::ResetElkaConfirmProgress() {
  elka_confirm_count_ = 0;
  elka_has_confirm_sequence_ = false;
  elka_confirm_last_sequence_ = 0;
}

void TrajectorySearchTask::NoteElkaConfirmFrame(uint64_t sequence_num) {
  // Count once per frame: the analysis path can revisit the same Frame.
  if (elka_has_confirm_sequence_ &&
      elka_confirm_last_sequence_ == sequence_num) {
    return;
  }
  elka_has_confirm_sequence_ = true;
  elka_confirm_last_sequence_ = sequence_num;
  ++elka_confirm_count_;
}

bool TrajectorySearchTask::PrevCurrentTargetL(const SelectedTrajectory& selected,
                                              double* prev_l) const {
  if (prev_l == nullptr || injector_ == nullptr) {
    return false;
  }
  if (selected.current_target_valid &&
      std::isfinite(selected.current_target_l_m)) {
    *prev_l = selected.current_target_l_m;
    return true;
  }
  const auto& followed = injector_->internal()->followed_escape_path();
  if (followed.current_target_valid &&
      std::isfinite(followed.current_target_l_m)) {
    *prev_l = followed.current_target_l_m;
    return true;
  }
  if (current_target_valid_ && std::isfinite(current_target_l_m_)) {
    *prev_l = current_target_l_m_;
    return true;
  }
  return false;
}

bool TrajectorySearchTask::SelectInitialCurrentTargetL(
    const Frame& frame, double target_l, double* initial_l) const {
  if (initial_l == nullptr || !std::isfinite(target_l)) {
    return false;
  }
  const auto& internal = *injector_->internal();
  const auto& config = internal.config();
  const auto& free_l = frame.safety_codriver_model()
                           .action_workspace.search_space().lateral_free_l;
  if (!free_l.valid || !std::isfinite(free_l.ego_l_m)) return false;
  const double delta = target_l - free_l.ego_l_m;
  if (std::fabs(delta) <= geom::kEpsilon) {
    *initial_l = target_l;
    return true;
  }
  const int direction = delta > 0.0 ? 1 : -1;
  const auto& ego = frame.ego_model();
  const auto fallback = ego.PredictedTrajectory().PathPointsAsTrajectory();
  const auto trajectory = BuildLateralEscapeSearchTrajectoryPoints(
      CollectLateralEscapeTrajectoryPoints(ego.PredictedTrajectory()),
      config.lateral_escape);
  const auto obstacles = FilterLateralEscapeObstaclePolygonsForSearch(
      CollectLateralEscapeObstaclePolygons(
          frame.world_model(), config, LateralSearchTriggerObstacleId(frame)),
      trajectory, config.lateral_escape, config.ego_geometry);
  // current_target_l is an intermediate terminal offset, bounded by the
  // current ego l and the searched target. Include both closed endpoints.
  const double min_l = std::min(free_l.ego_l_m, target_l);
  const double max_l = std::max(free_l.ego_l_m, target_l);
  std::vector<LateralShiftSample> samples{
      {direction, 0.0, free_l.ego_l_m}};
  AppendSideShifts(direction, 0.0, std::fabs(delta), kLatSearchShiftStepM,
                   free_l.ego_l_m, &samples);
  const double speed = std::max(0.0, ego.SpeedMpsOr(0.0));
  const double preview_distance = speed * kInitialTargetHeadingPreviewSec;
  if (preview_distance <= geom::kEpsilon) return false;
  const auto& limits = ego.CapabilityLimits();
  const auto deadline = SteadyClock::now() +
      std::chrono::duration_cast<SteadyClock::duration>(
          std::chrono::duration<double, std::milli>(kSearchTimeBudgetMs));
  double best_heading_error = std::numeric_limits<double>::infinity();
  double best_target_gap = std::numeric_limits<double>::infinity();
  bool found = false;
  for (const auto& sample : samples) {
    if (SteadyClock::now() >= deadline) break;
    if (sample.direction != direction) continue;
    const double candidate_l = geom::Clamp(sample.target_l_m, min_l, max_l);
    const auto plan = PlanLateralEscapePathToTargetL(
        frame.world_model(), ego, fallback, candidate_l,
        config.lateral_escape, stitch_,
        limits.valid ? limits.max_lateral_acceleration_mps2 : 0.0);
    auto option = EvaluateLateralEscapeOptionWithDynamics(
        frame.world_model(), ego, fallback, trajectory, obstacles,
        config.lateral_escape, config.ego_geometry, limits,
        config.ego_geometry.trailer, direction, sample.shift_m, deadline,
        nullptr, stitch_, nullptr, &plan);
    if (!option.valid) continue;
    const auto& path = option.avoidance_path;
    // These paths are in the current vehicle frame, so ego heading is zero.
    // Compare ahead of the start: the start heading is already ego-aligned.
    double remaining = preview_distance;
    for (std::size_t i = 1; i < path.size(); ++i) {
      const double length = std::hypot(path[i].x - path[i - 1].x,
                                       path[i].y - path[i - 1].y);
      if (length <= geom::kEpsilon) continue;
      if (remaining > length + geom::kEpsilon) {
        remaining -= length;
        continue;
      }
      const auto preview = LerpPathPoint(
          path[i - 1], path[i], remaining / length, 0.0);
      const double heading = geom::NormalizeAngle(preview.theta);
      // The initial path must not head opposite to the selected escape side.
      if (direction * heading < -geom::kEpsilon) break;
      const double error = std::fabs(heading);
      const double gap = std::fabs(candidate_l - target_l);
      if (error < best_heading_error - geom::kEpsilon ||
          (std::fabs(error - best_heading_error) <= geom::kEpsilon &&
           gap < best_target_gap)) {
        best_heading_error = error;
        best_target_gap = gap;
        *initial_l = candidate_l;
        found = true;
      }
      break;
    }
  }
  return found;
}

double TrajectorySearchTask::ComputeSlewedCurrentTargetL(
    const Frame& frame, double target_l, bool prev_valid,
    double prev_l) const {
  const auto& config = injector_->internal()->config();
  const auto& free_l = frame.safety_codriver_model()
                           .action_workspace.search_space()
                           .lateral_free_l;
  const double dt = TargetLSlewDtSec(
      frame.timestamp_sec(), last_slew_timestamp_sec_, has_slew_timestamp_);
  const auto* evidence =
      frame.safety_codriver_model().risk_ledger.HighestSeverityEvidence();
  const bool critical_risk = UseEscapeTargetLSlewMps(
      evidence != nullptr ? evidence->severity : RiskSeverity::NONE);
  if (!prev_valid && SelectTargetLSlewMps(
          config.lateral_escape.target_l_slew_mps,
          config.lateral_escape.target_l_slew_escape_mps,
          critical_risk) > geom::kEpsilon) {
    double initial_l = 0.0;
    return SelectInitialCurrentTargetL(frame, target_l, &initial_l)
               ? initial_l : std::numeric_limits<double>::quiet_NaN();
  }
  return SlewCurrentTargetL(
      target_l, prev_l, prev_valid, free_l.ego_l_m, dt,
      config.lateral_escape.target_l_slew_mps, critical_risk,
      config.lateral_escape.target_l_slew_escape_mps);
}

void TrajectorySearchTask::CommitCurrentTargetL(
    Frame* frame, SelectedTrajectory* selected, double prev_l, bool prev_valid,
    double current_l) {
  if (frame == nullptr || selected == nullptr) {
    return;
  }
  const double ego_l = frame->safety_codriver_model()
                           .action_workspace.search_space()
                           .lateral_free_l.ego_l_m;
  selected->current_target_valid = true;
  selected->current_target_l_m = current_l;
  selected->current_target_dl_m =
      current_l - (prev_valid ? prev_l : ego_l);
  selected->lateral_shift_m = std::fabs(current_l - ego_l);
  current_target_valid_ = true;
  current_target_l_m_ = current_l;
  last_slew_timestamp_sec_ = frame->timestamp_sec();
  has_slew_timestamp_ = true;

  auto* debug = &frame->mutable_safety_codriver_model()->lateral_escape_debug;
  debug->current_target_valid = true;
  debug->sticky_target_l_m = selected->sticky_target_l_m;
  debug->current_target_l_m = current_l;
  debug->current_target_dl_m = selected->current_target_dl_m;
}

bool TrajectorySearchTask::RebuildSelectedPathToCurrentL(
    Frame* frame, SelectedTrajectory* selected, double current_l) {
  if (frame == nullptr || selected == nullptr || injector_ == nullptr) {
    return false;
  }
  const auto& config = injector_->internal()->config();
  const double ay_limit =
      frame->ego_model().HasCapabilityLimits()
          ? frame->ego_model().CapabilityLimits().max_lateral_acceleration_mps2
          : 0.0;
  const auto fallback =
      frame->ego_model().PredictedTrajectory().PathPointsAsTrajectory();
  const auto plan = PlanLateralEscapePathToTargetL(
      frame->world_model(), frame->ego_model(), fallback, current_l,
      config.lateral_escape, stitch_, ay_limit);
  if (plan.points.size() < 2U) {
    return false;
  }
  selected->points = plan.points;
  selected->stitch = plan.stitch;
  stitch_ = plan.stitch;
  return true;
}

bool TrajectorySearchTask::FillHoldFromFollowedWithSlew(
    Frame* frame, SelectedTrajectory* selected, bool lat_search_available) {
  if (frame == nullptr || selected == nullptr || injector_ == nullptr) {
    return false;
  }
  auto* internal = injector_->internal().get();
  const auto& free_l = frame->safety_codriver_model()
                           .action_workspace.search_space()
                           .lateral_free_l;
  const auto& followed = internal->followed_escape_path();
  if (followed.stitch.acceleration_limited) {
    const auto& config = internal->config();
    const double target_l = FollowedEscapeTargetL(followed, free_l);
    if (!TargetLInLatSearchSpace(target_l, free_l)) return false;
    const double demand = IntelligentLonBrakeDecelMps2(
        *frame, FindBrakeEvidence(*frame), LonBrakeMinDecelMps2(*frame),
        EgoFrontOffsetM(config), config.lon_brake, lat_search_available);
    const double stop_hold_decel =
        internal->forward_stop_hold.holding
            ? ForwardStopHoldDecelMps2(*frame, *internal)
            : 0.0;
    const double decel =
        std::min(LonSafetyMaxCmdDecelMps2(*frame),
                 std::max({followed.deceleration_mps2, demand,
                           squeeze_brake_mps2_, stop_hold_decel}));
    const auto deadline =
        SteadyClock::now() + std::chrono::duration_cast<SteadyClock::duration>(
                                 std::chrono::duration<double, std::milli>(
                                     kAccelerationLimitedFallbackBudgetMs));
    if (!EvaluateAccelerationLimitedEscape(frame, config, target_l, decel,
                                           followed.stitch, deadline, selected))
      return false;
    double prev_l = 0.0;
    const bool prev_valid = PrevCurrentTargetL(*selected, &prev_l);
    stitch_ = selected->stitch;
    CommitCurrentTargetL(frame, selected, prev_l, prev_valid, target_l);
    selected->reason = "continue acceleration-limited escape with lon brake";
    internal->set_search_fsm_mode(SearchFsmMode::HOLD);
    internal->set_search_fsm_reason(selected->reason);
    FillAvoidanceFsmDebug(
        *internal,
        &frame->mutable_safety_codriver_model()->lateral_escape_debug);
    return true;
  }
  double prev_l = 0.0;
  const bool prev_valid = PrevCurrentTargetL(*selected, &prev_l);
  const double target_l =
      FollowedEscapeTargetL(internal->followed_escape_path(), free_l);
  if (!prev_valid) {
    stitch_ = internal->followed_escape_path().stitch;
  }
  const double current_l =
      ComputeSlewedCurrentTargetL(*frame, target_l, prev_valid, prev_l);
  if (!std::isfinite(current_l)) return false;
  if (!FillSelectedFromFollowedEscapePath(*internal, *frame, current_l,
                                         selected)) {
    return false;
  }
  if (!internal->search_fsm_reason().empty()) {
    selected->reason = internal->search_fsm_reason();
  }
  CommitCurrentTargetL(frame, selected, prev_l, prev_valid, current_l);
  stitch_ = selected->stitch;
  ApplyLonBrakeIfNeeded(frame, selected, lat_search_available,
                        EgoFrontOffsetM(internal->config()),
                        internal->config().lon_brake, squeeze_brake_mps2_);
  FillSelectedTimestamps(*frame, selected);
  internal->set_search_fsm_mode(SearchFsmMode::HOLD);
  FillFollowedEscapeDebug(*selected, internal->config(),
                          &frame->mutable_safety_codriver_model()
                               ->lateral_escape_debug);
  FillAvoidanceFsmDebug(*internal,
                        &frame->mutable_safety_codriver_model()
                             ->lateral_escape_debug);
  return true;
}

TrajectorySearchTask::ElkaTrigger TrajectorySearchTask::ResolveElkaTrigger(
    const Frame& frame) {
  ElkaTrigger trigger;
  const auto& cfg = injector_->internal()->config().elka;
  const auto& internal = *injector_->internal();
  const auto& followed = internal.followed_escape_path();
  trigger.continuing = elka_active_ &&
      internal.search_fsm_state() == SearchFsmState::ACTIVE &&
      followed.valid && !followed.stitch.samples.empty();
  const auto severity = static_cast<RiskSeverity>(std::max(
      static_cast<int>(RiskSeverity::IMMINENT),
      static_cast<int>(cfg.min_severity)));
  const auto* evidence = FindLaneDepartureEvidence(frame, severity);
  if (evidence == nullptr) {
    // Entry needs a live departure; the confirmation window must restart.
    ResetElkaConfirmProgress();
  } else {
    NoteElkaConfirmFrame(frame.sequence_num());
  }
  // A new entry has to persist for min_confirm_frames consecutive frames. The
  // predicted channel alone can reach IMMINENT from a persistent lateral
  // offset while the body is still inside the line, so a single marginal frame
  // must not hand steering to ELKA. An already-tracking episode (continuing)
  // never re-confirms: it is already inside the correction.
  const std::size_t required =
      std::max<std::size_t>(1, cfg.min_confirm_frames);
  const bool confirmed = elka_confirm_count_ >= required;
  if (evidence != nullptr && (trigger.continuing || confirmed)) {
    trigger.armed = true;
    trigger.severity = evidence->severity;
    trigger.source_type = evidence->type;
    if (const auto* details = std::get_if<EgoPlanningDetails>(&evidence->details)) {
      trigger.side = details->side;
    }
  } else if (trigger.continuing) {
    trigger.armed = true;
    trigger.side = elka_side_;
    trigger.source_type = RiskType::EGO_ROAD_DEPARTURE;
    // Continuing control must not invent or promote current risk evidence.
    const auto* current = FindLaneDepartureEvidence(frame, RiskSeverity::NONE);
    trigger.severity = current != nullptr ? current->severity : RiskSeverity::NONE;
  }
  return trigger;
}

bool TrajectorySearchTask::ExecuteElkaCorrection(
    Frame* frame, const ElkaTrigger& trigger, GuardianOutput* output) {
  if (frame == nullptr || output == nullptr) {
    return false;
  }
  auto* internal = injector_->internal().get();
  const auto& config = internal->config();
  const auto& cfg = config.elka;
  const auto& ego = frame->ego_model();
  auto* workspace = &frame->mutable_safety_codriver_model()->action_workspace;
  const auto& free_l = workspace->search_space().lateral_free_l;
  if (!ego.HasTimeTrajectory() || !free_l.valid ||
      free_l.lat_search_space.empty() ||
      !frame->world_model().HasLeadReferenceLine()) {
    return false;
  }

  // Re-select the feasible target nearest the configured LEAD offset each
  // frame. The stitched start still connects successive correction paths.
  const double preferred_target = cfg.target_l_offset_m;
  double target_l = 0.0;
  double target_error = std::numeric_limits<double>::infinity();
  for (const auto& interval : free_l.lat_search_space) {
    if (!std::isfinite(interval.l_min) || !std::isfinite(interval.l_max) ||
        interval.l_min > interval.l_max) {
      continue;
    }
    const double candidate = geom::Clamp(
        preferred_target, interval.l_min, interval.l_max);
    const double error = std::fabs(candidate - preferred_target);
    if (error < target_error) {
      target_error = error;
      target_l = candidate;
    }
  }
  if (!std::isfinite(target_error)) {
    return false;
  }
  // Cap the per-frame lateral target step. The lat_search space can jump by
  // metres between frames (boundary buffers, LEAD reference change, map ->
  // no-map switch), and demanding the whole jump in one frame at low speed
  // saturates the steering angle. Frames are stitched, so a capped target still
  // converges while each frame stays inside what the vehicle can do.
  if (std::isfinite(cfg.max_target_delta_l_m) &&
      cfg.max_target_delta_l_m > geom::kEpsilon) {
    const double raw_delta_l = target_l - free_l.ego_l_m;
    if (std::fabs(raw_delta_l) > cfg.max_target_delta_l_m) {
      target_l = free_l.ego_l_m +
          (raw_delta_l > 0.0 ? cfg.max_target_delta_l_m
                             : -cfg.max_target_delta_l_m);
    }
  }
  if (cfg.exit_on_completion && elka_active_ &&
      std::fabs(free_l.ego_l_m - target_l) < cfg.completion_l_threshold_m) {
    // A small lateral offset alone does not imply heading correction is done.
    const auto& line = frame->world_model().QueryLeadReferenceLine().points;
    if (line.size() >= 2 &&
        std::fabs(std::atan2(line[1].y - line[0].y,
                             line[1].x - line[0].x)) < 0.02) {
      return false;
    }
  }
  const double delta_l = target_l - free_l.ego_l_m;
  const int direction = std::fabs(delta_l) > geom::kEpsilon
      ? (delta_l > 0.0 ? 1 : -1) : (trigger.side == "left" ? -1 : 1);
  auto* debug = &frame->mutable_safety_codriver_model()->lateral_escape_debug;
  auto* side_debug = direction > 0 ? &debug->left : &debug->right;
  const auto deadline = SteadyClock::now() +
      std::chrono::duration_cast<SteadyClock::duration>(
          std::chrono::duration<double, std::milli>(kSearchTimeBudgetMs));
  const auto path_start = SteadyClock::now();
  const auto previous = internal->followed_escape_path().valid
      ? internal->followed_escape_path().stitch : LateralEscapeQuinticStitch{};
  const auto plan = PlanElkaPursuitPath(frame->world_model(), ego, target_l,
                                       config.lateral_escape, cfg, previous);
  side_debug->avoidance_path_build_ms +=
      std::chrono::duration<double, std::milli>(SteadyClock::now() - path_start).count();
  const auto trajectory = BuildLateralEscapeSearchTrajectoryPoints(
      CollectLateralEscapeTrajectoryPoints(ego.PredictedTrajectory()),
      config.lateral_escape);
  const auto obstacles = FilterLateralEscapeObstaclePolygonsForSearch(
      CollectLateralEscapeObstaclePolygons(frame->world_model(), config),
      trajectory, config.lateral_escape, config.ego_geometry);
  debug->search_trajectory_point_count = trajectory.size();
  debug->filtered_obstacle_polygon_count = obstacles.size();
  auto option = EvaluateLateralEscapeOptionWithDynamics(
      frame->world_model(), ego, ego.PredictedTrajectory().PathPointsAsTrajectory(),
      trajectory, obstacles, config.lateral_escape, config.ego_geometry,
      ego.CapabilityLimits(), config.ego_geometry.trailer, direction,
      std::fabs(delta_l), deadline, side_debug, {}, nullptr, &plan);
  LateralEscapeSideDebug candidate;
  FillLateralEscapeSideDebug(option, side_debug);
  FillLateralEscapeSideDebug(option, &candidate);
  candidate.candidate_id = "ELKA:" + candidate.candidate_id;
  candidate.selected = option.valid;
  debug->candidates.push_back(candidate);
  debug->evaluated = true;
  if (!option.valid) {
    return false;
  }

  auto* selected = workspace->mutable_selected_trajectory();
  *selected = SelectedTrajectory{};
  selected->valid = true;
  selected->collision_avoidable = true;
  selected->type = direction > 0 ? ResponseTrajectoryType::LATERAL_LEFT
                                  : ResponseTrajectoryType::LATERAL_RIGHT;
  selected->direction = direction;
  selected->sticky_target_valid = true;
  selected->sticky_target_l_m = target_l;
  selected->current_target_valid = true;
  selected->current_target_l_m = target_l;
  selected->lateral_shift_m = std::fabs(delta_l);
  selected->stitch = plan.stitch;
  selected->points = option.avoidance_path;
  selected->dynamics_valid = option.dynamics_valid;
  selected->trailer_jointed = ego.HasChassis() && ego.Chassis().trailer_jointed;
  selected->trailer_trajectory_valid = option.trailer_trajectory_valid;
  selected->severity = trigger.severity;
  selected->source = trigger.source_type;
  selected->target_id = "lead_reference";
  const auto* evidence = FindLaneDepartureEvidence(*frame, trigger.severity);
  if (evidence != nullptr) {
    selected->evidence_ids.push_back(evidence->evidence_id);
  }
  double decel = cfg.brake_enabled ? cfg.brake_deceleration_mps2 : 0.0;
  if (ShouldCoupleLonBrake(*frame, true)) {
    decel = std::max(decel, IntelligentLonBrakeDecelMps2(
        *frame, frame->safety_codriver_model().risk_ledger.HighestSeverityEvidence(),
        LonBrakeMinDecelMps2(*frame), EgoFrontOffsetM(config), config.lon_brake,
        /*lat_search_available=*/true));
  }
  selected->deceleration_mps2 = std::min(LonSafetyMaxCmdDecelMps2(*frame),
                                        std::max(decel, squeeze_brake_mps2_));
  if (selected->deceleration_mps2 > 0.0) {
    selected->points = ApplyBrakeAlongGeometry(
        selected->points, ego.SpeedMpsOr(0.0), selected->deceleration_mps2);
  }
  selected->check.valid = true;
  selected->check.collision_free = true;
  selected->check.road_boundary_valid = option.drivable;
  selected->check.dynamics_valid = option.dynamics_valid;
  selected->check.trailer_valid = option.trailer_trajectory_valid;
  selected->check.control_reachable = true;
  selected->check.min_distance_m = option.clearance_m;
  selected->reason = trigger.continuing
      ? "elka pursuit continuation on offset lead reference"
      : "elka pursuit correction on offset lead reference";
  FillSelectedTimestamps(*frame, selected);
  stitch_ = plan.stitch;
  debug->current_target_valid = true;
  debug->sticky_target_l_m = target_l;
  debug->current_target_l_m = target_l;
  debug->selected_direction = LateralEscapeDirectionName(direction);
  debug->selected_candidate_id = candidate.candidate_id;
  debug->trajectory_point_count = selected->points.size();
  internal->set_search_fsm_mode(SearchFsmMode::SEARCH);
  // Keep the actual handback blocker/confirmation reason visible while the
  // correction rolls forward. The selected path still records its provenance.
  if (!trigger.continuing) internal->set_search_fsm_reason(selected->reason);
  FillAvoidanceFsmDebug(*internal, debug);
  elka_active_ = true;
  elka_side_ = trigger.side;
  output->steering_isvalid = false;  // Filled by TrajectoryTrackingTask.
  return true;
}

bool TrajectorySearchTask::Execute(Frame* frame, GuardianOutput* output) {
  if (!ExecuteOrdinarySelection(frame, output)) return false;
  ApplyStrongBrake(frame);
  return true;
}

void TrajectorySearchTask::ApplyStrongBrake(Frame* frame) {
  auto* selected = frame->mutable_safety_codriver_model()
                       ->action_workspace.mutable_selected_trajectory();
  selected->strong_brake = StrongBrakeDebug{};
  const auto& config = injector_->internal()->config();
  const auto& options = config.lon_brake.strong_brake;
  auto& debug = selected->strong_brake;
  debug.enabled = options.enabled;
  if (!options.enabled) return;
  debug.reason = "no_extra_forward_demand";
  const double normal_cap = LonSafetyMaxCmdDecelMps2(*frame);
  const double extended_cap = std::min(5.5, options.max_decel_mps2);
  if (!selected->valid || selected->type != ResponseTrajectoryType::BRAKE ||
      selected->deceleration_mps2 < normal_cap || extended_cap <= normal_cap ||
      !frame->ego_model().HasCapabilityLimits()) return;

  const RiskEvidence* chosen = nullptr;
  double chosen_decel = normal_cap;
  StrongBrakeDebug chosen_debug;
  for (const auto& evidence :
       frame->safety_codriver_model().risk_ledger.evidences()) {
    if (!EvidenceAtLeastImminent(evidence) || !IsForwardRiskEvidence(evidence) ||
        ForbidsBrake(evidence.suggested_action.lon_not_action) ||
        rear_collision::IsRearCollisionEvidence(frame->world_model(), evidence))
      continue;
    const auto* obstacle = FindBrakeObstacle(*frame, evidence);
    if (!obstacle) continue;
    double raw_request = 0.0;
    const double demand = ForwardLonBrakeDecelMps2(
        *frame, &evidence, 0.0, config.ego_geometry.ego_front_offset_m,
        config.lon_brake, extended_cap, &raw_request);
    if (!std::isfinite(raw_request) || raw_request <= normal_cap ||
        demand <= chosen_decel) continue;
    StrongBrakeDebug candidate;
    candidate.enabled = true;
    candidate.target_id = EvidenceTargetId(evidence);
    candidate.requested_decel_mps2 = raw_request;
    if (!CheckStrongBrakeGeometry(*frame, *obstacle, config, demand, &candidate)) {
      if (!chosen) debug = candidate;
      continue;
    }
    chosen = &evidence;
    chosen_decel = demand;
    chosen_debug = candidate;
  }
  if (!chosen) return;
  debug = chosen_debug;
  // Expensive rollout occurs once, and ONLY after all three cheap gates.
  debug.rear_checked = true;
  const auto rear = EvaluateStrongBrakingRearCollision(*frame, config, chosen_decel);
  debug.rear_valid = rear.valid;
  debug.rear_collision = rear.has_collision;
  debug.reason = !rear.valid ? "rear_unknown: " + rear.reason
                            : "rear_collision";
  if (!rear.valid || rear.has_collision) return;  // ordinary brake untouched
  debug.allowed = true;
  debug.allowed_decel_mps2 = chosen_decel;
  debug.frame_sequence_num = frame->sequence_num();
  debug.frame_time_sec = frame->timestamp_sec();
  debug.reason = "allowed";
  selected->deceleration_mps2 = chosen_decel;
  selected->points = PredictedSamplesAsResponsePath(rear.trajectory);
  selected->evidence_ids.clear();
  StampSelectedEvidence(chosen, selected);
  FillSelectedTimestamps(*frame, selected);
  selected->reason += ", conditional strong brake";
}

bool TrajectorySearchTask::ExecuteOrdinarySelection(Frame* frame, GuardianOutput* output) {
  if (!SelectTrajectory(frame, output)) {
    return false;
  }
  auto* internal = injector_->internal().get();
  auto* selected = frame->mutable_safety_codriver_model()
                       ->action_workspace.mutable_selected_trajectory();
  if (internal->search_fsm_state() != SearchFsmState::ACTIVE) return true;
  const double stop_hold_decel = internal->forward_stop_hold.holding
      ? ForwardStopHoldDecelMps2(*frame, *internal) : 0.0;
  const double hold_decel = std::min(LonSafetyMaxCmdDecelMps2(*frame),
      std::max(stop_hold_decel, squeeze_brake_mps2_));
  if (hold_decel <= geom::kEpsilon) return true;
  const bool squeeze_controls = squeeze_brake_mps2_ >= stop_hold_decel;
  RiskEvidence retained = squeeze_controls ? squeeze_brake_evidence_
                                          : internal->forward_stop_hold.evidence;
  retained.reason = squeeze_controls ? "retained squeeze separation brake"
                                     : "forward stop hold brake floor";
  // Retain target and original evidence ID, without reusing historical TTC.
  if (auto* near = std::get_if<ObstacleNearDetails>(&retained.details)) {
    near->ttc_lat_sec = 1.0e9;
  }
  if (!selected->valid || selected->type == ResponseTrajectoryType::NONE ||
      selected->type == ResponseTrajectoryType::WARNING) {
    FillIntelligentLonBrake(*frame, &retained, retained.reason, selected, 0.0,
        EgoFrontOffsetM(internal->config()), internal->config(),
        hold_decel);
    internal->set_search_fsm_mode(SearchFsmMode::BRAKE_ONLY);
  } else if (selected->deceleration_mps2 < hold_decel) {
    selected->deceleration_mps2 = hold_decel;
    selected->points = ApplyBrakeAlongGeometry(
        selected->points, frame->ego_model().SpeedMpsOr(0.0), hold_decel);
    selected->evidence_ids.clear();
    StampSelectedEvidence(&retained, selected);
    selected->reason += ", " + retained.reason;
  }
  internal->set_search_fsm_reason(selected->reason);
  FillAvoidanceFsmDebug(*internal,
                       &frame->mutable_safety_codriver_model()->lateral_escape_debug);
  return true;
}

bool TrajectorySearchTask::SelectTrajectory(Frame* frame,
                                            GuardianOutput* output) {
  if (frame == nullptr || injector_ == nullptr) {
    return false;
  }
  auto* workspace =
      &frame->mutable_safety_codriver_model()->action_workspace;
  auto* selected = workspace->mutable_selected_trajectory();
  *selected = SelectedTrajectory{};
  frame->mutable_safety_codriver_model()->lateral_escape_debug =
      LateralEscapeDebug{};

  auto* internal = injector_->internal().get();
  const auto& config = internal->config();
  const double ego_front_offset_m = EgoFrontOffsetM(config);
  // A former forward target may now contact the rear. Release only its hold;
  // unrelated front targets continue through the normal response selection.
  if (internal->forward_stop_hold.armed &&
      rear_collision::IsRearCollisionEvidence(
          frame->world_model(), internal->forward_stop_hold.evidence)) {
    internal->forward_stop_hold = SafetyInternal::ForwardStopHold{};
  }
  bool has_rear_warning = false;
  bool has_other_warning = false;
  for (const auto& evidence :
       frame->safety_codriver_model().risk_ledger.evidences()) {
    if (evidence.severity < RiskSeverity::WARNING) continue;
    if (rear_collision::IsRearCollisionEvidence(frame->world_model(), evidence)) {
      has_rear_warning = true;
    } else {
      has_other_warning = true;
    }
  }
  if (has_rear_warning && !has_other_warning &&
      !internal->forward_stop_hold.armed) {
    // Do not let a retained escape path turn an alarm-only rear contact into
    // another fallback brake or a tracking-failure brake.
    internal->clear_followed_escape_path();
    stitch_.valid = false;
    ClearTargetLSlewState();
  }
  UpdateSqueezeSeparationBrake(*frame,
      internal->search_fsm_state() == SearchFsmState::ACTIVE ||
      HasRiskAtLeastImminent(*frame));
  const auto avoidance_state = UpdateSearchFsm(
      *frame, internal, squeeze_brake_mps2_ > geom::kEpsilon);
  auto* escape_debug =
      &frame->mutable_safety_codriver_model()->lateral_escape_debug;
  escape_debug->enabled = config.lateral_escape.enabled;
  FillAvoidanceFsmDebug(*internal, escape_debug);

  // Entry requires imminent road departure. Once tracked, refresh the full
  // pursuit horizon until handback; rejected refreshes use lateral search.
  bool elka_fallback = false;
  // A live road departure that has not yet reached elka.min_confirm_frames.
  bool elka_awaiting_confirm = false;
  if (config.elka.enabled &&
      config.planning_monitor.road_departure_upgrade_enabled) {
    const auto trigger = ResolveElkaTrigger(*frame);
    // Published before any early return below so a pending confirmation is
    // visible in the debug frame.
    escape_debug->elka_confirm_count = elka_confirm_count_;
    if (trigger.armed) {
      if (!trigger.continuing) ResetElkaState();
      if (ExecuteElkaCorrection(frame, trigger, output)) {
        return true;
      }
      elka_fallback = true;
    } else {
      // Confirmation progress without an armed trigger: this frame holds a
      // qualifying departure that is still waiting for its confirmation.
      elka_awaiting_confirm = elka_confirm_count_ > 0;
    }
  }
  ResetElkaState();

  const auto elka_fallback_stitch = elka_fallback &&
      internal->followed_escape_path().valid
      ? internal->followed_escape_path().stitch : LateralEscapeQuinticStitch{};
  const bool rejected_followed_unsafe = elka_fallback &&
      internal->followed_escape_path().valid &&
      EscapePathHasImminentCollision(*frame, *internal);
  if (elka_fallback) {
    // The old path is no longer a HOLD fallback after ELKA validation fails.
    // Its start state is still available for stitching the search candidate.
    internal->clear_followed_escape_path();
  }

  if (avoidance_state != SearchFsmState::ACTIVE) {
    UpdateSqueezeSeparationBrake(*frame, false);
    if (!internal->followed_escape_path().valid) {
      ClearTargetLSlewState();
    }
    selected->reason = internal->search_fsm_reason();
    return true;
  }

  // Apply the retained stop command before the tight-curve admission branch.
  // A speed-gated risk disappearance is not a confirmed safe startup.
  if (internal->forward_stop_hold.holding && !HasRiskAtLeastImminent(*frame)) {
    RiskEvidence retained = internal->forward_stop_hold.evidence;
    // Retain the originating evidence ID for command provenance. Action does
    // not add a new collision to the per-frame risk ledger.
    retained.severity = RiskSeverity::IMMINENT;
    retained.reason = "forward_stop_hold";
    ObstacleCollisionDetails details;
    const auto& original = std::get<ObstacleCollisionDetails>(retained.details);
    details.obstacle_id = original.obstacle_id;
    details.target_id = original.target_id;
    details.obstacle_type = original.obstacle_type;
    retained.details = details;  // Do not present historical TTC as a new hit.
    const auto* evidence = &retained;
    stitch_.valid = false;
    ClearTargetLSlewState();
    internal->clear_followed_escape_path();
    internal->set_search_fsm_mode(SearchFsmMode::BRAKE_ONLY);
    const std::string reason = "forward stop hold: waiting target and planning startup clear";
    internal->set_search_fsm_reason(reason);
    FillIntelligentLonBrake(*frame, evidence, reason, selected, 0.0,
                            ego_front_offset_m, config,
                            ForwardStopHoldDecelMps2(*frame, *internal));
    FillAvoidanceFsmDebug(*internal, escape_debug);
    return true;
  }

  // An unconfirmed ELKA entry must not be answered longitudinally. The shared
  // FSM enters ACTIVE on the first IMMINENT evidence, so without this guard the
  // frame falls through to the lateral admission brake check. A road-departure
  // only ledger has no obstacle to brake for, and the invalid-kinematics
  // fallback in ForwardLonBrakeDecelMps2 then returns the full command limit
  // (5 m/s^2) instead of the lateral-only floor. Road departure is answered
  // laterally, with elka.brake_enabled off, so the correct behavior while the
  // entry is still unconfirmed is to warn and wait. Any other imminent risk
  // keeps the normal longitudinal handling below.
  if (elka_awaiting_confirm && !HasNonRoadDepartureImminentRisk(*frame)) {
    stitch_.valid = false;
    ClearTargetLSlewState();
    internal->clear_followed_escape_path();
    internal->set_search_fsm_mode(SearchFsmMode::NONE);
    const std::string reason =
        "road departure pending ELKA confirmation: warn only, no longitudinal "
        "action";
    internal->set_search_fsm_reason(reason);
    escape_debug->admission.evaluated = true;
    escape_debug->admission.allowed = false;
    escape_debug->admission.reason = reason;
    selected->reason = reason;
    FillAvoidanceFsmDebug(*internal, escape_debug);
    return true;
  }

  std::string front_brake_reason;
  if (!elka_fallback && FillContinuedForwardBrake(frame, internal, selected)) {
    stitch_.valid = false;
    ClearTargetLSlewState();
    FillAvoidanceFsmDebug(*internal, escape_debug);
    return true;
  }
  if (UpdateTightCurveBrakeOnly(*frame, internal)) {
    stitch_.valid = false;
    ClearTargetLSlewState();
    internal->clear_followed_escape_path();
    internal->set_search_fsm_mode(SearchFsmMode::BRAKE_ONLY);
    const std::string reason = "tight planning curve: brake-only radius=" +
        std::to_string(internal->tight_curve_min_radius_m) + "m";
    internal->set_search_fsm_reason(reason);
    const auto* evidence =
        frame->safety_codriver_model().risk_ledger.HighestSeverityEvidence();
    if (evidence != nullptr &&
        static_cast<int>(evidence->severity) >= static_cast<int>(RiskSeverity::IMMINENT)) {
      FillIntelligentLonBrake(*frame, evidence, reason, selected,
                              LonBrakeMinDecelMps2(*frame), ego_front_offset_m,
                              config);
    } else {
      selected->reason = "tight curve admission inhibited: no imminent risk, no forced brake";
      internal->set_search_fsm_reason(selected->reason);
    }
    FillAvoidanceFsmDebug(*internal, escape_debug);
    return true;
  }
  if (const RiskEvidence* front_brake = FindFrontBrakeOnlyEvidence(
          *frame, config, &front_brake_reason)) {
    stitch_.valid = false;
    ClearTargetLSlewState();
    internal->clear_followed_escape_path();
    internal->set_search_fsm_mode(SearchFsmMode::BRAKE_ONLY);
    internal->set_search_fsm_reason(front_brake_reason);
    FillIntelligentLonBrake(*frame, front_brake, front_brake_reason, selected,
                            LonBrakeMinDecelMps2(*frame), ego_front_offset_m,
                            config);
    FillAvoidanceFsmDebug(*internal, escape_debug);
    return true;
  }

  double admitted_brake_mps2 = -1.0;
  auto& admission = escape_debug->admission;
  admission.evaluated = true;
  if (internal->lateral_avoidance_started || elka_fallback) {
    admission.allowed = true;
    admission.reason = "continue admitted lateral response";
  } else if (HasImminentLateralCollisionOrSqueeze(*frame)) {
    admission.allowed = true;
    admission.reason = "imminent lateral collision or side risk";
  } else {
    SelectedTrajectory brake;
    FillIntelligentLonBrake(*frame, FindBrakeEvidence(*frame),
                            "lateral admission brake check", &brake,
                            LonBrakeMinDecelMps2(*frame), ego_front_offset_m,
                            config);
    admission.reason = "keep brake-only: no imminent lateral or forward risk";
    if (HasImminentForwardRisk(*frame)) {
      const auto check =
          EvaluateBrakingPathCollision(*frame, config, brake.deceleration_mps2);
      admission.brake_check_valid = check.valid;
      admission.brake_has_collision = check.has_collision;
      admission.brake_deceleration_mps2 = check.deceleration_mps2;
      admission.brake_response_time_sec = check.response_time_sec;
      admission.brake_horizon_sec = check.horizon_sec;
      admission.remaining_targets = check.targets;
      admission.allowed = check.valid && check.has_collision;
      admission.reason = check.reason;
      if (check.valid) {
        brake.points = PredictedSamplesAsResponsePath(check.trajectory);
        brake.collision_avoidable = !check.has_collision;
        FillSelectedTimestamps(*frame, &brake);
      } else {
        brake.collision_avoidable = false;
      }
      admitted_brake_mps2 = brake.deceleration_mps2;
    }
    if (!admission.allowed) {
      if (!HasRiskAtLeastImminent(*frame) &&
          FindBrakeEvidence(*frame) == nullptr) {
        internal->set_search_fsm_mode(SearchFsmMode::NONE);
        selected->reason = internal->search_fsm_reason();
        FillAvoidanceFsmDebug(*internal, escape_debug);
        return true;
      }
      stitch_.valid = false;
      ClearTargetLSlewState();
      internal->clear_followed_escape_path();
      internal->set_search_fsm_mode(SearchFsmMode::BRAKE_ONLY);
      const std::string reason =
          "lateral admission denied: " + admission.reason;
      internal->set_search_fsm_reason(reason);
      *selected = std::move(brake);
      selected->reason = reason;
      FillAvoidanceFsmDebug(*internal, escape_debug);
      return true;
    }
  }

  const auto& free_l = workspace->search_space().lateral_free_l;
  const bool followed_valid = internal->followed_escape_path().valid &&
                              !elka_fallback;
  const bool escape_still_hits =
      followed_valid && EscapePathHasImminentCollision(*frame, *internal);
  const double followed_target_l =
      FollowedEscapeTargetL(internal->followed_escape_path(), free_l);
  const bool hold_l_left_lat_search =
      followed_valid && free_l.valid &&
      !TargetLInLatSearchSpace(followed_target_l, free_l);
  const bool prefer_seed =
      followed_valid && UseStickySearchSeed(followed_target_l);
  const double search_origin_l = prefer_seed ? followed_target_l : free_l.ego_l_m;
  const auto samples = SampleShiftsFromLatSearch(
      free_l, kLatSearchShiftStepM, followed_target_l, prefer_seed);
  const bool lat_search_available = !samples.empty();
  const bool can_hold_followed =
      followed_valid && !escape_still_hits && !hold_l_left_lat_search;
  if (can_hold_followed) {
    if (FillHoldFromFollowedWithSlew(frame, selected, lat_search_available)) {
      internal->set_search_fsm_mode(SearchFsmMode::HOLD);
      return true;
    }
    stitch_.valid = false;
  }

  // ACTIVE may be waiting for boundary coverage or clear-frame confirmation.
  // That wait alone does not request another search or longitudinal braking.
  if (!followed_valid && !elka_fallback && !HasRiskAtLeastImminent(*frame) &&
      FindBrakeEvidence(*frame) == nullptr) {
    internal->set_search_fsm_mode(SearchFsmMode::NONE);
    selected->reason = internal->search_fsm_reason();
    FillAvoidanceFsmDebug(*internal, escape_debug);
    return true;
  }

  internal->set_search_fsm_mode(SearchFsmMode::SEARCH);
  if (escape_still_hits) {
    internal->set_search_fsm_reason(
        "re-search s_end l while followed escape still collides");
    stitch_ = internal->followed_escape_path().stitch;
  } else if (hold_l_left_lat_search) {
    internal->set_search_fsm_reason(
        "re-search s_end l, hold l left lat_search");
    stitch_ = internal->followed_escape_path().stitch;
  } else if (!followed_valid) {
    stitch_.valid = false;
  }

  const RiskEvidence* fallback_evidence =
      FindBrakeEvidence(*frame);
  const double path_failure_decel =
      ((followed_valid && !can_hold_followed) || rejected_followed_unsafe) &&
              fallback_evidence == nullptr
          ? LonSafetyMaxCmdDecelMps2(*frame) : -1.0;
  if (!free_l.valid) {
    if (can_hold_followed &&
        FillHoldFromFollowedWithSlew(frame, selected, lat_search_available)) {
      internal->set_search_fsm_mode(SearchFsmMode::HOLD);
      return true;
    }
    stitch_.valid = false;
    ClearTargetLSlewState();
    internal->set_search_fsm_mode(SearchFsmMode::BRAKE_ONLY);
    internal->set_search_fsm_reason(
        free_l.invalid_reason.empty()
            ? "lat_search unavailable: brake only"
            : free_l.invalid_reason + ": brake only");
    FillIntelligentLonBrake(
        *frame, fallback_evidence,
        free_l.invalid_reason.empty()
            ? "lat_search unavailable, intelligent brake"
            : free_l.invalid_reason + ", intelligent brake",
        selected, LonBrakeMinDecelMps2(*frame), ego_front_offset_m,
        config, path_failure_decel);
    FillAvoidanceFsmDebug(*internal, escape_debug);
    return true;
  }
  if (!frame->ego_model().HasTimeTrajectory()) {
    if (can_hold_followed &&
        FillHoldFromFollowedWithSlew(frame, selected, lat_search_available)) {
      internal->set_search_fsm_mode(SearchFsmMode::HOLD);
      return true;
    }
    stitch_.valid = false;
    ClearTargetLSlewState();
    internal->set_search_fsm_mode(SearchFsmMode::BRAKE_ONLY);
    internal->set_search_fsm_reason(
        "ego time trajectory unavailable: brake only");
    FillIntelligentLonBrake(*frame, fallback_evidence,
                            "ego time trajectory unavailable, intelligent brake",
                            selected, LonBrakeMinDecelMps2(*frame),
                            ego_front_offset_m, config, path_failure_decel);
    FillAvoidanceFsmDebug(*internal, escape_debug);
    return true;
  }

  if (samples.empty()) {
    if (can_hold_followed &&
        FillHoldFromFollowedWithSlew(frame, selected, lat_search_available)) {
      internal->set_search_fsm_mode(SearchFsmMode::HOLD);
      return true;
    }
    stitch_.valid = false;
    ClearTargetLSlewState();
    internal->set_search_fsm_mode(SearchFsmMode::BRAKE_ONLY);
    internal->set_search_fsm_reason(
        "lat_search_space empty: brake only");
    FillIntelligentLonBrake(*frame, fallback_evidence,
                            "lat_search_space empty, intelligent brake",
                            selected, LonBrakeMinDecelMps2(*frame),
                            ego_front_offset_m, config, path_failure_decel);
    FillAvoidanceFsmDebug(*internal, escape_debug);
    return true;
  }
  const LateralEscapeQuinticStitch prev_published_stitch =
      elka_fallback ? elka_fallback_stitch : stitch_;
  if (!SearchFirstFeasibleLatSearch(
          frame, injector_->internal()->config(), samples, search_origin_l,
          selected, &stitch_, squeeze_brake_mps2_, elka_fallback_stitch,
          admitted_brake_mps2)) {
    if (can_hold_followed &&
        FillHoldFromFollowedWithSlew(frame, selected, lat_search_available)) {
      internal->set_search_fsm_mode(SearchFsmMode::HOLD);
      selected->reason =
          "search found no feasible s_end l, keep followed escape";
      return true;
    }
    // Include the post-selection brake floor now, so Execute cannot retime an
    // already checked fallback through the legacy no-delay brake helper.
    const double stop_hold_decel =
        internal->forward_stop_hold.holding
            ? ForwardStopHoldDecelMps2(*frame, *internal)
            : 0.0;
    if (SearchAccelerationLimitedFallback(
            frame, config,
            std::min(LonSafetyMaxCmdDecelMps2(*frame),
                     std::max({admitted_brake_mps2, squeeze_brake_mps2_,
                               stop_hold_decel, path_failure_decel})),
            prev_published_stitch, internal->lateral_avoidance_started,
            selected)) {
      double prev_l = 0.0;
      const bool prev_valid = PrevCurrentTargetL(*selected, &prev_l);
      stitch_ = selected->stitch;
      CommitCurrentTargetL(frame, selected, prev_l, prev_valid,
                           selected->current_target_l_m);
      internal->set_search_fsm_mode(SearchFsmMode::SEARCH);
      internal->set_search_fsm_reason(selected->reason);
      FillAvoidanceFsmDebug(*internal, escape_debug);
      return true;
    }
    stitch_.valid = false;
    ClearTargetLSlewState();
    internal->set_search_fsm_mode(SearchFsmMode::BRAKE_ONLY);
    internal->set_search_fsm_reason(
        "no feasible offset in lat_search_space: brake only");
    FillIntelligentLonBrake(
        *frame, fallback_evidence,
        "no feasible offset in lat_search_space, intelligent brake", selected,
        LonBrakeMinDecelMps2(*frame), ego_front_offset_m, config,
        path_failure_decel);
  } else {
    if (hold_l_left_lat_search) {
      internal->set_search_fsm_reason(
          "new s_end l after lat_search changed");
    } else if (escape_still_hits) {
      internal->set_search_fsm_reason("new s_end l after re-search");
    }
    StampSelectedEvidence(fallback_evidence, selected);
    double prev_l = 0.0;
    const bool prev_valid = PrevCurrentTargetL(*selected, &prev_l);
    // Initialization and publication must use the previously issued start
    // state, not the full-target stitch just evaluated by the search.
    stitch_ = prev_published_stitch;
    const double current_l = ComputeSlewedCurrentTargetL(
        *frame, selected->sticky_target_l_m, prev_valid, prev_l);
    if (!std::isfinite(current_l)) {
      stitch_.valid = false;
      ClearTargetLSlewState();
      internal->set_search_fsm_mode(SearchFsmMode::BRAKE_ONLY);
      internal->set_search_fsm_reason(
          "no feasible heading-aligned initial target: brake only");
      FillIntelligentLonBrake(
          *frame, fallback_evidence, internal->search_fsm_reason(), selected,
          LonBrakeMinDecelMps2(*frame), ego_front_offset_m, config,
          path_failure_decel);
      FillAvoidanceFsmDebug(*internal, escape_debug);
      return true;
    }
    // Search evaluated the full sticky quintic; publish from last issued
    // current_l stitch, not the unevaluated full-jump stitch.
    RebuildSelectedPathToCurrentL(frame, selected, current_l);
    CommitCurrentTargetL(frame, selected, prev_l, prev_valid, current_l);
    ApplyLonBrakeIfNeeded(frame, selected, /*lat_search_available=*/true,
                          ego_front_offset_m, config.lon_brake,
                          squeeze_brake_mps2_, admitted_brake_mps2);
    FillSelectedTimestamps(*frame, selected);
  }
  FillAvoidanceFsmDebug(*internal, escape_debug);
  return true;
}

#ifdef SAFETY_GUARDIAN_ENABLE_TEST_HOOKS
namespace trajectory_search_test_hooks {

double SqueezeParallelTimeSecForTest(double ego_speed, double target_speed,
                                     double ahead_distance,
                                     double behind_distance,
                                     double deceleration) {
  return SqueezeParallelTimeSec(ego_speed, target_speed, ahead_distance,
                                behind_distance, deceleration);
}

ResponseTrajectoryPoint LerpPathPointForTest(
    const ResponseTrajectoryPoint& start, const ResponseTrajectoryPoint& end,
    double ratio, double s) {
  return LerpPathPoint(start, end, ratio, s);
}

ResponseTrajectoryPoint InterpolatePathAtSForTest(
    const std::vector<ResponseTrajectoryPoint>& path, double s) {
  return InterpolatePathAtS(path, s);
}

std::vector<ResponseTrajectoryPoint> ApplyBrakeAlongGeometryForTest(
    const std::vector<ResponseTrajectoryPoint>& geometry, double speed_mps,
    double deceleration_mps2) {
  return ApplyBrakeAlongGeometry(geometry, speed_mps, deceleration_mps2);
}

std::size_t SampleShiftCountForTest(const LateralFreeLSpace& free_l,
                                    double step_m, double seed_l,
                                    bool prefer_seed) {
  return SampleShiftsFromLatSearch(free_l, step_m, seed_l, prefer_seed).size();
}

bool UseStickySearchSeedForTest(double seed_l) {
  return UseStickySearchSeed(seed_l);
}

int FindLaneDepartureSeverityForTest(const Frame& frame,
                                     RiskSeverity min_severity) {
  const RiskEvidence* evidence = FindLaneDepartureEvidence(frame, min_severity);
  return evidence == nullptr ? -1 : static_cast<int>(evidence->severity);
}

}  // namespace trajectory_search_test_hooks
#endif

}  // namespace safety_guardian
}  // namespace deepway
