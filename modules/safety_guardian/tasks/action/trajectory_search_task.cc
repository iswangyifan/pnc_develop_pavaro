/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/action/trajectory_search_task.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include "common/config/safety_guardian_config.h"
#include "common/ego/ego_capability_limits.h"
#include "common/logger/logger.h"
#include "common/ego/escape_predicted_trajectory.h"
#include "common/ego/planning_path_collision.h"
#include "common/geometry/geometry2d.h"
#include "common/geometry/collision_rear_filter.h"
#include "common/geometry/prediction_obstacle_path_collision.h"
#include "common/risk/lon_brake_decel.h"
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
constexpr double kDefaultEgoHalfWidthM = 1.3;
constexpr double kMinLateralOnlyBrakeMps2 = 2.0;
constexpr double kLateralFallbackBrakeMps2 = 3.0;
constexpr double kLonSafetyMinCmdDecelMps2 = 1.0;
constexpr double kLonSafetyMaxCmdDecelFallbackMps2 = 5.0;

double LonSafetyMaxCmdDecelMps2(const Frame& frame) {
  if (frame.ego_model().HasCapabilityLimits()) {
    return MaxBrakeDecelMagnitudeMps2(frame.ego_model().CapabilityLimits(),
                                      kLonSafetyMaxCmdDecelFallbackMps2);
  }
  return kLonSafetyMaxCmdDecelFallbackMps2;
}

struct LateralShiftSample {
  int direction = 0;
  double shift_m = 0.0;
  double target_l_m = 0.0;
};

constexpr double kStickySeedAbsMinM = 0.05;

// ELKA: re-seed the slew command when the resolved reference changes.  The
// command is a per-activation quantity measured against one reference; the
// first-point move threshold detects a different lane / switched source, and
// the deadband ignores near-zero offsets when comparing signs.
constexpr double kElkaRefReseedShiftM = 0.5;
constexpr double kElkaRefReseedDeadbandM = 0.05;

const char* SeverityName(RiskSeverity severity) {
  switch (severity) {
    case RiskSeverity::WARNING:
      return "WARNING";
    case RiskSeverity::IMMINENT:
      return "IMMINENT";
    case RiskSeverity::CRITICAL:
      return "CRITICAL";
    case RiskSeverity::NONE:
    default:
      return "NONE";
  }
}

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

// Returns true when an obstacle-related risk ≥ IMMINENT is present.
bool HasActiveCollisionRisk(const Frame& frame) {
  for (const auto& evidence :
       frame.safety_codriver_model().risk_ledger.evidences()) {
    if (IsObstacleRiskType(evidence.type) &&
        static_cast<int>(evidence.severity) >=
            static_cast<int>(RiskSeverity::IMMINENT)) {
      return true;
    }
  }
  return false;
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
    case RiskType::POTENTIAL_CUT_IN:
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

// C8: BRAKE_ONLY → SEARCH only for side body collision or SIDE_SQUEEZE.
bool HasImminentLateralCollisionOrSqueeze(const Frame& frame) {
  for (const auto& evidence :
       frame.safety_codriver_model().risk_ledger.evidences()) {
    if (!EvidenceAtLeastImminent(evidence)) {
      continue;
    }
    if (evidence.type == RiskType::SIDE_SQUEEZE) {
      return true;
    }
    const auto* collision =
        std::get_if<ObstacleCollisionDetails>(&evidence.details);
    if (collision != nullptr &&
        (collision->direction == RiskDirection::LEFT ||
         collision->direction == RiskDirection::RIGHT)) {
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

double ClampLonSafetyBrakeDecelMps2(const Frame& frame, double decel,
                                    double min_decel_mps2) {
  if (std::isfinite(min_decel_mps2) && min_decel_mps2 > 0.0) {
    decel = std::max(decel, min_decel_mps2);
  }
  const double max_cmd = LonSafetyMaxCmdDecelMps2(frame);
  decel = std::min(max_cmd, std::max(kLonSafetyMinCmdDecelMps2, decel));
  return std::max(0.0, decel);
}

// Avoidance command (positive m/s^2): a_req = (a_kin - a_lead) * decel_gain,
// then clamp [1, |ego_capability_limits.max_brake_deceleration_mps2|].
// Same a_req as S-DECEL grade (unclamped).
double ForwardLonBrakeDecelMps2(const Frame& frame,
                                 const RiskEvidence* evidence,
                                 double min_decel_mps2,
                                 double ego_front_offset_m,
                                 const LonBrakeConfig& lon_brake) {
  const double ego_speed = std::max(0.0, frame.ego_model().SpeedMpsOr(0.0));
  const double max_cmd = LonSafetyMaxCmdDecelMps2(frame);
  if (evidence == nullptr) {
    return ClampLonSafetyBrakeDecelMps2(frame, max_cmd, min_decel_mps2);
  }
  uint32_t obstacle_id = 0;
  if (const auto* collision =
          std::get_if<ObstacleCollisionDetails>(&evidence->details)) {
    obstacle_id = collision->obstacle_id;
  } else if (const auto* near =
                 std::get_if<ObstacleNearDetails>(&evidence->details)) {
    obstacle_id = near->obstacle_id;
  }
  const WorldModelObstacle* obstacle =
      FindWorldObstacleById(frame, obstacle_id);
  double gap_m = EvidenceLongitudinalDistanceM(*evidence);
  WorldModelObstacle fallback_obstacle;
  if (obstacle != nullptr) {
    gap_m = FrontHardBrakeGapM(*obstacle, ego_front_offset_m);
  }
  const EgoState ego = frame.ego_model().HasState()
      ? frame.ego_model().State() : EgoState{};
  const LonBrakeKinematics kin = ComputeObstacleLonBrakeKinematics(
      ego, ego_speed, obstacle != nullptr ? *obstacle : fallback_obstacle, gap_m,
      lon_brake.safety_dist_speed_kph, lon_brake.safety_dist_m,
      lon_brake.decel_gain, lon_brake.response_time_sec);
  if (!kin.valid) {
    return ClampLonSafetyBrakeDecelMps2(frame, max_cmd, min_decel_mps2);
  }

  double decel = max_cmd;
  if (!(kin.s_brake_at_min && ego_speed > 1.0)) {
    decel = kin.a_req_mps2;
  }
  if (!std::isfinite(decel) || decel <= 0.0) {
    decel = max_cmd;
  }
  return ClampLonSafetyBrakeDecelMps2(frame, decel, min_decel_mps2);
}

double IntelligentLonBrakeDecelMps2(const Frame& frame,
                                    const RiskEvidence* evidence,
                                    double min_decel_mps2,
                                    double ego_front_offset_m,
                                    const LonBrakeConfig& lon_brake,
                                    bool lat_search_available = false) {
  // Preserve the existing response for risks outside obstacle avoidance.
  if (evidence == nullptr ||
      (!IsForwardRiskEvidence(*evidence) && !IsLateralRiskEvidence(*evidence))) {
    return ForwardLonBrakeDecelMps2(frame, evidence, min_decel_mps2,
                                   ego_front_offset_m, lon_brake);
  }

  bool has_forward = false;
  bool has_lateral = IsLateralRiskEvidence(*evidence);
  double decel = 0.0;
  for (const auto& candidate :
       frame.safety_codriver_model().risk_ledger.evidences()) {
    if (!EvidenceAtLeastImminent(candidate)) {
      continue;
    }
    has_lateral = has_lateral || IsLateralRiskEvidence(candidate);
    if (IsForwardRiskEvidence(candidate)) {
      has_forward = true;
      decel = std::max(decel, ForwardLonBrakeDecelMps2(
          frame, &candidate, min_decel_mps2, ego_front_offset_m, lon_brake));
    }
  }
  if (has_lateral && !lat_search_available) {
    // A side-by-side negative front gap does not mean maximum braking.
    decel = std::max(decel, kLateralFallbackBrakeMps2);
  }
  if (has_forward || has_lateral) {
    return ClampLonSafetyBrakeDecelMps2(frame, decel, min_decel_mps2);
  }
  // A retained front WARNING in BRAKE_ONLY keeps its original calculation.
  return ForwardLonBrakeDecelMps2(frame, evidence, min_decel_mps2,
                                 ego_front_offset_m, lon_brake);
}

double LonBrakeMinDecelMps2(const Frame& frame) {
  return HasImminentForwardRisk(frame) ? 0.0 : kMinLateralOnlyBrakeMps2;
}

void FillIntelligentLonBrake(const Frame& frame, const RiskEvidence* evidence,
                             const std::string& reason,
                             SelectedTrajectory* selected,
                             double min_decel_mps2, double ego_front_offset_m,
                             const LonBrakeConfig& lon_brake,
                             double fixed_decel_mps2 = -1.0) {
  const double speed = std::max(0.0, frame.ego_model().SpeedMpsOr(0.0));
  const double decel = fixed_decel_mps2 > 0.0
      ? std::min(LonSafetyMaxCmdDecelMps2(frame), fixed_decel_mps2)
      : IntelligentLonBrakeDecelMps2(
          frame, evidence, min_decel_mps2, ego_front_offset_m, lon_brake);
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
                           bool lat_search_available,
                           double ego_front_offset_m,
                           const LonBrakeConfig& lon_brake,
                           double separation_brake_mps2 = 0.0) {
  if (frame == nullptr || selected == nullptr || !selected->valid ||
      (!ShouldCoupleLonBrake(*frame, lat_search_available) &&
       separation_brake_mps2 <= 0.0)) {
    return;
  }
  const auto* evidence = frame->safety_codriver_model()
                             .risk_ledger.HighestSeverityEvidence();
  const double speed = std::max(0.0, frame->ego_model().SpeedMpsOr(0.0));
  const double existing_decel = ShouldCoupleLonBrake(*frame, lat_search_available)
      ? IntelligentLonBrakeDecelMps2(*frame, evidence,
          LonBrakeMinDecelMps2(*frame), ego_front_offset_m, lon_brake,
          lat_search_available)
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

bool SearchFirstFeasibleLatSearch(Frame* frame,
                                  const SafetyGuardianConfig& config,
                                  const std::vector<LateralShiftSample>& samples,
                                  double search_origin_l,
                                  SelectedTrajectory* selected,
                                  LateralEscapeQuinticStitch* stitch,
                                  double separation_brake_mps2) {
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
  const auto obstacles = FilterLateralEscapeObstaclePolygonsForSearch(
      CollectLateralEscapeObstaclePolygons(frame->world_model(), config),
      trajectory, config.lateral_escape, config.ego_geometry);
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
        deadline, side_debug, LateralEscapeQuinticStitch{},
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
      const double existing_decel = ShouldCoupleLonBrake(*frame, true)
          ? IntelligentLonBrakeDecelMps2(*frame, evidence,
              LonBrakeMinDecelMps2(*frame), EgoFrontOffsetM(config),
              config.lon_brake, /*lat_search_available=*/true) : 0.0;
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

// Convert a lane-line polyline (x/y only, no heading) into a trajectory path.
// Heading comes from the segment direction and curvature from the heading
// change, so the tracking feed-forward stays sane.  Points that are not
// finite or that collapse onto the previous point are dropped.
std::vector<WorldModelTrajectoryPoint> LanePolylineToPath(
    const std::vector<WorldModelLanePoint>& points) {
  std::vector<WorldModelTrajectoryPoint> path;
  path.reserve(points.size());
  for (std::size_t i = 0; i < points.size(); ++i) {
    if (!geom::IsFinite(points[i].x) || !geom::IsFinite(points[i].y)) {
      continue;
    }
    WorldModelTrajectoryPoint out;
    out.x = points[i].x;
    out.y = points[i].y;
    if (path.empty()) {
      // Seed the first heading from the outgoing segment when available.
      if (i + 1 < points.size() && geom::IsFinite(points[i + 1].x) &&
          geom::IsFinite(points[i + 1].y)) {
        out.theta = std::atan2(points[i + 1].y - out.y,
                               points[i + 1].x - out.x);
      }
      out.s = 0.0;
    } else {
      const auto& prev = path.back();
      const double dx = out.x - prev.x;
      const double dy = out.y - prev.y;
      const double ds = std::hypot(dx, dy);
      if (ds <= geom::kEpsilon) {
        continue;
      }
      out.theta = std::atan2(dy, dx);
      out.s = prev.s + ds;
    }
    path.emplace_back(out);
  }
  // Central-difference curvature; endpoints keep kappa = 0.
  for (std::size_t i = 1; i + 1 < path.size(); ++i) {
    const double ds = path[i + 1].s - path[i - 1].s;
    if (ds > geom::kEpsilon) {
      path[i].kappa = geom::NormalizeAngle(path[i + 1].theta -
                                           path[i - 1].theta) /
                      ds;
    }
  }
  return path;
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
  squeeze_target_valid_ = false;
  squeeze_separated_frames_ = 0;
  squeeze_brake_mps2_ = 0.0;
  squeeze_brake_timestamp_sec_ = -1.0;
}

void TrajectorySearchTask::UpdateSqueezeSeparationBrake(
    const Frame& frame, bool active) {
  const double dt = squeeze_brake_timestamp_sec_ >= 0.0
      ? std::clamp(frame.timestamp_sec() - squeeze_brake_timestamp_sec_, 0.0, 0.2)
      : 0.0;
  squeeze_brake_timestamp_sec_ = frame.timestamp_sec();
  if (!active) {
    squeeze_target_valid_ = false;
    squeeze_separated_frames_ = 0;
    squeeze_brake_mps2_ = 0.0;
    return;
  }
  const auto& obstacles = frame.world_model().processed_prediction_obstacles;
  const auto& ego = frame.ego_model().State();
  if (!squeeze_target_valid_) {
    for (const auto& evidence :
         frame.safety_codriver_model().risk_ledger.evidences()) {
      if (evidence.type != RiskType::SIDE_SQUEEZE ||
          evidence.severity < RiskSeverity::IMMINENT) continue;
      const auto* near = std::get_if<ObstacleNearDetails>(&evidence.details);
      if (near == nullptr) continue;
      const auto target = std::find_if(obstacles.begin(), obstacles.end(),
          [&](const WorldModelObstacle& obstacle) {
            return obstacle.id == near->obstacle_id;
          });
      if (target == obstacles.end() || !ego.valid ||
          std::cos(target->heading) < std::cos(M_PI / 6.0)) continue;
      const double half = ObstacleLongitudinalHalfExtentM(
          target->heading, target->length, target->width);
      if (!(target->x > 0.0 && target->x + half >
            EgoFrontOffsetM(injector_->internal()->config()))) continue;
      squeeze_target_id_ = target->id;
      squeeze_target_valid_ = true;
      squeeze_brake_mps2_ = 3.0;
      break;
    }
  }
  if (!squeeze_target_valid_) return;
  const auto target = std::find_if(obstacles.begin(), obstacles.end(),
      [&](const WorldModelObstacle& obstacle) {
        return obstacle.id == squeeze_target_id_;
      });
  if (target == obstacles.end()) {
    // A missing measurement does not prove longitudinal separation.
    squeeze_separated_frames_ = 0;
    return;
  }
  const auto& config = injector_->internal()->config();
  const double current_half = ObstacleLongitudinalHalfExtentM(
      target->heading, target->length, target->width);
  if (!(target->x > 0.0 &&
        target->x + current_half > EgoFrontOffsetM(config))) {
    squeeze_target_valid_ = false;
    squeeze_separated_frames_ = 0;
    squeeze_brake_mps2_ = 0.0;
    return;
  }
  const bool trailer = frame.ego_model().HasChassis() &&
                       frame.ego_model().Chassis().trailer_jointed;
  const double rear = collision_rear_filter::ActiveRearLongitudinalX(
      trailer, config.ego_geometry.trailer, config.ego_geometry.ego_rear_offset_m);
  const double half = ObstacleLongitudinalHalfExtentM(
      target->heading, target->length, target->width);
  const double gap = std::max(target->x - half - EgoFrontOffsetM(config),
                              rear - (target->x + half));
  if (std::isfinite(gap) && gap >= 3.5) {
    ++squeeze_separated_frames_;
    if (squeeze_separated_frames_ >= 2) {
      squeeze_brake_mps2_ = std::max(0.0, squeeze_brake_mps2_ - 2.0 * dt);
    }
  } else {
    squeeze_separated_frames_ = 0;
    squeeze_brake_mps2_ = 3.0;
  }
}

void TrajectorySearchTask::ClearTargetLSlewState() {
  current_target_valid_ = false;
  current_target_l_m_ = 0.0;
  has_slew_timestamp_ = false;
  last_slew_timestamp_sec_ = 0.0;
}

void TrajectorySearchTask::ResetElkaState() {
  elka_active_ = false;
  elka_start_valid_ = false;
  elka_start_timestamp_sec_ = 0.0;
  elka_has_last_timestamp_ = false;
  elka_last_timestamp_sec_ = 0.0;
  elka_target_l_valid_ = false;
  elka_target_l_m_ = 0.0;
  elka_slew_rate_mps_ = 0.0;
  elka_ref_valid_ = false;
  elka_ref_source_.clear();
  elka_ref_first_x_ = 0.0;
  elka_ref_first_y_ = 0.0;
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
  double prev_l = 0.0;
  const bool prev_valid = PrevCurrentTargetL(*selected, &prev_l);
  const double target_l =
      FollowedEscapeTargetL(internal->followed_escape_path(), free_l);
  const double current_l =
      ComputeSlewedCurrentTargetL(*frame, target_l, prev_valid, prev_l);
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

// Slew-limited lateral-offset command for ELKA, using a trapezoidal
// (rate + acceleration limited) profile. The command starts at ego_l on the
// first frame and moves toward elka.target_l_offset_m with:
//   - rate cap  : |dl/dt|            <= elka.target_l_slew_mps
//   - accel cap : |d(dl/dt)/dt|      <= elka.max_lateral_accel_mps2
// The square-root term sqrt(2*a*|err|) is the fastest velocity that can still
// decelerate to a stop at the target within the acceleration limit.
double TrajectorySearchTask::AdvanceElkaTargetL(const Frame& frame,
                                                double ego_l,
                                                bool ego_l_valid) {
  const auto& cfg = injector_->internal()->config().elka;

  const double dt = TargetLSlewDtSec(frame.timestamp_sec(),
                                     elka_last_timestamp_sec_,
                                     elka_has_last_timestamp_);

  if (!elka_target_l_valid_) {
    // Start the command exactly where the vehicle currently is (relative to
    // the lane centerline), so the correction ramps in without a step /
    // steering jerk. Fall back to the target offset when the offset is
    // unavailable so we still slew rather than emitting a zero command.
    elka_target_l_m_ = ego_l_valid ? ego_l : cfg.target_l_offset_m;
    elka_slew_rate_mps_ = 0.0;
    elka_target_l_valid_ = true;
  }

  const double err = cfg.target_l_offset_m - elka_target_l_m_;
  const double v_max = std::fabs(cfg.target_l_slew_mps);
  const double a_max = std::fabs(cfg.max_lateral_accel_mps2);

  if (v_max <= geometry::kEpsilon || std::fabs(err) <= geometry::kEpsilon) {
    elka_target_l_m_ = cfg.target_l_offset_m;
    elka_slew_rate_mps_ = 0.0;
    return elka_target_l_m_;
  }

  double v_desired = v_max;
  if (a_max > geometry::kEpsilon) {
    v_desired = std::min(v_max, std::sqrt(2.0 * a_max * std::fabs(err)));
    const double dv = geometry::Clamp(v_desired - elka_slew_rate_mps_,
                                      -a_max * dt, a_max * dt);
    elka_slew_rate_mps_ = std::max(0.0, elka_slew_rate_mps_ + dv);
  } else {
    elka_slew_rate_mps_ = v_desired;
  }

  const double step = std::min(elka_slew_rate_mps_ * dt, std::fabs(err));
  elka_target_l_m_ += (err > 0.0 ? step : -step);
  return elka_target_l_m_;
}

bool TrajectorySearchTask::ResolveElkaReferencePath(
    const Frame& frame, std::vector<WorldModelTrajectoryPoint>* path,
    std::string* source_name) const {
  if (path == nullptr || source_name == nullptr || injector_ == nullptr) {
    return false;
  }
  const auto& ego = frame.ego_model();
  const bool fallback = injector_->internal()->config().elka.centerline_fallback;

  // 1) EM lane centreline.  The only source that is a true lane centreline,
  //    so the measured offset really reflects lateral drift.
  if (ego.HasEgoLaneCenterlineTrajectory() &&
      ego.EgoLaneCenterlineTrajectory().size() >= 2U) {
    *path = ego.EgoLaneCenterlineTrajectory();
    *source_name = "em_lane";
    return true;
  }
  if (!fallback) {
    return false;
  }

  // 2) LEAD reference line (/pnc/ref_lines, vehicle frame).  It is the lane
  //    the platoon is following, so it is a usable lane proxy when the
  //    perception lane centreline is missing.  Its offset from the ego is
  //    non-trivial, so ELKA still detects the departure.
  if (frame.world_model().HasLeadReferenceLine()) {
    auto candidate =
        LanePolylineToPath(frame.world_model().QueryLeadReferenceLine().points);
    if (candidate.size() >= 2U) {
      *path = std::move(candidate);
      *source_name = "lead_reference";
      return true;
    }
  }

  // 3) Planning path.  Weakest proxy: it starts at the ego pose, so the
  //    measured offset degenerates towards zero.  Still useful because an
  //    active ELKA short-circuits SearchFSM, which would otherwise steer
  //    toward the road edge.  Use the UNADJUSTED planning trajectory so an
  //    active escape path cannot become its own reference.
  auto planning =
      ego.planning_ego_predicted_trajectory.PathPointsAsTrajectory();
  if (planning.size() >= 2U) {
    *path = std::move(planning);
    *source_name = "planning";
    return true;
  }
  return false;
}

TrajectorySearchTask::ElkaTrigger TrajectorySearchTask::ResolveElkaTrigger(
    const Frame& frame) {
  ElkaTrigger trigger;
  if (injector_ == nullptr || injector_->internal() == nullptr) {
    return trigger;
  }
  const auto& cfg = injector_->internal()->config().elka;
  const RiskEvidence* evidence =
      FindLaneDepartureEvidence(frame, cfg.min_severity);
  const double now_sec = frame.timestamp_sec();
  if (evidence != nullptr) {
    trigger.armed = true;
    trigger.severity = evidence->severity;
    trigger.source_type = evidence->type;
    if (const auto* planning =
            std::get_if<EgoPlanningDetails>(&evidence->details)) {
      trigger.side = planning->side;
      if (planning->metric_name == "predicted_road_boundary_exceed_ttc_sec" &&
          std::isfinite(planning->metric_value)) {
        trigger.predicted_ttc_sec = planning->metric_value;
        trigger.has_predicted_ttc = true;
      }
    }
    // (Re)arm the exit hold and cache the payload for a possible dip.
    elka_hold_valid_ = true;
    elka_hold_until_sec_ = now_sec + std::max(0.0, cfg.evidence_hold_sec);
    elka_hold_trigger_ = trigger;
    return trigger;
  }
  // Evidence dropped below min_severity this frame.  Stay armed inside the
  // hold window, reusing the cached payload, so a one-frame predicted-TTC
  // oscillation around the threshold cannot toggle ELKA off.
  if (elka_hold_valid_ && now_sec < elka_hold_until_sec_) {
    trigger = elka_hold_trigger_;
    trigger.armed = true;
    return trigger;
  }
  elka_hold_valid_ = false;
  return trigger;
}

bool TrajectorySearchTask::ExecuteElkaCorrection(
    Frame* frame, const ElkaTrigger& trigger, GuardianOutput* output) {
  if (frame == nullptr || output == nullptr) {
    return false;
  }
  const auto& elka_config = injector_->internal()->config().elka;
  const auto& ego = frame->ego_model();

  // The trigger (side / severity / source / TTC) is resolved and debounced by
  // the caller, so it is already armed here.
  const std::string side = trigger.side.empty() ? "unknown" : trigger.side;
  const double predicted_ttc_sec = trigger.predicted_ttc_sec;
  const bool has_predicted_ttc = trigger.has_predicted_ttc;
  const bool departing_left = (side == "left");

  // Resolve the reference path to correct towards.  Preferred source is the
  // EM lane centreline; when it is missing we fall back (elka.centerline_
  // fallback) to the LEAD reference line / planning path instead of
  // surrendering.  Surrendering would hand control back to SearchFSM, which
  // searches only for an obstacle-free lateral position and is blind to road
  // boundaries, so it may steer toward the road edge.
  std::vector<WorldModelTrajectoryPoint> centerline;
  std::string centerline_source;
  if (!ResolveElkaReferencePath(*frame, &centerline, &centerline_source)) {
    AWARN << "ELKA: no reference path available "
          << "(em_lane/lead_reference/planning)";
    ResetElkaState();
    return false;
  }

  // ELKA corrects the vehicle back onto the LANE CENTERLINE, so the
  // completion test (and the slew seed) must use the ego's lateral offset
  // w.r.t. the lane centerline (positive = ego left of centerline). Do NOT
  // use free_l.ego_l_m here: it is measured against the lead-vehicle
  // reference line and degenerates to 0.0 when no lead reference exists,
  // which falsely reports "correction complete" on the very first frame.
  double ego_l = elka_config.target_l_offset_m;
  double centerline_heading_error_rad = 0.0;
  const bool ego_l_valid = ComputePathTrackingError(
      ego, centerline, &ego_l, &centerline_heading_error_rad);

  // ── Reference-change guard ──
  // elka_target_l_m_ is a per-activation slew command seeded from ego_l
  // measured against the reference path.  ResolveElkaReferencePath() may
  // resolve a DIFFERENT reference on any frame (source switch, or another EM
  // lane selected), but the command is only re-seeded when ELKA resets.  A
  // command measured against the old reference then gets applied to the new
  // one, building the correction path on the wrong side of the vehicle
  // (observed: 3.2 m cross-track and a hard steer toward the road edge).
  // Re-seed from the current ego_l whenever the reference changed, or when the
  // command sign no longer matches the measured offset.
  if (!ego_l_valid) {
    // The offset cannot be measured against this reference: never carry over a
    // command that belongs to another reference.
    elka_target_l_valid_ = false;
    elka_ref_valid_ = false;
  } else {
    const double ref_x =
        std::isfinite(centerline.front().x) ? centerline.front().x : 0.0;
    const double ref_y =
        std::isfinite(centerline.front().y) ? centerline.front().y : 0.0;
    const bool source_changed =
        elka_ref_valid_ && centerline_source != elka_ref_source_;
    const bool geometry_changed =
        elka_ref_valid_ &&
        std::hypot(ref_x - elka_ref_first_x_, ref_y - elka_ref_first_y_) >
            kElkaRefReseedShiftM;
    const bool sign_flipped =
        elka_target_l_valid_ &&
        std::fabs(ego_l) > kElkaRefReseedDeadbandM &&
        std::fabs(elka_target_l_m_) > kElkaRefReseedDeadbandM &&
        (ego_l > 0.0) != (elka_target_l_m_ > 0.0);
    if (elka_target_l_valid_ &&
        (source_changed || geometry_changed || sign_flipped)) {
      AWARN << "ELKA: reference changed mid-activation, re-seeding lateral "
            << "command (source=" << centerline_source << " ego_l=" << ego_l
            << " stale_target_l=" << elka_target_l_m_ << ")";
      elka_target_l_valid_ = false;
      elka_slew_rate_mps_ = 0.0;
    }
    elka_ref_valid_ = true;
    elka_ref_source_ = centerline_source;
    elka_ref_first_x_ = ref_x;
    elka_ref_first_y_ = ref_y;
  }

  const double now_sec = frame->timestamp_sec();

  // First frame of a new activation: arm the timeout timer.
  if (!elka_active_) {
    elka_start_timestamp_sec_ = now_sec;
    elka_start_valid_ = true;
  }

  // ── Exit 1: timeout (elka.max_active_sec) ──
  if (elka_active_ && elka_start_valid_ &&
      now_sec - elka_start_timestamp_sec_ > elka_config.max_active_sec) {
    AINFO << "ELKA exit: max_active_sec exceeded";
    ResetElkaState();
    return false;
  }

  // ── Exit 2: correction complete (elka.completion_l_threshold_m) ──
  // Both the vehicle (relative to the reference path) and the slew command
  // must be within the threshold of the target lateral offset before ELKA is
  // considered done. When the centerline offset is unavailable we never
  // declare completion (safety: keep correcting until the timeout instead of
  // dropping out of ELKA on a bogus zero offset).
  // NOTE: this fires on the second frame whenever the vehicle already sits
  // within the threshold of the reference, which is often exactly the
  // road-departure case ELKA is meant to hold.  Setting
  // elka.exit_on_completion = false keeps ELKA correcting until the
  // departure evidence clears (the caller resets ELKA when the evidence
  // disappears) or max_active_sec hits.
  if (elka_config.exit_on_completion && elka_active_ && ego_l_valid &&
      std::fabs(ego_l - elka_config.target_l_offset_m) <
          elka_config.completion_l_threshold_m &&
      std::fabs(elka_target_l_m_ - elka_config.target_l_offset_m) <
          elka_config.completion_l_threshold_m) {
    AINFO << "ELKA exit: correction complete, ego_l=" << ego_l;
    ResetElkaState();
    return false;
  }

  // ── Slew-limited lateral-offset command ──
  const double prev_target_l = elka_target_l_m_;
  const bool prev_target_valid = elka_target_l_valid_;
  const double target_l = AdvanceElkaTargetL(*frame, ego_l, ego_l_valid);
  elka_last_timestamp_sec_ = now_sec;
  elka_has_last_timestamp_ = true;
  const double target_dl = prev_target_valid ? target_l - prev_target_l : 0.0;

  // Build SelectedTrajectory by laterally shifting the lane centerline by the
  // slewed offset.  The Stanley controller computes the cross-track error
  // (ego_l - target_l) and steers back naturally; as target_l -> 0 the path
  // becomes the true lane centerline, so the correction is gentle.
  auto* workspace = &frame->mutable_safety_codriver_model()->action_workspace;
  auto* selected = workspace->mutable_selected_trajectory();
  *selected = SelectedTrajectory{};

  selected->valid = true;
  selected->type = departing_left ? ResponseTrajectoryType::LATERAL_RIGHT
                                  : ResponseTrajectoryType::LATERAL_LEFT;
  selected->direction = departing_left ? -1 : 1;
  selected->sticky_target_valid = true;
  selected->sticky_target_l_m = elka_config.target_l_offset_m;
  selected->current_target_valid = true;
  selected->current_target_l_m = target_l;
  selected->current_target_dl_m = target_dl;
  selected->lateral_shift_m = std::fabs(target_l - ego_l);
  selected->severity = trigger.severity;
  selected->source = trigger.source_type;
  selected->target_id = "lane_centerline:" + centerline_source;
  selected->deceleration_mps2 =
      elka_config.brake_enabled ? elka_config.brake_deceleration_mps2 : 0.0;

  selected->points.reserve(centerline.size());
  double cumulative_s = 0.0;
  for (std::size_t i = 0; i < centerline.size(); ++i) {
    const auto& pt = centerline[i];
    // Shift sideways by the commanded offset along the local left normal.
    const double nx = -std::sin(pt.theta);
    const double ny = std::cos(pt.theta);
    ResponseTrajectoryPoint rp;
    rp.x = pt.x + target_l * nx;
    rp.y = pt.y + target_l * ny;
    rp.theta = pt.theta;
    rp.s = (i == 0) ? 0.0 : cumulative_s;
    rp.curvature = pt.kappa;
    rp.v = pt.v;
    rp.relative_time = pt.relative_time;
    rp.dynamics_valid = true;
    selected->points.emplace_back(rp);
    if (i > 0) {
      const double dx = pt.x - centerline[i - 1].x;
      const double dy = pt.y - centerline[i - 1].y;
      cumulative_s += std::hypot(dx, dy);
    }
  }

  // Same timestamp bookkeeping as the HOLD / SEARCH branches so the debug
  // frame carries a real trajectory_id / horizon instead of zeros.
  FillSelectedTimestamps(*frame, selected);

  stitch_ = {};

  auto* debug = &frame->mutable_safety_codriver_model()->lateral_escape_debug;
  debug->current_target_valid = true;
  debug->sticky_target_l_m = elka_config.target_l_offset_m;
  debug->current_target_l_m = target_l;
  debug->current_target_dl_m = target_dl;

  output->steering_isvalid = false;  // Filled by TrajectoryTrackingTask.
  output->decelerate_isvalid = selected->deceleration_mps2 > 0.1;
  output->decelerate = selected->deceleration_mps2;
  output->risk_severity = trigger.severity;
  output->risk_source = trigger.source_type;
  output->state = GuardianState::CONSTRAIN;
  output->reason =
      "elka_correction[" + centerline_source + "]: departing " + side +
      ", target_l=" + std::to_string(target_l);

  elka_active_ = true;
  AINFO << "ELKA active: " << output->reason
        << " severity=" << SeverityName(trigger.severity)
        << " source=" << centerline_source
        << " trigger_t=" << now_sec;
  if (has_predicted_ttc) {
    AINFO << "ELKA predicted road-boundary collision: side=" << side
          << " ttc=" << predicted_ttc_sec
          << "s collision_t=" << (now_sec + predicted_ttc_sec) << "s";
  }
  return true;
}

bool TrajectorySearchTask::Execute(Frame* frame, GuardianOutput* output) {
  if (!SelectTrajectory(frame, output)) {
    return false;
  }
  auto* internal = injector_->internal().get();
  auto* selected = frame->mutable_safety_codriver_model()
                       ->action_workspace.mutable_selected_trajectory();
  if (!internal->forward_stop_hold.holding || !selected->valid ||
      selected->type == ResponseTrajectoryType::NONE ||
      selected->type == ResponseTrajectoryType::WARNING) {
    return true;
  }
  // Reappearing risk may select intelligent braking in any search branch.
  // Keep the stop-hold floor while retaining stronger avoidance commands.
  const double hold_decel = std::min(
      LonSafetyMaxCmdDecelMps2(*frame),
      internal->config().lon_brake.stop_hold_decel_mps2);
  if (selected->deceleration_mps2 < hold_decel) {
    selected->deceleration_mps2 = hold_decel;
    selected->points = ApplyBrakeAlongGeometry(
        selected->points, frame->ego_model().SpeedMpsOr(0.0), hold_decel);
    selected->reason += ", forward stop hold brake floor";
    internal->set_search_fsm_reason(selected->reason);
    FillAvoidanceFsmDebug(*internal,
                         &frame->mutable_safety_codriver_model()
                              ->lateral_escape_debug);
  }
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
  const auto avoidance_state = UpdateSearchFsm(*frame, internal);
  UpdateSqueezeSeparationBrake(*frame,
                               avoidance_state == SearchFsmState::ACTIVE);
  auto* escape_debug =
      &frame->mutable_safety_codriver_model()->lateral_escape_debug;
  escape_debug->enabled = config.lateral_escape.enabled;
  FillAvoidanceFsmDebug(*internal, escape_debug);

  // ── [Step 0.5] ELKA branch (Emergency Lane Keeping Assist) ──
  // When lane departure evidence (EGO_ROAD_DEPARTURE) exists, execute a
  // gentle correction back toward the lane centerline.  ELKA takes priority
  // over the obstacle-avoidance SearchFSM because:
  //   (a) SearchFSM searches in lat_search_space and may steer INTO the
  //       road boundary when obstacles occupy the opposite side.
  //   (b) ELKA directly follows the lane centerline trajectory, which
  //       always steers back toward the centre (away from the boundary).
  // ELKA runs regardless of SearchFSM state — if SearchFSM went ACTIVE
  // due to EGO_ROAD_DEPARTURE, it is forced back to IDLE.
  //
  // NOTE (v3.5): ELKA has NO speed gate and NO turn-signal gate.
  //   - Trigger is independent of vehicle speed.
  //   - The turn-signal is intentionally ignored; road-boundary departure
  //     (curb / guardrail / freespace edge) is a physical hazard regardless
  //     of driver intent.  Double-yellow / solid-line crossing is left to
  //     the main lane-keeping function and is NOT handled here (ELKA does
  //     not consume EGO_CROSSLANE).
  // ELKA trigger is debounced (elka.evidence_hold_sec): once the road-departure
  // evidence has reached min_severity, ELKA stays armed for the hold window
  // even if the evidence momentarily drops below it again.  This prevents a
  // predicted-TTC oscillation around the severity threshold from toggling ELKA
  // off while SearchFSM (which does not treat EGO_ROAD_DEPARTURE as a
  // lateral-steering risk) has not yet taken over.
  ElkaTrigger elka_trigger;
  bool elka_run = false;
  if (config.elka.enabled &&
      config.planning_monitor.road_departure_upgrade_enabled) {
    elka_trigger = ResolveElkaTrigger(*frame);
    elka_run = elka_trigger.armed && !HasActiveCollisionRisk(*frame);
  }
  if (elka_run) {
    if (ExecuteElkaCorrection(frame, elka_trigger, output)) {
      // If SearchFSM became ACTIVE (e.g. from C1 due to IMMINENT road
      // departure), reset it so subsequent frames start from a clean
      // IDLE state instead of continuing obstacle-avoidance logic.
      if (avoidance_state == SearchFsmState::ACTIVE) {
        internal->reset_search_fsm();
      }
      return true;
    }
    // ELKA surrendered this frame (correction complete / timed out / no
    // centerline); its state was already cleared — fall through to SearchFSM.
  } else {
    // ELKA not applicable this frame — clear any residual ELKA state.
    ResetElkaState();
  }

  if (avoidance_state != SearchFsmState::ACTIVE) {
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
                            ego_front_offset_m, config.lon_brake,
                            config.lon_brake.stop_hold_decel_mps2);
    FillAvoidanceFsmDebug(*internal, escape_debug);
    return true;
  }

  std::string front_brake_reason;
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
                              config.lon_brake);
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
                            config.lon_brake);
    FillAvoidanceFsmDebug(*internal, escape_debug);
    return true;
  }

  if (internal->search_fsm_mode() == SearchFsmMode::BRAKE_ONLY &&
      !HasImminentLateralCollisionOrSqueeze(*frame)) {
    stitch_.valid = false;
    ClearTargetLSlewState();
    internal->clear_followed_escape_path();
    internal->set_search_fsm_mode(SearchFsmMode::BRAKE_ONLY);
    internal->set_search_fsm_reason(
        "keep brake-only: no lateral collision or squeeze");
    FillIntelligentLonBrake(
        *frame,
        frame->safety_codriver_model().risk_ledger.HighestSeverityEvidence(),
        "keep brake-only: no lateral collision or squeeze", selected,
        LonBrakeMinDecelMps2(*frame), ego_front_offset_m, config.lon_brake);
    FillAvoidanceFsmDebug(*internal, escape_debug);
    return true;
  }

  const auto& free_l = workspace->search_space().lateral_free_l;
  const bool followed_valid = internal->followed_escape_path().valid;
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
  if (followed_valid && !escape_still_hits && !hold_l_left_lat_search) {
    if (FillHoldFromFollowedWithSlew(frame, selected, lat_search_available)) {
      internal->set_search_fsm_mode(SearchFsmMode::HOLD);
      return true;
    }
    stitch_.valid = false;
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
      frame->safety_codriver_model().risk_ledger.HighestSeverityEvidence();
  if (!free_l.valid) {
    if (FillHoldFromFollowedWithSlew(frame, selected, lat_search_available)) {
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
        config.lon_brake);
    FillAvoidanceFsmDebug(*internal, escape_debug);
    return true;
  }
  if (!frame->ego_model().HasTimeTrajectory()) {
    if (FillHoldFromFollowedWithSlew(frame, selected, lat_search_available)) {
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
                            ego_front_offset_m, config.lon_brake);
    FillAvoidanceFsmDebug(*internal, escape_debug);
    return true;
  }

  if (samples.empty()) {
    if (FillHoldFromFollowedWithSlew(frame, selected, lat_search_available)) {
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
                            ego_front_offset_m, config.lon_brake);
    FillAvoidanceFsmDebug(*internal, escape_debug);
    return true;
  }
  const LateralEscapeQuinticStitch prev_published_stitch = stitch_;
  if (!SearchFirstFeasibleLatSearch(frame, injector_->internal()->config(),
                                    samples, search_origin_l, selected,
                                    &stitch_, squeeze_brake_mps2_)) {
    if (FillHoldFromFollowedWithSlew(frame, selected, lat_search_available)) {
      internal->set_search_fsm_mode(SearchFsmMode::HOLD);
      selected->reason =
          "search found no feasible s_end l, keep followed escape";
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
        LonBrakeMinDecelMps2(*frame), ego_front_offset_m, config.lon_brake);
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
    const double current_l = ComputeSlewedCurrentTargetL(
        *frame, selected->sticky_target_l_m, prev_valid, prev_l);
    // Search evaluated the full sticky quintic; publish from last issued
    // current_l stitch, not the unevaluated full-jump stitch.
    stitch_ = prev_published_stitch;
    RebuildSelectedPathToCurrentL(frame, selected, current_l);
    CommitCurrentTargetL(frame, selected, prev_l, prev_valid, current_l);
    ApplyLonBrakeIfNeeded(frame, selected, /*lat_search_available=*/true,
                          ego_front_offset_m, config.lon_brake,
                          squeeze_brake_mps2_);
    FillSelectedTimestamps(*frame, selected);
  }
  FillAvoidanceFsmDebug(*internal, escape_debug);
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
