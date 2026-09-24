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
#include "common/ego/escape_predicted_trajectory.h"
#include "common/ego/planning_path_collision.h"
#include "common/geometry/geometry2d.h"
#include "common/risk/risk_evidence.h"
#include "common/world/world_model.h"
#include "tasks/action/lateral_escape/lateral_escape_option.h"
#include "tasks/action/lateral_escape/lateral_escape_path.h"
#include "tasks/action/lateral_escape/lateral_escape_scene.h"
#include "tasks/action/lateral_escape/lateral_escape_search.h"
#include "tasks/action/lateral_escape/lateral_escape_selector.h"

namespace deepway {
namespace safety_guardian {
namespace {

namespace geom = ::deepway::safety_guardian::geometry;
using SteadyClock = std::chrono::steady_clock;

constexpr double kLatSearchShiftStepM = 0.2;
constexpr double kSearchTimeBudgetMs = 40.0;
constexpr double kAllowLateralSearchOverlapM = 0.5;
constexpr double kDefaultEgoHalfWidthM = 1.3;
constexpr double kMinLateralOnlyBrakeMps2 = 2.0;

struct LateralShiftSample {
  int direction = 0;
  double shift_m = 0.0;
};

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
                      double step_m, std::vector<LateralShiftSample>* samples) {
  if (samples == nullptr || raw_max_m <= geom::kEpsilon) {
    return;
  }
  const double hi = raw_max_m;
  double lo = raw_min_m > geom::kEpsilon ? raw_min_m : step_m;
  lo = std::min(std::max(lo, geom::kEpsilon), hi);
  for (double shift = lo; shift < hi - geom::kEpsilon; shift += step_m) {
    samples->push_back(LateralShiftSample{direction, shift});
  }
  samples->push_back(LateralShiftSample{direction, hi});
}

// Vehicle-center l in lat_search_space, offset from ego_l. l > 0 is left.
std::vector<LateralShiftSample> SampleShiftsFromLatSearch(
    const LateralFreeLSpace& free_l, double step_m) {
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
                     &samples);
    AppendSideShifts(-1, ego_l - interval.l_max, ego_l - interval.l_min, step,
                     &samples);
  }
  std::sort(samples.begin(), samples.end(),
            [](const LateralShiftSample& a, const LateralShiftSample& b) {
              if (std::fabs(a.shift_m - b.shift_m) > geom::kEpsilon) {
                return a.shift_m < b.shift_m;
              }
              return a.direction > b.direction;
            });
  samples.erase(std::unique(samples.begin(), samples.end(),
                            [](const LateralShiftSample& a,
                               const LateralShiftSample& b) {
                              return a.direction == b.direction &&
                                     std::fabs(a.shift_m - b.shift_m) <=
                                         geom::kEpsilon;
                            }),
                samples.end());
  return samples;
}

bool TargetLInLatSearchSpace(double target_l, const LateralFreeLSpace& free_l) {
  if (!free_l.valid || !std::isfinite(target_l)) {
    return false;
  }
  for (const auto& interval : free_l.lat_search_space) {
    if (target_l + geom::kEpsilon >= interval.l_min &&
        target_l - geom::kEpsilon <= interval.l_max) {
      return true;
    }
  }
  return false;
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

double ObstacleAbsL(const Frame& frame,
                    const ObstacleCollisionDetails& collision) {
  const auto* obstacle =
      FindPredictionObstacle(frame.world_model(), collision.obstacle_id);
  if (obstacle != nullptr && std::isfinite(obstacle->sl_coordinate.SL_l)) {
    return std::fabs(obstacle->sl_coordinate.SL_l);
  }
  if (std::isfinite(collision.lateral_distance_m)) {
    return std::fabs(collision.lateral_distance_m);
  }
  return std::numeric_limits<double>::infinity();
}

double ObstacleWidthM(const Frame& frame,
                      const ObstacleCollisionDetails& collision) {
  const auto* obstacle =
      FindPredictionObstacle(frame.world_model(), collision.obstacle_id);
  if (obstacle != nullptr && std::isfinite(obstacle->width) &&
      obstacle->width > 0.0) {
    return obstacle->width;
  }
  return 0.0;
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

// Signed lateral body overlap. Positive = boxes overlap on l.
// (ego_half_width + obstacle_half_width) - abs(obstacle.l)
double LateralBodyOverlapM(double ego_half_width_m, double obstacle_width_m,
                           double abs_l) {
  const double obstacle_half_width_m = std::max(0.0, obstacle_width_m) * 0.5;
  return std::max(0.0, ego_half_width_m) + obstacle_half_width_m - abs_l;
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
  const RiskEvidence* chosen = nullptr;
  int best_severity = static_cast<int>(RiskSeverity::IMMINENT);
  double best_overlap = -std::numeric_limits<double>::infinity();
  const double ego_half_width_m = EgoHalfWidthM(frame, config);
  for (const auto& evidence :
       frame.safety_codriver_model().risk_ledger.evidences()) {
    if (static_cast<int>(evidence.severity) <=
        static_cast<int>(RiskSeverity::IMMINENT)) {
      continue;
    }
    const auto* collision =
        std::get_if<ObstacleCollisionDetails>(&evidence.details);
    if (collision == nullptr ||
        collision->direction != RiskDirection::FRONT) {
      continue;
    }
    const double overlap = LateralBodyOverlapM(
        ego_half_width_m, ObstacleWidthM(frame, *collision),
        ObstacleAbsL(frame, *collision));
    // overlap < 0.5: enough lateral clearance to search. >= 0.5: brake first.
    if (overlap < kAllowLateralSearchOverlapM) {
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

// Forward imminent risk still couples lon brake. Lateral-only risk brakes only
// when lat_search is unavailable; that brake is at least 2 m/s^2.
bool ShouldCoupleLonBrake(const Frame& frame, bool lat_search_available) {
  if (!HasRiskAtLeastImminent(frame)) {
    return false;
  }
  if (HasImminentForwardRisk(frame)) {
    return true;
  }
  return !lat_search_available;
}

double IntelligentLonBrakeDecelMps2(const Frame& frame,
                                    const SuggestedAction& action,
                                    double min_decel_mps2 = 0.0) {
  const double ego_speed = std::max(0.0, frame.ego_model().SpeedMpsOr(0.0));
  double decel = std::fabs(RssEgoMaxBrakeDecelMps2(ego_speed));
  if (action.target_deceleration_mps2.has_value()) {
    const double target = *action.target_deceleration_mps2;
    if (std::isfinite(target) && target > 0.0) {
      decel = target;
    }
  }
  if (frame.ego_model().HasCapabilityLimits()) {
    const double cap =
        frame.ego_model().CapabilityLimits().max_brake_deceleration_mps2;
    if (std::isfinite(cap) && cap > 0.0) {
      decel = std::min(decel, cap);
    }
  }
  if (std::isfinite(min_decel_mps2) && min_decel_mps2 > 0.0) {
    decel = std::max(decel, min_decel_mps2);
    if (frame.ego_model().HasCapabilityLimits()) {
      const double cap =
          frame.ego_model().CapabilityLimits().max_brake_deceleration_mps2;
      if (std::isfinite(cap) && cap > 0.0) {
        decel = std::min(decel, cap);
      }
    }
  }
  return std::max(0.0, decel);
}

double LonBrakeMinDecelMps2(const Frame& frame) {
  return HasImminentForwardRisk(frame) ? 0.0 : kMinLateralOnlyBrakeMps2;
}

void FillIntelligentLonBrake(const Frame& frame, const RiskEvidence* evidence,
                             const std::string& reason,
                             SelectedTrajectory* selected,
                             double min_decel_mps2 = 0.0) {
  SuggestedAction action;
  if (evidence != nullptr) {
    action = evidence->suggested_action;
  }
  const double speed = std::max(0.0, frame.ego_model().SpeedMpsOr(0.0));
  const double decel =
      IntelligentLonBrakeDecelMps2(frame, action, min_decel_mps2);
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
      LateralAvoidanceStateName(internal.lateral_avoidance_state());
  debug->avoidance_mode =
      LateralAvoidanceModeName(internal.lateral_avoidance_mode());
  debug->avoidance_reason = internal.lateral_avoidance_reason();
  debug->planning_clear_exit_count = internal.planning_clear_exit_count();
}

void ApplyLonBrakeIfNeeded(Frame* frame, SelectedTrajectory* selected,
                           bool lat_search_available) {
  if (frame == nullptr || selected == nullptr || !selected->valid ||
      !ShouldCoupleLonBrake(*frame, lat_search_available)) {
    return;
  }
  SuggestedAction brake_action;
  if (const auto* evidence = frame->safety_codriver_model()
                                 .risk_ledger.HighestSeverityEvidence()) {
    brake_action = evidence->suggested_action;
  }
  const double speed = std::max(0.0, frame->ego_model().SpeedMpsOr(0.0));
  const double decel = IntelligentLonBrakeDecelMps2(
      *frame, brake_action, LonBrakeMinDecelMps2(*frame));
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
                                  SelectedTrajectory* selected,
                                  LateralEscapeQuinticStitch* stitch) {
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

  for (const auto& sample : samples) {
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
      continue;
    }
    if (stitch != nullptr) {
      *stitch = candidate_stitch;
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
    if (ShouldCoupleLonBrake(*frame, /*lat_search_available=*/true)) {
      SuggestedAction brake_action;
      if (const auto* evidence = frame->safety_codriver_model()
                                     .risk_ledger.HighestSeverityEvidence()) {
        brake_action = evidence->suggested_action;
      }
      const double decel = IntelligentLonBrakeDecelMps2(
          *frame, brake_action, LonBrakeMinDecelMps2(*frame));
      selected->deceleration_mps2 = decel;
      selected->points =
          ApplyBrakeAlongGeometry(option.avoidance_path, speed, decel);
      selected->reason = "first feasible lat_search dodge with lon brake";
    } else {
      selected->reason = "first feasible lat_search dodge";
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

}  // namespace

TrajectorySearchTask::TrajectorySearchTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "TrajectorySearchTask";
}

bool TrajectorySearchTask::Init() { return true; }

void TrajectorySearchTask::Reset() { stitch_ = {}; }

bool TrajectorySearchTask::Execute(Frame* frame, GuardianOutput* output) {
  (void)output;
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
  const auto avoidance_state = UpdateLateralAvoidanceState(*frame, internal);
  auto* escape_debug =
      &frame->mutable_safety_codriver_model()->lateral_escape_debug;
  escape_debug->enabled = config.lateral_escape.enabled;
  FillAvoidanceFsmDebug(*internal, escape_debug);

  if (avoidance_state != LateralAvoidanceState::ACTIVE) {
    selected->reason = internal->lateral_avoidance_reason();
    return true;
  }

  const auto& free_l = workspace->search_space().lateral_free_l;
  const bool followed_valid = internal->followed_escape_path().valid;
  const bool escape_still_hits =
      followed_valid && EscapePathHasImminentCollision(*frame, *internal);
  const bool hold_l_left_lat_search =
      followed_valid && free_l.valid &&
      !TargetLInLatSearchSpace(
          FollowedEscapeTargetL(internal->followed_escape_path(), free_l),
          free_l);
  const auto samples =
      SampleShiftsFromLatSearch(free_l, kLatSearchShiftStepM);
  const bool lat_search_available = !samples.empty();
  if (followed_valid && !escape_still_hits && !hold_l_left_lat_search) {
    if (FillSelectedFromFollowedEscapePath(*internal, *frame, selected)) {
      internal->set_lateral_avoidance_mode(LateralAvoidanceMode::HOLD);
      stitch_ = selected->stitch;
      ApplyLonBrakeIfNeeded(frame, selected, lat_search_available);
      FillSelectedTimestamps(*frame, selected);
      FillFollowedEscapeDebug(*selected, config, escape_debug);
      FillAvoidanceFsmDebug(*internal, escape_debug);
      return true;
    }
    stitch_.valid = false;
  }

  internal->set_lateral_avoidance_mode(LateralAvoidanceMode::SEARCH);
  if (escape_still_hits) {
    internal->set_lateral_avoidance_reason(
        "re-search s_end l while followed escape still collides");
    stitch_ = internal->followed_escape_path().stitch;
  } else if (hold_l_left_lat_search) {
    internal->set_lateral_avoidance_reason(
        "re-search s_end l, hold l left lat_search");
    stitch_ = internal->followed_escape_path().stitch;
  } else if (!followed_valid) {
    stitch_.valid = false;
  }

  if (const RiskEvidence* front_heavy_overlap =
          FindFrontCriticalHeavyOverlapEvidence(
              *frame, injector_->internal()->config())) {
    stitch_.valid = false;
    FillIntelligentLonBrake(
        *frame, front_heavy_overlap,
        "front critical overlap>=0.5 intelligent brake", selected,
        LonBrakeMinDecelMps2(*frame));
    FillAvoidanceFsmDebug(*internal, escape_debug);
    return true;
  }

  const RiskEvidence* fallback_evidence =
      frame->safety_codriver_model().risk_ledger.HighestSeverityEvidence();
  if (!free_l.valid) {
    if (FillSelectedFromFollowedEscapePath(*internal, *frame, selected)) {
      ApplyLonBrakeIfNeeded(frame, selected, lat_search_available);
      FillSelectedTimestamps(*frame, selected);
      FillFollowedEscapeDebug(*selected, config, escape_debug);
      FillAvoidanceFsmDebug(*internal, escape_debug);
      return true;
    }
    stitch_.valid = false;
    FillIntelligentLonBrake(
        *frame, fallback_evidence,
        free_l.invalid_reason.empty()
            ? "lat_search unavailable, intelligent brake"
            : free_l.invalid_reason + ", intelligent brake",
        selected, LonBrakeMinDecelMps2(*frame));
    FillAvoidanceFsmDebug(*internal, escape_debug);
    return true;
  }
  if (!frame->ego_model().HasTimeTrajectory()) {
    if (FillSelectedFromFollowedEscapePath(*internal, *frame, selected)) {
      ApplyLonBrakeIfNeeded(frame, selected, lat_search_available);
      FillSelectedTimestamps(*frame, selected);
      FillFollowedEscapeDebug(*selected, config, escape_debug);
      FillAvoidanceFsmDebug(*internal, escape_debug);
      return true;
    }
    stitch_.valid = false;
    FillIntelligentLonBrake(*frame, fallback_evidence,
                            "ego time trajectory unavailable, intelligent brake",
                            selected, LonBrakeMinDecelMps2(*frame));
    FillAvoidanceFsmDebug(*internal, escape_debug);
    return true;
  }

  if (samples.empty()) {
    if (FillSelectedFromFollowedEscapePath(*internal, *frame, selected)) {
      ApplyLonBrakeIfNeeded(frame, selected, lat_search_available);
      FillSelectedTimestamps(*frame, selected);
      FillFollowedEscapeDebug(*selected, config, escape_debug);
      FillAvoidanceFsmDebug(*internal, escape_debug);
      return true;
    }
    stitch_.valid = false;
    FillIntelligentLonBrake(*frame, fallback_evidence,
                            "lat_search_space empty, intelligent brake",
                            selected, LonBrakeMinDecelMps2(*frame));
    FillAvoidanceFsmDebug(*internal, escape_debug);
    return true;
  }
  if (!SearchFirstFeasibleLatSearch(frame, injector_->internal()->config(),
                                    samples, selected, &stitch_)) {
    if (FillSelectedFromFollowedEscapePath(*internal, *frame, selected)) {
      selected->reason =
          "search found no feasible s_end l, keep followed escape";
      ApplyLonBrakeIfNeeded(frame, selected, lat_search_available);
      FillSelectedTimestamps(*frame, selected);
      FillFollowedEscapeDebug(*selected, config, escape_debug);
      FillAvoidanceFsmDebug(*internal, escape_debug);
      return true;
    }
    stitch_.valid = false;
    FillIntelligentLonBrake(
        *frame, fallback_evidence,
        "no feasible offset in lat_search_space, intelligent brake", selected,
        LonBrakeMinDecelMps2(*frame));
  } else {
    if (hold_l_left_lat_search) {
      internal->set_lateral_avoidance_reason(
          "new s_end l after lat_search changed");
    } else if (escape_still_hits) {
      internal->set_lateral_avoidance_reason("new s_end l after re-search");
    }
    StampSelectedEvidence(fallback_evidence, selected);
  }
  FillAvoidanceFsmDebug(*internal, escape_debug);
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
