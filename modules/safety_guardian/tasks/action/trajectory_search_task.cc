/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/action/trajectory_search_task.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <string>

#include "common/config/safety_guardian_config.h"
#include "common/geometry/geometry2d.h"
#include "common/risk/risk_evidence.h"
#include "common/risk/risk_ordering.h"
#include "tasks/action/lateral_escape/lateral_escape_path.h"
#include "tasks/action/lateral_escape/lateral_escape_scene.h"
#include "tasks/action/lateral_escape/lateral_escape_search.h"
#include "tasks/action/lateral_escape/lateral_escape_selector.h"

namespace deepway {
namespace safety_guardian {
namespace {

namespace geom = ::deepway::safety_guardian::geometry;
using SteadyClock = std::chrono::steady_clock;

double RequiredDeceleration(const Frame& frame, const RiskEvidence& evidence) {
  if (evidence.suggested_action.target_deceleration_mps2.has_value()) {
    return *evidence.suggested_action.target_deceleration_mps2;
  }
  const double speed = std::max(0.0, frame.ego_model().SpeedMpsOr(0.0));
  double distance = std::numeric_limits<double>::infinity();
  if (IsMeaningfulRiskMetric(EvidenceLongitudinalDistanceM(evidence))) {
    distance = EvidenceLongitudinalDistanceM(evidence);
  }
  if (std::isfinite(distance) && distance > 1.0e-3) {
    return speed * speed / (2.0 * distance);
  }
  if (IsMeaningfulRiskMetric(EvidenceTtcSec(evidence)) &&
      EvidenceTtcSec(evidence) > 1.0e-3) {
    return speed / EvidenceTtcSec(evidence);
  }
  return std::numeric_limits<double>::infinity();
}

double QuantizeDeceleration(const TrajectorySearchSpace& space,
                            double required_decel) {
  const double step = std::max(0.1, space.deceleration_step_mps2);
  return std::min(
      space.deceleration_max_mps2,
      std::ceil(std::max(space.deceleration_min_mps2, required_decel) / step) *
          step);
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
  const double stop_s =
      accel > geom::kEpsilon ? (v0 * v0) / (2.0 * accel)
                             : std::numeric_limits<double>::infinity();
  result.reserve(geometry.size());
  for (const auto& sample : geometry) {
    const double time_sec = std::max(0.0, sample.relative_time);
    const double speed = std::max(0.0, v0 - accel * time_sec);
    double s = accel <= geom::kEpsilon
                   ? v0 * time_sec
                   : std::min(stop_s, v0 * time_sec - 0.5 * accel * time_sec *
                                          time_sec);
    if (!std::isfinite(s) || s < 0.0) {
      s = 0.0;
    }
    ResponseTrajectoryPoint point = InterpolatePathAtS(geometry, s);
    point.relative_time = sample.relative_time;
    point.v = speed;
    point.acceleration = speed > geom::kEpsilon ? -accel : 0.0;
    point.dynamics_valid = true;
    result.emplace_back(point);
  }
  return result;
}

std::vector<ResponseTrajectoryPoint> GeometryFromPredictedTrajectory(
    const EgoPredictedTrajectory& ego_predicted_trajectory) {
  std::vector<ResponseTrajectoryPoint> geometry;
  geometry.reserve(ego_predicted_trajectory.trajectory_samples.size());
  for (const auto& sample : ego_predicted_trajectory.trajectory_samples) {
    ResponseTrajectoryPoint point;
    point.x = sample.x;
    point.y = sample.y;
    point.theta = sample.theta;
    point.s = sample.path_s;
    point.relative_time = sample.relative_time;
    point.v = sample.v;
    point.acceleration = sample.a;
    point.curvature = sample.kappa;
    point.dynamics_valid = true;
    geometry.emplace_back(point);
  }
  return geometry;
}

void FillSelectedBase(const Frame& frame, const TrajectorySearchSpace& space,
                      SelectedTrajectory* selected) {
  selected->trajectory_id = frame.sequence_num();
  selected->evidence_ids = {space.primary_evidence_id};
  selected->create_time_sec = frame.timestamp_sec();
  selected->valid_until_sec = frame.timestamp_sec() + space.horizon_sec;
  selected->horizon_sec = space.horizon_sec;
  selected->severity = space.severity;
  selected->source = space.source;
  selected->target_id = space.target_id;
}

bool MinimumBrakeFeasible(const TrajectorySearchSpace& space,
                          double required_decel) {
  return space.allow_brake && required_decel <= space.deceleration_max_mps2;
}

std::vector<int> DirectionOrder(const TrajectorySearchSpace& space) {
  if (space.prefer_direction > 0) {
    return {1, -1};
  }
  if (space.prefer_direction < 0) {
    return {-1, 1};
  }
  return {1, -1};
}

void FillMinimumBrake(const Frame& frame, const TrajectorySearchSpace& space,
                      double required_decel, const char* reason,
                      SelectedTrajectory* selected) {
  const double decel = QuantizeDeceleration(space, required_decel);
  const double speed = std::max(0.0, frame.ego_model().SpeedMpsOr(0.0));
  selected->valid = true;
  selected->collision_avoidable = true;
  selected->dynamics_valid = true;
  selected->type = ResponseTrajectoryType::BRAKE;
  selected->deceleration_mps2 = decel;
  selected->points = ApplyBrakeAlongGeometry(
      GeometryFromPredictedTrajectory(frame.ego_model().PredictedTrajectory()),
      speed, decel);
  selected->check.valid = true;
  selected->check.collision_free = true;
  selected->check.dynamics_valid = true;
  selected->check.control_reachable = true;
  selected->reason = reason;
}

void FillEmergencyBrake(const Frame& frame, const TrajectorySearchSpace& space,
                        SelectedTrajectory* selected) {
  const double speed = std::max(0.0, frame.ego_model().SpeedMpsOr(0.0));
  selected->valid = true;
  selected->collision_avoidable = false;
  selected->dynamics_valid = true;
  selected->type = ResponseTrajectoryType::EMERGENCY_BRAKE;
  selected->deceleration_mps2 = space.deceleration_max_mps2;
  selected->points = ApplyBrakeAlongGeometry(
      GeometryFromPredictedTrajectory(frame.ego_model().PredictedTrajectory()),
      speed, space.deceleration_max_mps2);
  selected->check.valid = true;
  selected->check.collision_free = false;
  selected->check.dynamics_valid = true;
  selected->check.control_reachable = true;
  selected->check.rejection_reason = "no collision-free trajectory found";
  selected->reason =
      "maximum braking fallback; collision avoidance unverified";
}

const char* LateralBandName(LateralBand band) {
  switch (band) {
    case LateralBand::IN_LANE:
      return "in-lane";
    case LateralBand::NEIGHBOR:
      return "neighbor";
    case LateralBand::NONE:
      break;
  }
  return "none";
}

bool SearchFirstFeasibleLateral(Frame* frame,
                                const TrajectorySearchSpace& space,
                                const SafetyGuardianConfig& config,
                                bool allow_left, bool allow_right,
                                double shift_min_m, double shift_max_m,
                                double deceleration_mps2, LateralBand band,
                                SelectedTrajectory* selected) {
  if (!allow_left && !allow_right) {
    return false;
  }
  if (!(shift_max_m + 1.0e-6 >= shift_min_m) || shift_max_m <= 0.0) {
    return false;
  }
  auto* debug = &frame->mutable_safety_codriver_model()->lateral_escape_debug;
  debug->enabled = config.lateral_escape.enabled;
  const auto trajectory = BuildLateralEscapeSearchTrajectoryPoints(
      CollectLateralEscapeTrajectoryPoints(
          frame->ego_model().PredictedTrajectory()),
      config.lateral_escape);
  const auto obstacles = FilterLateralEscapeObstaclePolygonsForSearch(
      CollectLateralEscapeObstaclePolygons(frame->world_model()), trajectory,
      config.lateral_escape, config.prediction_obstacle_collision,
      space.target_id);
  const auto& limits = frame->ego_model().CapabilityLimits();
  const auto deadline = SteadyClock::now() +
      std::chrono::duration_cast<SteadyClock::duration>(
          std::chrono::duration<double, std::milli>(
              space.search_time_budget_ms));
  const double shift_step = std::max(0.1, space.lateral_shift_step_m);
  const double speed = std::max(0.0, frame->ego_model().SpeedMpsOr(0.0));
  const double shift_begin = std::min(shift_min_m, shift_max_m);
  const double shift_end = std::max(shift_min_m, shift_max_m);
  for (double shift = shift_begin; shift <= shift_end + 1.0e-6;
       shift += shift_step) {
    for (const int direction : DirectionOrder(space)) {
      if ((direction > 0 && !allow_left) ||
          (direction < 0 && !allow_right)) {
        continue;
      }
      auto* side_debug = direction > 0 ? &debug->left : &debug->right;
      const auto path_geometry =
          frame->ego_model().PredictedTrajectory().PathPointsAsTrajectory();
      const double clamped =
          std::min(std::max(shift, shift_begin), shift_end);
      auto option = EvaluateLateralEscapeOptionWithDynamics(
          frame->world_model(), frame->ego_model(), path_geometry, trajectory,
          obstacles, config.lateral_escape,
          config.prediction_obstacle_collision, limits,
          config.trailer_collision, direction, clamped, deadline, side_debug);
      LateralEscapeSideDebug candidate_debug;
      FillLateralEscapeSideDebug(option, &candidate_debug);
      debug->candidates.emplace_back(candidate_debug);
      if (!option.valid) {
        continue;
      }
      selected->valid = true;
      selected->collision_avoidable = true;
      selected->type = direction > 0 ? ResponseTrajectoryType::LATERAL_LEFT
                                     : ResponseTrajectoryType::LATERAL_RIGHT;
      selected->direction = direction;
      selected->lateral_band = band;
      selected->dynamics_valid = option.dynamics_valid;
      selected->trailer_jointed = frame->ego_model().HasChassis() &&
          frame->ego_model().Chassis().trailer_jointed;
      selected->trailer_trajectory_valid = option.trailer_trajectory_valid;
      selected->lateral_shift_m = option.lateral_shift_m;
      selected->deceleration_mps2 = deceleration_mps2;
      selected->points = ApplyBrakeAlongGeometry(option.avoidance_path, speed,
                                                 deceleration_mps2);
      selected->check.valid = true;
      selected->check.collision_free = true;
      selected->check.road_boundary_valid = option.drivable;
      selected->check.dynamics_valid = option.dynamics_valid;
      selected->check.trailer_valid = option.trailer_trajectory_valid;
      selected->check.control_reachable = true;
      selected->check.min_distance_m = option.clearance_m;
      selected->reason = std::string("first feasible ") + LateralBandName(band) +
                         (deceleration_mps2 > 0.0 ? " dodge with small brake"
                                                  : " dodge");
      debug->evaluated = true;
      debug->selected_direction = direction > 0 ? "LEFT" : "RIGHT";
      debug->selected_candidate_id = candidate_debug.candidate_id;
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

void TrajectorySearchTask::Reset() {}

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
  const auto& space = workspace->search_space();
  if (!space.valid) {
    return true;
  }
  FillSelectedBase(*frame, space, selected);
  if (space.warning_only) {
    selected->valid = true;
    selected->type = ResponseTrajectoryType::WARNING;
    selected->reason = space.reason.empty()
                           ? "warning-only search space"
                           : space.reason;
    return true;
  }
  if (!space.search_required) {
    selected->reason = space.reason.empty() ? "search not required"
                                            : space.reason;
    return true;
  }
  if (!frame->ego_model().HasTimeTrajectory()) {
    selected->reason = "ego time trajectory unavailable";
    return true;
  }

  const auto& config = injector_->internal()->config();
  const double small_decel = space.allow_small_brake
      ? std::min(space.small_deceleration_mps2, space.deceleration_max_mps2)
      : 0.0;

  // In-lane → in-lane+small → min-brake only if it can stop → neighbor
  // (and neighbor+small) → emergency brake.
  if (SearchFirstFeasibleLateral(
          frame, space, config, space.allow_in_lane_left,
          space.allow_in_lane_right, space.in_lane_shift_min_m,
          space.in_lane_shift_max_m, 0.0, LateralBand::IN_LANE, selected)) {
    return true;
  }
  if (space.allow_small_brake &&
      SearchFirstFeasibleLateral(
          frame, space, config, space.allow_in_lane_left,
          space.allow_in_lane_right, space.in_lane_shift_min_m,
          space.in_lane_shift_max_m, small_decel, LateralBand::IN_LANE,
          selected)) {
    return true;
  }

  const auto& ledger = frame->safety_codriver_model().risk_ledger;
  const auto* evidence = ledger.FindEvidence(space.primary_evidence_id);
  const double required_decel = evidence == nullptr
      ? std::numeric_limits<double>::infinity()
      : RequiredDeceleration(*frame, *evidence);
  if (MinimumBrakeFeasible(space, required_decel)) {
    FillMinimumBrake(*frame, space, required_decel,
                     "minimum feasible braking trajectory", selected);
    return true;
  }

  if (SearchFirstFeasibleLateral(
          frame, space, config, space.allow_neighbor_left,
          space.allow_neighbor_right, space.neighbor_shift_min_m,
          space.neighbor_shift_max_m, 0.0, LateralBand::NEIGHBOR, selected)) {
    return true;
  }
  if (space.allow_small_brake &&
      SearchFirstFeasibleLateral(
          frame, space, config, space.allow_neighbor_left,
          space.allow_neighbor_right, space.neighbor_shift_min_m,
          space.neighbor_shift_max_m, small_decel, LateralBand::NEIGHBOR,
          selected)) {
    return true;
  }

  if (!space.allow_brake) {
    selected->reason =
        "no collision-free lateral trajectory; brake fallback suppressed";
    return true;
  }
  FillEmergencyBrake(*frame, space, selected);
  selected->reason =
      "brake cannot stop and neighbor dodge unavailable; maximum braking";
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
