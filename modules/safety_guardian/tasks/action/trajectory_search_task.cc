/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/action/trajectory_search_task.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>

#include "common/risk/risk_ordering.h"
#include "tasks/action/lateral_escape/lateral_escape_path.h"
#include "tasks/action/lateral_escape/lateral_escape_scene.h"
#include "tasks/action/lateral_escape/lateral_escape_search.h"
#include "tasks/action/lateral_escape/lateral_escape_selector.h"

namespace deepway {
namespace safety_guardian {
namespace {

using SteadyClock = std::chrono::steady_clock;

double RequiredDeceleration(const Frame& frame, const RiskEvidence& evidence) {
  const double speed = std::max(0.0, frame.ego_model().SpeedMpsOr(0.0));
  double distance = std::numeric_limits<double>::infinity();
  if (IsMeaningfulRiskMetric(evidence.longitudinal_distance_m)) {
    distance = evidence.longitudinal_distance_m;
  } else if (IsMeaningfulRiskMetric(evidence.contour_distance_m)) {
    distance = evidence.contour_distance_m;
  }
  if (distance > 1.0e-3) {
    return speed * speed / (2.0 * distance);
  }
  if (std::isfinite(evidence.ttc_sec) && evidence.ttc_sec > 1.0e-3) {
    return speed / evidence.ttc_sec;
  }
  return std::numeric_limits<double>::infinity();
}

std::vector<ResponseTrajectoryPoint> BuildBrakeTrajectory(
    const EgoPredictedTrajectory& ego_predicted_trajectory,
    double deceleration_mps2) {
  std::vector<ResponseTrajectoryPoint> result;
  for (const auto& point : ego_predicted_trajectory.trajectory_samples) {
    ResponseTrajectoryPoint response;
    response.x = point.x;
    response.y = point.y;
    response.theta = point.theta;
    response.s = point.path_s;
    response.relative_time = point.relative_time;
    response.v = std::max(
        0.0, point.v - deceleration_mps2 * std::max(0.0, point.relative_time));
    response.acceleration = -deceleration_mps2;
    response.dynamics_valid = true;
    result.emplace_back(response);
  }
  return result;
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
  const auto& space = workspace->search_space();
  if (!space.valid) {
    return true;
  }
  FillSelectedBase(*frame, space, selected);
  if (space.warning_only) {
    selected->valid = true;
    selected->type = ResponseTrajectoryType::WARNING;
    selected->reason = space.reason;
    return true;
  }
  if (!space.search_required || !frame->ego_model().HasTimeTrajectory()) {
    return true;
  }

  const auto* evidence =
      frame->safety_codriver_model().risk_ledger.FindEvidence(
          space.primary_evidence_id);
  const double required_decel = evidence == nullptr
      ? std::numeric_limits<double>::infinity()
      : RequiredDeceleration(*frame, *evidence);
  if (space.allow_brake && required_decel <= space.deceleration_max_mps2) {
    const double step = std::max(0.1, space.deceleration_step_mps2);
    const double decel = std::min(space.deceleration_max_mps2,
        std::ceil(std::max(space.deceleration_min_mps2, required_decel) /
                  step) * step);
    selected->valid = true;
    selected->collision_avoidable = true;
    selected->type = ResponseTrajectoryType::BRAKE;
    selected->deceleration_mps2 = decel;
    selected->points =
        BuildBrakeTrajectory(frame->ego_model().PredictedTrajectory(), decel);
    selected->check.valid = true;
    selected->check.collision_free = true;
    selected->check.dynamics_valid = true;
    selected->check.control_reachable = true;
    selected->reason = "minimum feasible braking trajectory";
    return true;
  }

  const auto& config = injector_->internal()->config();
  auto* debug = &frame->mutable_safety_codriver_model()->lateral_escape_debug;
  *debug = LateralEscapeDebug{};
  debug->enabled = config.lateral_escape.enabled;
  const auto trajectory = BuildLateralEscapeSearchTrajectoryPoints(
      CollectLateralEscapeTrajectoryPoints(
          frame->ego_model().PredictedTrajectory()),
      config.lateral_escape);
  const auto obstacles = FilterLateralEscapeObstaclePolygonsForSearch(
      CollectLateralEscapeObstaclePolygons(frame->world_model()), trajectory,
      config.lateral_escape, config.prediction_obstacle_collision);
  const auto& limits = frame->ego_model().CapabilityLimits();
  const auto deadline = SteadyClock::now() +
      std::chrono::duration_cast<SteadyClock::duration>(
          std::chrono::duration<double, std::milli>(
              space.search_time_budget_ms));
  const double shift_step = std::max(0.1, space.lateral_shift_step_m);
  for (double shift = space.lateral_shift_min_m;
       shift <= space.lateral_shift_max_m + 1.0e-6;
       shift += shift_step) {
    for (const int direction : {1, -1}) {
      if ((direction > 0 && !space.allow_left) ||
          (direction < 0 && !space.allow_right)) {
        continue;
      }
      auto* side_debug = direction > 0 ? &debug->left : &debug->right;
      const auto path_geometry =
          frame->ego_model().PredictedTrajectory().PathPointsAsTrajectory();
      auto option = EvaluateLateralEscapeOptionWithDynamics(
          frame->world_model(), frame->ego_model(), path_geometry, trajectory,
          obstacles, config.lateral_escape,
          config.prediction_obstacle_collision, limits,
          config.trailer_collision, direction,
          std::min(shift, space.lateral_shift_max_m), deadline, side_debug);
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
      selected->dynamics_valid = option.dynamics_valid;
      selected->trailer_jointed = frame->ego_model().HasChassis() &&
          frame->ego_model().Chassis().trailer_jointed;
      selected->trailer_trajectory_valid = option.trailer_trajectory_valid;
      selected->lateral_shift_m = option.lateral_shift_m;
      selected->deceleration_mps2 = std::min(
          std::max(0.0, -config.lateral_escape.decelerate_mps2),
          space.deceleration_max_mps2);
      selected->points = std::move(option.avoidance_path);
      selected->check.valid = true;
      selected->check.collision_free = true;
      selected->check.road_boundary_valid = option.drivable;
      selected->check.dynamics_valid = option.dynamics_valid;
      selected->check.trailer_valid = option.trailer_trajectory_valid;
      selected->check.control_reachable = true;
      selected->check.min_distance_m = option.clearance_m;
      selected->reason = "first feasible minimum-action lateral trajectory";
      debug->evaluated = true;
      debug->selected_direction = direction > 0 ? "LEFT" : "RIGHT";
      debug->selected_candidate_id = candidate_debug.candidate_id;
      return true;
    }
  }

  selected->valid = true;
  selected->collision_avoidable = false;
  selected->type = ResponseTrajectoryType::EMERGENCY_BRAKE;
  selected->deceleration_mps2 = space.deceleration_max_mps2;
  selected->points = BuildBrakeTrajectory(
      frame->ego_model().PredictedTrajectory(), space.deceleration_max_mps2);
  selected->check.control_reachable = true;
  selected->check.rejection_reason = "no collision-free trajectory found";
  selected->reason = "maximum braking fallback; collision avoidance unverified";
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
