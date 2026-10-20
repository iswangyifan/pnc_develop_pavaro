/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/action/lateral_escape/lateral_escape_search.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include "tasks/action/lateral_escape/lateral_escape_dynamics.h"
#include "tasks/action/lateral_escape/lateral_escape_path.h"
#include "tasks/action/lateral_escape/lateral_escape_selector.h"
#include "common/geometry/collision_buffer.h"
#include "common/geometry/collision_query_engine.h"
#include "common/geometry/geometry2d.h"

namespace deepway {
namespace safety_guardian {
namespace {

namespace geom = ::deepway::safety_guardian::geometry;
using SteadyClock = std::chrono::steady_clock;

bool SearchTimedOut(const SteadyClock::time_point& deadline) {
  return SteadyClock::now() >= deadline;
}

double ElapsedMs(const SteadyClock::time_point& start) {
  return std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(
             SteadyClock::now() - start)
      .count();
}

std::vector<WorldModelTrajectoryPoint> ToTrajectoryPoints(
    const std::vector<LateralEscapePathPoint>& path) {
  std::vector<WorldModelTrajectoryPoint> points;
  points.reserve(path.size());
  for (const auto& sample : path) {
    WorldModelTrajectoryPoint point;
    point.x = sample.x;
    point.y = sample.y;
    point.theta = sample.theta;
    point.s = sample.s;
    point.v = sample.v;
    point.a = sample.acceleration;
    point.relative_time = sample.relative_time;
    point.kappa = sample.curvature;
    points.push_back(point);
  }
  return points;
}

double RemainingMs(const SteadyClock::time_point& deadline) {
  return std::chrono::duration<double, std::milli>(deadline - SteadyClock::now())
      .count();
}

double QueryMinClearance(
    const std::vector<WorldModelTrajectoryPoint>& trajectory_points,
    const std::vector<CollisionQueryObject>& objects,
    const std::vector<CollisionQueryVehicleShape>& shapes,
    CollisionQueryPathOptions options,
    const SteadyClock::time_point& deadline,
    LateralEscapeSideDebug* debug) {
  if (objects.empty()) {
    return std::numeric_limits<double>::infinity();
  }
  if (SearchTimedOut(deadline)) {
    return 0.0;
  }
  options.max_duration_ms = std::max(0.0, RemainingMs(deadline));
  const auto query_result =
      QueryPathCollision(trajectory_points, objects, shapes, options);
  const auto* shape_result = query_result.FindShape("escape_candidate");
  if (debug != nullptr && shape_result != nullptr) {
    debug->obstacle_precise_distance_count +=
        shape_result->precise_distance_count;
  }
  if (query_result.timed_out) {
    return 0.0;
  }
  if (shape_result == nullptr || !shape_result->closest.valid) {
    return std::numeric_limits<double>::infinity();
  }
  return shape_result->min_clearance_m;
}

double ComputeClearanceToPolygons(
    const std::vector<WorldModelTrajectoryPoint>& trajectory_points,
    const std::vector<LateralEscapeObstaclePolygon>& obstacle_polygons,
    const LateralEscapeConfig& escape_config,
    const EgoGeometryConfig& ego_geometry,
    int direction_sign,
    double lateral_shift_m,
    const SteadyClock::time_point& deadline,
    LateralEscapeSideDebug* debug) {
  if (trajectory_points.empty() || obstacle_polygons.empty()) {
    return std::numeric_limits<double>::infinity();
  }
  for (const auto& obstacle : obstacle_polygons) {
    if (obstacle.prediction_unavailable) return 0.0;
  }
  if (SearchTimedOut(deadline)) {
    return 0.0;
  }

  std::vector<CollisionQueryObject> objects;
  std::vector<bool> delayed_checks;
  objects.reserve(obstacle_polygons.size());
  delayed_checks.reserve(obstacle_polygons.size());
  for (const auto& obstacle : obstacle_polygons) {
    CollisionQueryObject object;
    object.id = obstacle.source_id.empty()
                    ? ("escape_obstacle:" + std::to_string(objects.size()))
                    : obstacle.source_id;
    object.index = objects.size();
    object.polygon = obstacle.polygon;
    object.selected_trajectory = obstacle.selected_trajectory;
    object.prediction_half_length_m = obstacle.prediction_half_length_m;
    object.prediction_half_width_m = obstacle.prediction_half_width_m;
    object.has_velocity = obstacle.has_velocity;
    object.vx = obstacle.vx;
    object.vy = obstacle.vy;
    object.has_acceleration = obstacle.has_acceleration;
    object.ax = obstacle.ax;
    object.ay = obstacle.ay;
    objects.emplace_back(std::move(object));
    delayed_checks.push_back(obstacle.collision_check_start_time_sec > 0.0);
  }

  CollisionQueryVehicleShape shape =
      MakeCollisionTractorShape(ego_geometry, "escape_candidate");
  const std::vector<CollisionQueryVehicleShape> shapes = {shape};

  CollisionQueryPathOptions options;
  options.max_consider_path_s_m = escape_config.max_consider_path_s_m;
  options.lateral_shift_direction = direction_sign;
  options.lateral_shift_m = lateral_shift_m;
  options.lateral_shift_ramp_s =
      DefaultCollisionQueryShiftRampS(lateral_shift_m);
  options.broad_phase_expansion_m = escape_config.required_clearance_m;
  options.stop_on_first_overlap = true;
  options.max_duration_ms = std::max(0.0, RemainingMs(deadline));

  const bool time_cap_enabled =
      std::isfinite(escape_config.candidate_collision_horizon_sec) &&
      escape_config.candidate_collision_horizon_sec >= 0.0;
  if (time_cap_enabled) {
    options.max_consider_time_sec =
        escape_config.candidate_collision_horizon_sec;
  }

  std::vector<WorldModelTrajectoryPoint> t0_points;
  for (const auto& point : trajectory_points) {
    if (!geom::IsFinite(point.x) || !geom::IsFinite(point.y)) {
      continue;
    }
    t0_points.push_back(point);
    break;
  }
  if (!t0_points.empty()) {
    CollisionQueryPathOptions t0_options = options;
    t0_options.stop_on_first_overlap = false;
    const auto t0_result =
        QueryPathCollision(t0_points, objects, shapes, t0_options);
    if (t0_result.timed_out) {
      return 0.0;
    }
    for (const auto& pair : t0_result.pairs) {
      if (pair.object_index >= objects.size()) {
        continue;
      }
      for (const auto& distance : pair.shape_distances) {
        if (distance.clearance_m <= geom::kEpsilon) {
          delayed_checks[pair.object_index] = true;
          break;
        }
      }
    }
  }

  // Group by the original time cap and whether the t=0 overlap delays the
  // check. Prediction times remain relative to the original frame origin.
  std::array<std::vector<CollisionQueryObject>, 2> moving_objects;
  std::array<std::vector<CollisionQueryObject>, 2> static_objects;
  for (std::size_t i = 0; i < objects.size(); ++i) {
    auto& object = objects[i];
    const std::size_t group = delayed_checks[i] ? 1U : 0U;
    if (object.has_velocity) {
      moving_objects[group].emplace_back(std::move(object));
    } else {
      static_objects[group].emplace_back(std::move(object));
    }
  }

  double clearance = std::numeric_limits<double>::infinity();
  for (std::size_t group = 0; group < moving_objects.size(); ++group) {
    CollisionQueryPathOptions moving_options = options;
    moving_options.min_consider_time_sec =
        group == 1U ? kInitialOverlapCollisionCheckStartSec : 0.0;
    CollisionQueryPathOptions static_options = moving_options;
    if (time_cap_enabled) {
      static_options.max_consider_time_sec = kCandidateStaticCollisionHorizonSec;
    }
    clearance = std::min(clearance, QueryMinClearance(
        trajectory_points, moving_objects[group], shapes, moving_options,
        deadline, debug));
    clearance = std::min(clearance, QueryMinClearance(
        trajectory_points, static_objects[group], shapes, static_options,
        deadline, debug));
  }
  return clearance;
}

LateralEscapeOption EvaluateEscapeOption(
    const WorldModel& world_model,
    const EgoModel& ego_model,
    const std::vector<WorldModelTrajectoryPoint>& trajectory_points,
    const std::vector<LateralEscapeObstaclePolygon>& obstacle_polygons,
    const LateralEscapeConfig& escape_config,
    const EgoGeometryConfig& ego_geometry,
    int direction_sign,
    double lateral_shift_m,
    const SteadyClock::time_point& deadline,
    LateralEscapeSideDebug* debug,
    const LateralEscapeQuinticStitch& prev_stitch,
    double max_lateral_acceleration_mps2,
    LateralEscapeQuinticStitch* selected_stitch,
    const LateralEscapePathPlan* planned_path = nullptr) {
  LateralEscapeOption option;
  if (debug != nullptr) {
    ++debug->evaluation_count;
  }
  option.direction = direction_sign;
  option.lateral_shift_m = std::max(0.0, lateral_shift_m);

  const auto path_start = SteadyClock::now();
  const auto plan = planned_path != nullptr ? *planned_path
      : PlanLateralEscapeAvoidancePath(
      world_model, ego_model, trajectory_points, direction_sign,
      option.lateral_shift_m, escape_config, prev_stitch,
      max_lateral_acceleration_mps2);
  option.avoidance_path = plan.points;
  option.target_l_m = plan.target_l_m;
  // Keep the analytic peak even when planning rejects the candidate before
  // dynamics validation; rejected paths are still shown in the visualizer.
  option.max_lateral_acceleration_mps2 = plan.max_frenet_ay_mps2;
  if (selected_stitch != nullptr) {
    *selected_stitch = plan.stitch;
  }
  if (debug != nullptr) {
    debug->avoidance_path_build_ms += ElapsedMs(path_start);
  }
  if (option.avoidance_path.size() < 2) {
    option.valid = false;
    option.blocked_reason = plan.reject_reason.empty()
                                ? "ltcp avoidance path empty"
                                : plan.reject_reason;
    return option;
  }
  if (!plan.reject_reason.empty()) {
    option.valid = false;
    option.blocked_reason = plan.reject_reason;
    return option;
  }
  const auto planned_trajectory = ToTrajectoryPoints(option.avoidance_path);
  option.drivable = true;

  const auto clearance_start = SteadyClock::now();
  option.clearance_m = ComputeClearanceToPolygons(
      planned_trajectory, obstacle_polygons, escape_config, ego_geometry,
      direction_sign, 0.0, deadline, debug);
  if (debug != nullptr) {
    debug->obstacle_clearance_ms += ElapsedMs(clearance_start);
  }
  if (SearchTimedOut(deadline)) {
    option.valid = false;
    option.blocked_reason = "lateral escape search timeout";
    return option;
  }
  option.valid = !std::isfinite(option.clearance_m) ||
                 option.clearance_m > geom::kEpsilon;
  return option;
}

LateralEscapeOption SearchMinimumValidEscapeOption(
    const WorldModel& world_model,
    const EgoModel& ego_model,
    const std::vector<WorldModelTrajectoryPoint>& planning_trajectory,
    const std::vector<WorldModelTrajectoryPoint>& trajectory_points,
    const std::vector<LateralEscapeObstaclePolygon>& obstacle_polygons,
    const LateralEscapeConfig& escape_config,
    const EgoGeometryConfig& ego_geometry,
    const EgoCapabilityLimits& capability_limits,
    const TrailerCollisionConfig& trailer_config,
    int direction_sign,
    const SteadyClock::time_point& deadline,
    LateralEscapeSideDebug* debug,
    std::vector<LateralEscapeSideDebug>* candidates) {
  constexpr double kCoarseStepM = 0.2;
  const double max_shift_m = std::max(0.0, escape_config.lateral_shift_m);
  LateralEscapeOption best_option;
  best_option.direction = direction_sign;
  if (max_shift_m <= geom::kEpsilon) {
    return best_option;
  }

  for (double shift_m = kCoarseStepM;
       shift_m <= max_shift_m + geom::kEpsilon;
       shift_m += kCoarseStepM) {
    if (SearchTimedOut(deadline)) {
      if (best_option.blocked_reason.empty()) {
        best_option.blocked_reason = "lateral escape search timeout";
      }
      return best_option;
    }
    const double bounded_shift_m = std::min(shift_m, max_shift_m);
    LateralEscapeOption option = EvaluateEscapeOption(
        world_model, ego_model, trajectory_points, obstacle_polygons,
        escape_config, ego_geometry, direction_sign, bounded_shift_m,
        deadline, debug, {},
        capability_limits.valid
            ? capability_limits.max_lateral_acceleration_mps2
            : 0.0,
        nullptr);
    if (option.valid) {
      const auto dynamics = ValidateLateralEscapeDynamics(
          ego_model, planning_trajectory, world_model, capability_limits,
          escape_config, trailer_config, obstacle_polygons, deadline, debug,
          &option.avoidance_path);
      option.dynamics_valid = dynamics.dynamics_valid;
      option.trailer_trajectory_valid =
          dynamics.trailer_trajectory_valid;
      option.max_abs_curvature = dynamics.max_abs_curvature;
      option.max_lateral_acceleration_mps2 =
          std::max(option.max_lateral_acceleration_mps2,
                   dynamics.max_lateral_acceleration_mps2);
      option.max_abs_steering_feedforward_deg =
          dynamics.max_abs_steering_feedforward_deg;
      option.max_abs_steering_rate_degps =
          dynamics.max_abs_steering_rate_degps;
      option.max_abs_articulation_angle_deg =
          dynamics.max_abs_articulation_angle_deg;
      option.max_abs_articulation_rate_degps =
          dynamics.max_abs_articulation_rate_degps;
      option.trailer_obstacle_clearance_m =
          dynamics.trailer_obstacle_clearance_m;
      option.trailer_restricted_line_clearance_m =
          dynamics.trailer_restricted_line_clearance_m;
      option.valid = dynamics.valid;
      if (!dynamics.valid) {
        option.blocked_reason = dynamics.blocked_reason;
      }
    }

    if (candidates != nullptr) {
      LateralEscapeSideDebug candidate_debug;
      FillLateralEscapeSideDebug(option, &candidate_debug);
      candidates->emplace_back(std::move(candidate_debug));
    }

    if (IsBetterLateralEscapeOption(option, best_option)) {
      best_option = option;
    }
    if (OptionRejectedForLateralAcceleration(option)) {
      if (debug != nullptr && debug->blocked_reason.find("side pruned") ==
                                  std::string::npos) {
        debug->blocked_reason =
            option.blocked_reason + "; side pruned: excessive lateral acceleration";
      }
      break;
    }
  }

  return best_option;
}

}  // namespace

LateralEscapeOption EvaluateLateralEscapeOptionWithDynamics(
    const WorldModel& world_model,
    const EgoModel& ego_model,
    const std::vector<WorldModelTrajectoryPoint>& planning_trajectory,
    const std::vector<WorldModelTrajectoryPoint>& trajectory_points,
    const std::vector<LateralEscapeObstaclePolygon>& obstacle_polygons,
    const LateralEscapeConfig& escape_config,
    const EgoGeometryConfig& ego_geometry,
    const EgoCapabilityLimits& capability_limits,
    const TrailerCollisionConfig& trailer_config,
    int direction_sign,
    double lateral_shift_m,
    const SteadyClock::time_point& deadline,
    LateralEscapeSideDebug* debug,
    const LateralEscapeQuinticStitch& prev_stitch,
    LateralEscapeQuinticStitch* selected_stitch,
    const LateralEscapePathPlan* planned_path) {
  auto option = EvaluateEscapeOption(
      world_model, ego_model, trajectory_points, obstacle_polygons,
      escape_config, ego_geometry, direction_sign, lateral_shift_m,
      deadline, debug, prev_stitch,
      capability_limits.valid ? capability_limits.max_lateral_acceleration_mps2
                              : 0.0,
      selected_stitch, planned_path);
  if (!option.valid) {
    return option;
  }
  const auto dynamics = ValidateLateralEscapeDynamics(
      ego_model, planning_trajectory, world_model, capability_limits,
      escape_config, trailer_config, obstacle_polygons, deadline, debug,
      &option.avoidance_path);
  option.dynamics_valid = dynamics.dynamics_valid;
  option.trailer_trajectory_valid = dynamics.trailer_trajectory_valid;
  option.max_abs_curvature = dynamics.max_abs_curvature;
  option.max_lateral_acceleration_mps2 =
      std::max(option.max_lateral_acceleration_mps2,
               dynamics.max_lateral_acceleration_mps2);
  option.max_abs_steering_feedforward_deg =
      dynamics.max_abs_steering_feedforward_deg;
  option.max_abs_steering_rate_degps = dynamics.max_abs_steering_rate_degps;
  option.max_abs_articulation_angle_deg =
      dynamics.max_abs_articulation_angle_deg;
  option.max_abs_articulation_rate_degps =
      dynamics.max_abs_articulation_rate_degps;
  option.trailer_obstacle_clearance_m =
      dynamics.trailer_obstacle_clearance_m;
  option.trailer_restricted_line_clearance_m =
      dynamics.trailer_restricted_line_clearance_m;
  option.valid = dynamics.valid;
  option.blocked_reason = dynamics.valid ? "" : dynamics.blocked_reason;
  return option;
}

LateralEscapeOption EvaluateBestLateralEscapeOptionWithDynamics(
    const WorldModel& world_model,
    const EgoModel& ego_model,
    const std::vector<WorldModelTrajectoryPoint>& planning_trajectory,
    const std::vector<WorldModelTrajectoryPoint>& trajectory_points,
    const std::vector<LateralEscapeObstaclePolygon>& obstacle_polygons,
    const LateralEscapeConfig& escape_config,
    const EgoGeometryConfig& ego_geometry,
    const EgoCapabilityLimits& capability_limits,
    const TrailerCollisionConfig& trailer_config,
    int direction_sign,
    const SteadyClock::time_point& deadline,
    LateralEscapeSideDebug* debug,
    std::vector<LateralEscapeSideDebug>* candidates) {
  return SearchMinimumValidEscapeOption(
      world_model, ego_model, planning_trajectory, trajectory_points,
      obstacle_polygons, escape_config, ego_geometry, capability_limits,
      trailer_config, direction_sign, deadline, debug, candidates);
}

LateralEscapeOption EvaluateBestLateralEscapeOption(
    const WorldModel& world_model,
    const std::vector<WorldModelTrajectoryPoint>& trajectory_points,
    const std::vector<LateralEscapeObstaclePolygon>& obstacle_polygons,
    const LateralEscapeConfig& escape_config,
    const EgoGeometryConfig& ego_geometry,
    int direction_sign,
    const SteadyClock::time_point& deadline,
    LateralEscapeSideDebug* debug,
    std::vector<LateralEscapeSideDebug>* candidates) {
  return EvaluateBestLateralEscapeOptionWithDynamics(
      world_model, EgoModel{}, {}, trajectory_points, obstacle_polygons,
      escape_config, ego_geometry, EgoCapabilityLimits{},
      TrailerCollisionConfig{}, direction_sign, deadline, debug, candidates);
}

}  // namespace safety_guardian
}  // namespace deepway
