/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/action/lateral_escape/lateral_escape_dynamics.h"

#include <algorithm>
#include <cmath>
#include <sstream>
#include <utility>

#include "common/geometry/collision_query_engine.h"
#include "common/geometry/geometry2d.h"
#include "common/geometry/trailer_kinematics.h"
#include "tasks/action/lateral_escape/lateral_escape_lane.h"
#include "tasks/action/lateral_escape/lateral_escape_path.h"

namespace deepway {
namespace safety_guardian {
namespace {

namespace geom = ::deepway::safety_guardian::geometry;

constexpr double kPi = 3.14159265358979323846;
constexpr double kRadToDeg = 180.0 / kPi;
constexpr double kMinSpeedForTimingMps = 0.5;

bool SearchTimedOut(
    const std::chrono::steady_clock::time_point& deadline) {
  return std::chrono::steady_clock::now() >= deadline;
}

double PositiveOr(double value, double fallback) {
  return std::isfinite(value) && value > geom::kEpsilon ? value : fallback;
}

double PointSpeed(const LateralEscapePathPoint& point,
                  double fallback_speed_mps) {
  if (std::isfinite(point.v) && point.v > geom::kEpsilon) {
    return point.v;
  }
  return std::max(0.0, fallback_speed_mps);
}

double SegmentTime(const LateralEscapePathPoint& previous,
                   const LateralEscapePathPoint& current,
                   double segment_length_m,
                   double fallback_speed_mps) {
  const double relative_time_delta =
      current.relative_time - previous.relative_time;
  if (std::isfinite(relative_time_delta) &&
      relative_time_delta > geom::kEpsilon) {
    return relative_time_delta;
  }
  const double speed =
      std::max(kMinSpeedForTimingMps,
               0.5 * (PointSpeed(previous, fallback_speed_mps) +
                      PointSpeed(current, fallback_speed_mps)));
  return segment_length_m / speed;
}

geom::Point2D HitchPosition(const LateralEscapePathPoint& point,
                            double rear_axle_to_hitch_m) {
  return geom::HitchFromTractorRearAxle(point.x, point.y, point.theta,
                                        rear_axle_to_hitch_m);
}

std::vector<WorldModelTrajectoryPoint> BuildTrailerTrajectory(
    const EgoModel& ego_model,
    const LateralEscapeConfig& escape_config,
    const TrailerCollisionConfig& trailer_config,
    double fallback_speed_mps,
    LateralEscapeDynamicsResult* result,
    std::vector<LateralEscapePathPoint>* path) {
  std::vector<WorldModelTrajectoryPoint> trailer_trajectory;
  if (result == nullptr || path == nullptr || path->empty()) {
    return trailer_trajectory;
  }
  double trailer_heading = 0.0;
  // Initial heading from TrailerDetection via EgoModel (planning-independent).
  if (!geom::ResolveInitialTrailerHeading(ego_model, path->front().theta,
                                          &trailer_heading)) {
    result->blocked_reason = "trailer initial articulation unavailable";
    return trailer_trajectory;
  }

  const double rear_axle_to_hitch_m =
      std::max(0.0, trailer_config.tractor_rear_axle_to_hitch_m);
  const double trailer_length_m =
      PositiveOr(trailer_config.hitch_to_trailer_axle_m, 9.0);
  const double max_angle_deg =
      PositiveOr(escape_config.max_abs_articulation_angle_deg, 45.0);
  const double max_rate_degps =
      PositiveOr(escape_config.max_abs_articulation_rate_degps, 25.0);

  trailer_trajectory.reserve(path->size());
  geom::Point2D previous_hitch =
      HitchPosition(path->front(), rear_axle_to_hitch_m);
  double previous_articulation = geom::NormalizeAngle(
      path->front().theta - trailer_heading);

  for (std::size_t i = 0; i < path->size(); ++i) {
    auto& point = (*path)[i];
    const geom::Point2D hitch =
        HitchPosition(point, rear_axle_to_hitch_m);
    if (i > 0) {
      geom::IntegrateTrailerHeading(previous_hitch, hitch, trailer_length_m,
                                    &trailer_heading);
    }

    const double articulation =
        geom::NormalizeAngle(point.theta - trailer_heading);
    const double articulation_deg = std::fabs(articulation) * kRadToDeg;
    result->max_abs_articulation_angle_deg =
        std::max(result->max_abs_articulation_angle_deg, articulation_deg);
    if (articulation_deg > max_angle_deg) {
      result->blocked_reason =
          "trailer articulation angle exceeds configured limit";
      return std::vector<WorldModelTrajectoryPoint>{};
    }
    if (i > 0) {
      const double segment_length =
          std::hypot(point.x - (*path)[i - 1].x,
                     point.y - (*path)[i - 1].y);
      const double delta_time =
          SegmentTime((*path)[i - 1], point, segment_length,
                      fallback_speed_mps);
      const double articulation_rate_degps =
          std::fabs(geom::NormalizeAngle(
              articulation - previous_articulation)) *
          kRadToDeg / std::max(delta_time, geom::kEpsilon);
      result->max_abs_articulation_rate_degps =
          std::max(result->max_abs_articulation_rate_degps,
                   articulation_rate_degps);
      if (articulation_rate_degps > max_rate_degps) {
        result->blocked_reason =
            "trailer articulation rate exceeds configured limit";
        return std::vector<WorldModelTrajectoryPoint>{};
      }
    }

    point.trailer_state_valid = true;
    point.trailer_x =
        hitch.x - trailer_length_m * std::cos(trailer_heading);
    point.trailer_y =
        hitch.y - trailer_length_m * std::sin(trailer_heading);
    point.trailer_heading = trailer_heading;
    point.articulation_angle = articulation;

    WorldModelTrajectoryPoint trailer_point;
    trailer_point.x = point.trailer_x;
    trailer_point.y = point.trailer_y;
    trailer_point.theta = trailer_heading;
    trailer_point.s = point.s;
    trailer_point.v = PointSpeed(point, fallback_speed_mps);
    trailer_point.relative_time = point.relative_time;
    trailer_point.articulation_angle_valid = true;
    trailer_point.articulation_angle_rad = articulation;
    trailer_trajectory.emplace_back(std::move(trailer_point));

    previous_hitch = hitch;
    previous_articulation = articulation;
  }
  return trailer_trajectory;
}

std::vector<CollisionQueryObject> BuildCollisionObjects(
    const std::vector<LateralEscapeObstaclePolygon>& obstacle_polygons) {
  std::vector<CollisionQueryObject> objects;
  objects.reserve(obstacle_polygons.size());
  for (const auto& obstacle : obstacle_polygons) {
    CollisionQueryObject object;
    object.id = obstacle.source_id.empty()
                    ? ("escape_dynamics_obstacle:" +
                       std::to_string(objects.size()))
                    : obstacle.source_id;
    object.index = objects.size();
    object.polygon = obstacle.polygon;
    object.has_velocity = obstacle.has_velocity;
    object.vx = obstacle.vx;
    object.vy = obstacle.vy;
    object.has_acceleration = obstacle.has_acceleration;
    object.ax = obstacle.ax;
    object.ay = obstacle.ay;
    objects.emplace_back(std::move(object));
  }
  return objects;
}

bool ValidateTrailerClearance(
    const WorldModel& world_model,
    const LateralEscapeConfig& escape_config,
    const TrailerCollisionConfig& trailer_config,
    const std::vector<LateralEscapeObstaclePolygon>& obstacle_polygons,
    const std::vector<WorldModelTrajectoryPoint>& trailer_trajectory,
    const std::chrono::steady_clock::time_point& deadline,
    LateralEscapeSideDebug* debug,
    LateralEscapeDynamicsResult* result) {
  if (result == nullptr || trailer_trajectory.empty()) {
    return false;
  }
  const double required_clearance_m =
      std::max(0.0, escape_config.trailer_required_clearance_m);
  if (!obstacle_polygons.empty()) {
    CollisionQueryVehicleShape trailer_shape;
    trailer_shape.label = "escape_trailer";
    trailer_shape.body = "TRAILER";
    trailer_shape.ego_half_width_m = trailer_config.trailer_half_width_m;
    trailer_shape.ego_front_offset_m = trailer_config.trailer_front_offset_m;
    trailer_shape.ego_rear_offset_m = trailer_config.trailer_rear_offset_m;
    trailer_shape.lateral_buffer_m = escape_config.lateral_buffer_m;

    CollisionQueryPathOptions options;
    options.max_consider_path_s_m = escape_config.max_consider_path_s_m;
    options.broad_phase_expansion_m = required_clearance_m;
    options.stop_on_first_overlap = true;
    options.max_duration_ms = std::max(
        0.0, std::chrono::duration<double, std::milli>(
                 deadline - std::chrono::steady_clock::now()).count());
    const auto query = QueryPathCollision(
        trailer_trajectory, BuildCollisionObjects(obstacle_polygons),
        std::vector<CollisionQueryVehicleShape>{trailer_shape}, options);
    if (query.timed_out) {
      result->blocked_reason =
          "trailer collision validation timeout";
      return false;
    }
    const auto* shape_result = query.FindShape("escape_trailer");
    if (shape_result != nullptr) {
      if (debug != nullptr) {
        debug->obstacle_precise_distance_count +=
            shape_result->precise_distance_count;
      }
      result->trailer_obstacle_clearance_m =
          shape_result->min_clearance_m;
      if (shape_result->has_overlap ||
          shape_result->min_clearance_m < required_clearance_m) {
        result->blocked_reason =
            "trailer obstacle/OCC clearance too small";
        return false;
      }
    }
  }

  PredictionObstacleCollisionConfig trailer_shape_config;
  trailer_shape_config.ego_half_width_m =
      trailer_config.trailer_half_width_m;
  trailer_shape_config.ego_front_offset_m =
      trailer_config.trailer_front_offset_m;
  trailer_shape_config.ego_rear_offset_m =
      trailer_config.trailer_rear_offset_m;
  const auto swept_polygons = BuildLateralEscapeShiftedSweptPolygons(
      trailer_trajectory, escape_config, trailer_shape_config, 1, 0.0);
  const auto lane_check = CheckLateralEscapeLaneConstraints(
      world_model, swept_polygons, escape_config, deadline, debug);
  result->trailer_restricted_line_clearance_m =
      lane_check.min_clearance_m;
  if (!lane_check.valid) {
    result->blocked_reason =
        "trailer " + lane_check.blocked_reason;
    return false;
  }
  return true;
}

}  // namespace

LateralEscapeDynamicsResult ValidateLateralEscapeDynamics(
    const EgoModel& ego_model,
    const std::vector<WorldModelTrajectoryPoint>& planning_trajectory,
    const WorldModel& world_model,
    const EgoCapabilityLimits& capability_limits,
    const LateralEscapeConfig& escape_config,
    const TrailerCollisionConfig& trailer_config,
    const std::vector<LateralEscapeObstaclePolygon>& obstacle_polygons,
    const std::chrono::steady_clock::time_point& deadline,
    LateralEscapeSideDebug* debug,
    std::vector<LateralEscapePathPoint>* path) {
  (void)planning_trajectory;
  LateralEscapeDynamicsResult result;
  result.trailer_jointed =
      ego_model.HasChassis() && ego_model.Chassis().trailer_jointed;
  result.trailer_trajectory_valid = !result.trailer_jointed;
  if (path == nullptr || path->size() < 2) {
    result.blocked_reason = "insufficient maneuver trajectory";
    return result;
  }
  if (!escape_config.dynamics_validation_enabled) {
    result.valid = true;
    result.blocked_reason =
        "dynamics validation disabled; geometric plan only";
    return result;
  }
  if (SearchTimedOut(deadline)) {
    result.blocked_reason = "lateral escape dynamics validation timeout";
    return result;
  }

  const double wheel_base_m =
      PositiveOr(escape_config.tractor_wheel_base_m, 5.0);
  const double steering_ratio =
      PositiveOr(escape_config.steering_ratio, 18.0);
  const double fallback_speed_mps =
      ego_model.HasChassis()
          ? std::max(0.0, ego_model.Chassis().speed_mps)
          : std::max(0.0, capability_limits.speed_mps);
  const double max_lateral_acceleration_mps2 =
      PositiveOr(capability_limits.max_lateral_acceleration_mps2, 3.0);
  const double max_abs_steering_deg =
      PositiveOr(capability_limits.max_abs_steering_deg, 540.0);
  const double max_abs_steering_rate_degps =
      PositiveOr(capability_limits.max_abs_steering_rate_degps, 495.0);

  double previous_steering_deg = 0.0;
  for (std::size_t i = 0; i < path->size(); ++i) {
    if (SearchTimedOut(deadline)) {
      result.blocked_reason =
          "lateral escape dynamics validation timeout";
      return result;
    }
    auto& point = (*path)[i];
    const std::size_t previous_index = i == 0 ? 0 : i - 1;
    const std::size_t next_index = i == 0 ? 1 : i;
    const auto& previous = (*path)[previous_index];
    const auto& next = (*path)[next_index];
    const double segment_length =
        std::hypot(next.x - previous.x, next.y - previous.y);
    const double curvature =
        segment_length > geom::kEpsilon
            ? geom::NormalizeAngle(next.theta - previous.theta) /
                  segment_length
            : 0.0;
    const double speed_mps = PointSpeed(point, fallback_speed_mps);
    const double lateral_acceleration_mps2 =
        speed_mps * speed_mps * std::fabs(curvature);
    const double steering_feedforward_deg =
        std::atan(wheel_base_m * curvature) * steering_ratio * kRadToDeg;

    point.curvature = curvature;
    point.steering_feedforward = steering_feedforward_deg;
    if (i > 0) {
      const double delta_time =
          SegmentTime((*path)[i - 1], point, segment_length,
                      fallback_speed_mps);
      point.acceleration =
          (PointSpeed(point, fallback_speed_mps) -
           PointSpeed((*path)[i - 1], fallback_speed_mps)) /
          std::max(delta_time, geom::kEpsilon);
      const double steering_rate_degps =
          std::fabs(steering_feedforward_deg - previous_steering_deg) /
          std::max(delta_time, geom::kEpsilon);
      result.max_abs_steering_rate_degps =
          std::max(result.max_abs_steering_rate_degps,
                   steering_rate_degps);
      if (steering_rate_degps > max_abs_steering_rate_degps) {
        result.blocked_reason =
            "steering rate exceeds capability limit";
        return result;
      }
    }
    result.max_abs_curvature =
        std::max(result.max_abs_curvature, std::fabs(curvature));
    result.max_lateral_acceleration_mps2 =
        std::max(result.max_lateral_acceleration_mps2,
                 lateral_acceleration_mps2);
    result.max_abs_steering_feedforward_deg =
        std::max(result.max_abs_steering_feedforward_deg,
                 std::fabs(steering_feedforward_deg));
    if (lateral_acceleration_mps2 > max_lateral_acceleration_mps2) {
      result.blocked_reason =
          "lateral acceleration exceeds capability limit";
      return result;
    }
    if (std::fabs(steering_feedforward_deg) >
        max_abs_steering_deg) {
      result.blocked_reason =
          "steering feedforward exceeds capability limit";
      return result;
    }
    point.dynamics_valid = true;
    previous_steering_deg = steering_feedforward_deg;
  }
  result.dynamics_valid = true;

  if (result.trailer_jointed) {
    if (!trailer_config.enabled) {
      result.blocked_reason =
          "jointed trailer validation is disabled";
      return result;
    }
    const auto trailer_trajectory = BuildTrailerTrajectory(
        ego_model, escape_config, trailer_config, fallback_speed_mps, &result,
        path);
    if (trailer_trajectory.size() != path->size()) {
      return result;
    }
    if (!ValidateTrailerClearance(
            world_model, escape_config, trailer_config,
            obstacle_polygons, trailer_trajectory, deadline, debug,
            &result)) {
      return result;
    }
    result.trailer_trajectory_valid = true;
  }

  result.valid =
      result.dynamics_valid && result.trailer_trajectory_valid;
  if (result.valid) {
    std::ostringstream reason;
    reason << "dynamics feasible: max_curvature="
           << result.max_abs_curvature
           << " max_lateral_acceleration_mps2="
           << result.max_lateral_acceleration_mps2
           << " max_steering_feedforward_deg="
           << result.max_abs_steering_feedforward_deg;
    if (result.trailer_jointed) {
      reason << " max_articulation_angle_deg="
             << result.max_abs_articulation_angle_deg;
    }
    result.blocked_reason = reason.str();
  }
  return result;
}

}  // namespace safety_guardian
}  // namespace deepway
