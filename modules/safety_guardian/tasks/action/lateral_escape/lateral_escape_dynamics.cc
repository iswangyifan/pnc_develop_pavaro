/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/action/lateral_escape/lateral_escape_dynamics.h"

#include <algorithm>
#include <cmath>
#include <sstream>

#include "common/geometry/geometry2d.h"
#include "common/truck_config/truck_config_provider.h"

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
  // Zero is a valid speed for the delayed-braking fallback after stopping.
  if (std::isfinite(point.v) && point.v >= 0.0) {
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
  (void)world_model;
  (void)trailer_config;
  (void)obstacle_polygons;
  (void)debug;
  LateralEscapeDynamicsResult result;
  result.trailer_jointed =
      ego_model.HasChassis() && ego_model.Chassis().trailer_jointed;
  result.trailer_trajectory_valid = true;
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
      pnc::TruckConfigProvider::GetConfig().tractor_config().steer_ratio();
  if (!std::isfinite(steering_ratio) || steering_ratio <= geom::kEpsilon) {
    result.blocked_reason = "invalid truck_config steer_ratio";
    return result;
  }
  const double fallback_speed_mps =
      ego_model.HasChassis()
          ? std::max(0.0, ego_model.Chassis().speed_mps)
          : std::max(0.0, capability_limits.speed_mps);
  const double max_lateral_acceleration_mps2 =
      PositiveOr(capability_limits.max_lateral_acceleration_mps2, 3.0);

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
            ? geom::NormalizeAngle(next.theta - previous.theta) / segment_length
            // A stopped vehicle keeps its steering; duplicate spatial samples
            // must not introduce an instantaneous return to zero curvature.
            : previous.curvature;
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
      result.max_abs_steering_rate_degps =
          std::max(result.max_abs_steering_rate_degps,
                   std::fabs(steering_feedforward_deg - previous_steering_deg) /
                       std::max(delta_time, geom::kEpsilon));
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
    point.dynamics_valid = true;
    previous_steering_deg = steering_feedforward_deg;
  }
  result.dynamics_valid = true;
  result.valid = true;
  std::ostringstream reason;
  reason << "dynamics feasible: max_curvature="
         << result.max_abs_curvature
         << " max_lateral_acceleration_mps2="
         << result.max_lateral_acceleration_mps2;
  result.blocked_reason = reason.str();
  return result;
}

}  // namespace safety_guardian
}  // namespace deepway
