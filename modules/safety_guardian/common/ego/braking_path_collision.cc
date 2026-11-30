/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/ego/braking_path_collision.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include "common/ego/ego_predicted_trajectory_builder.h"
#include "common/ego/planning_path_collision.h"
#include "common/frame/frame.h"
#include "common/geometry/collision_rear_filter.h"
#include "common/geometry/prediction_obstacle_path_collision.h"
#include "common/risk/risk_evidence.h"

namespace deepway {
namespace safety_guardian {
namespace {

namespace geom = geometry;

bool PredictionCoversHorizon(const WorldModelObstacle& obstacle,
                             const PredictionObstacleCollisionConfig& config,
                             double horizon) {
  if (obstacle.is_static) return true;
  if (!obstacle.collision_prediction_cached) return false;
  bool has_trajectory = false;
  for (const auto& trajectory : obstacle.collision_prediction_trajectories) {
    if (!std::isfinite(trajectory.probability)) return false;
    if (trajectory.probability < config.min_future_trajectory_probability)
      continue;
    const auto& points = trajectory.points;
    if (points.size() < 2 || points.front().relative_time > geom::kEpsilon ||
        points.back().relative_time + geom::kEpsilon < horizon)
      return false;
    double previous_time = -std::numeric_limits<double>::infinity();
    for (const auto& point : points) {
      if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
          !std::isfinite(point.theta) || !std::isfinite(point.relative_time) ||
          point.relative_time <= previous_time)
        return false;
      previous_time = point.relative_time;
    }
    has_trajectory = true;
  }
  return has_trajectory;
}

WorldModelTrajectoryPoint SamplePath(
    const std::vector<EgoPredictedPathPoint>& path, double s) {
  auto end = std::lower_bound(path.begin(), path.end(), s,
                              [](const EgoPredictedPathPoint& point,
                                 double value) { return point.s < value; });
  if (end == path.begin()) ++end;
  if (end == path.end()) --end;
  const auto& left = *(end - 1);
  const double ratio = std::clamp((s - left.s) / (end->s - left.s), 0.0, 1.0);
  WorldModelTrajectoryPoint point;
  point.x = left.x + ratio * (end->x - left.x);
  point.y = left.y + ratio * (end->y - left.y);
  point.theta =
      left.theta + ratio * geom::NormalizeAngle(end->theta - left.theta);
  point.kappa = left.kappa + ratio * (end->kappa - left.kappa);
  point.s = s;
  return point;
}

BrakingPathCollisionResult EvaluateBrakingPathCollisionImpl(
    const Frame& frame, const SafetyGuardianConfig& config, double decel,
    const std::vector<WorldModelTrajectoryPoint>* escape_path,
    bool rear_only = false, double strict_rear_horizon = 0.0) {
  BrakingPathCollisionResult result;
  result.deceleration_mps2 = decel;
  const bool strict_rear = strict_rear_horizon > 0.0;
  if (strict_rear) {
    const auto& topic = frame.input_snapshot().prediction;
    const double age = frame.timestamp_sec() - topic.last_receive_time_sec;
    result.reason = "rear perception unavailable or stale";
    if (!topic.received || !std::isfinite(age) || age < 0.0 ||
        age > config.world_model.topic_timeout_sec ||
        frame.world_model().HasUnalignedObstacleGeometry()) return result;
  }
  result.reason = "braking path unavailable";
  const auto& ego = frame.ego_model();
  const double speed = ego.SpeedMpsOr(std::numeric_limits<double>::quiet_NaN());
  if (!ego.HasState() || !frame.world_model().valid || !std::isfinite(speed) ||
      speed < 0.0 || !std::isfinite(decel) || decel <= geom::kEpsilon)
    return result;
  const double delay = config.lon_brake.response_time_sec;
  const double reaction =
      ego.HasCapabilityLimits()
          ? ego.CapabilityLimits().brake_reaction_time_sec
          : config.ego_capability_limits.brake_reaction_time_sec;
  if (!std::isfinite(delay) || delay < 0.0 || !std::isfinite(reaction) ||
      reaction < 0.0 || !std::isfinite(ego.State().acceleration_mps2))
    return result;
  result.response_time_sec = std::max(delay, reaction);
  // Do not assume an existing measured deceleration persists during the delay.
  const double initial_accel = std::max(0.0, ego.State().acceleration_mps2);
  const double brake_speed = speed + initial_accel * result.response_time_sec;
  const double delay_s =
      speed * result.response_time_sec +
      0.5 * initial_accel * result.response_time_sec * result.response_time_sec;
  const double stop_time = result.response_time_sec + brake_speed / decel;
  double horizon =
      std::max({stop_time, config.ego_predicted_trajectory.max_horizon_sec,
                config.lateral_escape.planning_collision_ttc_sec});
  for (const auto& evidence :
       frame.safety_codriver_model().risk_ledger.evidences()) {
    if (rear_only || evidence.type == RiskType::REAR_FAST_APPROACH ||
        EvidenceDirection(evidence) == RiskDirection::REAR) {
      continue;
    }
    const auto* details =
        std::get_if<ObstacleCollisionDetails>(&evidence.details);
    if (evidence.severity >= RiskSeverity::IMMINENT && details != nullptr &&
        std::isfinite(details->ttc_sec) && details->ttc_sec >= 0.0 &&
        details->ttc_sec < 1.0e8)
      horizon = std::max(horizon, details->ttc_sec);
  }
  const double prediction_horizon =
      config.prediction_obstacle_collision.future_trajectory_horizon_sec;
  if (rear_only && std::isfinite(prediction_horizon)) {
    // Side-squeeze fallback only considers rear contacts in the next 3 s.
    horizon = strict_rear ? strict_rear_horizon
                          : std::min(3.0, prediction_horizon);
  }
  result.horizon_sec = horizon;
  result.reason = "braking prediction horizon insufficient";
  const double dt = config.ego_predicted_trajectory.sample_dt_sec;
  if (!std::isfinite(horizon) || !std::isfinite(dt) || dt <= 0.0 ||
      !std::isfinite(prediction_horizon) || horizon <= 0.0 ||
      horizon > prediction_horizon + geom::kEpsilon)
    return result;

  // The live primary path includes tracking correction. Never use an SG escape
  // path to prove a pure longitudinal response is sufficient.
  const auto& active = ego.PredictedTrajectory();
  const auto& baseline =
      active.HasPathGeometry() &&
              active.source != EgoPredictedTrajectorySource::SAFETY_GUARDIAN
          ? active
          : ego.planning_ego_predicted_trajectory;
  result.reason = "primary path unavailable for braking";
  if (escape_path == nullptr &&
      (!baseline.HasPathGeometry() ||
       baseline.source == EgoPredictedTrajectorySource::SAFETY_GUARDIAN))
    return result;
  EgoPredictedTrajectory projected;
  BuildEgoPredictedTrajectory(
      ego,
      escape_path != nullptr ? *escape_path : baseline.PathPointsAsTrajectory(),
      EgoLongitudinalMotionEstimate{}, config.ego_predicted_trajectory,
      config.ego_geometry, config.ego_geometry.trailer, &projected);
  auto path = projected.path_points;
  const double brake_time = std::clamp(horizon - result.response_time_sec,
                                       0.0, brake_speed / decel);
  const double required_s =
      rear_only && horizon < result.response_time_sec
          ? speed * horizon + 0.5 * initial_accel * horizon * horizon
          : delay_s + brake_speed * brake_time - 0.5 * decel * brake_time * brake_time;
  if (path.size() < 2) return result;
  for (std::size_t i = 1; i < path.size(); ++i) {
    if (!std::isfinite(path[i].s) || path[i].s <= path[i - 1].s) return result;
  }
  if (path.back().s + geom::kEpsilon < required_s) {
    if (!strict_rear) return result;
    // Strong-brake rear check may run when planning has already shortened to a
    // braking stop; extend along the tail tangent to cover required_s.
    const auto& tail = path.back();
    if (!std::isfinite(tail.x) || !std::isfinite(tail.y) ||
        !std::isfinite(tail.theta)) {
      return result;
    }
    const double extra_s = required_s - tail.s;
    EgoPredictedPathPoint extended = tail;
    extended.x = tail.x + extra_s * std::cos(tail.theta);
    extended.y = tail.y + extra_s * std::sin(tail.theta);
    extended.s = required_s;
    extended.kappa = 0.0;
    path.push_back(extended);
  }

  const auto& world = frame.world_model();
  const auto& obstacles = world.HasProcessedPredictionObstacles()
                              ? world.QueryProcessedPredictionObstacles()
                              : world.QueryPredictionObstacles();
  for (const auto& evidence :
       frame.safety_codriver_model().risk_ledger.evidences()) {
    if (rear_only || evidence.severity < RiskSeverity::IMMINENT ||
        !IsObstacleRiskType(evidence.type) ||
        evidence.type == RiskType::REAR_FAST_APPROACH ||
        EvidenceDirection(evidence) == RiskDirection::REAR)
      continue;
    const std::string target = EvidenceTargetId(evidence);
    if (target.empty() || evidence.type == RiskType::OCC_BODY_COLLISION)
      continue;
    result.reason = "risk target unavailable for braking";
    if (std::none_of(obstacles.begin(), obstacles.end(),
                     [&](const WorldModelObstacle& obstacle) {
                       return std::to_string(obstacle.id) == target &&
                              obstacle.x <= config.prediction_obstacle_collision
                                                .max_consider_distance_m;
                     }))
      return result;
  }
  const bool jointed = ego.HasChassis() && ego.Chassis().trailer_jointed;
  if (strict_rear && jointed && !config.ego_geometry.trailer.enabled) {
    result.reason = "attached trailer geometry disabled";
    return result;
  }
  const double rear_x = collision_rear_filter::ActiveRearLongitudinalX(
      jointed, config.ego_geometry.trailer,
      config.ego_geometry.ego_rear_offset_m);
  // Only vehicles whose current body reaches behind the active rear bumper
  // participate in the new rear check. Do not validate unrelated front/side
  // targets (including the platoon lead proxy) as rear perception evidence.
  std::vector<WorldModelObstacle> rear_obstacles;
  if (strict_rear) {
    for (const auto& obstacle : obstacles) {
      if (obstacle.type != WorldModelObstacle::ObstacleType::VEHICLE) continue;
      double min_x = obstacle.x;
      if (std::isfinite(obstacle.heading) && std::isfinite(obstacle.length) &&
          obstacle.length > 0.0 && std::isfinite(obstacle.width) &&
          obstacle.width > 0.0) {
        min_x -= 0.5 * (obstacle.length * std::abs(std::cos(obstacle.heading)) +
                        obstacle.width * std::abs(std::sin(obstacle.heading)));
      }
      // Unknown rear geometry must still reach validation and fail closed.
      if (std::isfinite(min_x) && min_x > rear_x) continue;
      rear_obstacles.push_back(obstacle);
    }
  }
  const auto& checked_obstacles = strict_rear ? rear_obstacles : obstacles;
  for (const auto& obstacle : checked_obstacles) {
    if ((!strict_rear && rear_only) ||
        obstacle.x > config.prediction_obstacle_collision.max_consider_distance_m)
      continue;
    geom::Polygon2D polygon;
    result.reason = "obstacle geometry unavailable for braking";
    if (!BuildPredictionObstaclePolygon(obstacle, 0.0, &polygon)) return result;
    if (!strict_rear && escape_path == nullptr &&
        collision_rear_filter::MaxPolygonX(polygon) < rear_x)
      continue;
    if (strict_rear && !obstacle.is_static) {
      const double age = frame.timestamp_sec() - obstacle.measurement_timestamp_sec;
      result.reason = "rear obstacle measurement unavailable or stale";
      if (!obstacle.has_measurement_timestamp || !std::isfinite(age) ||
          age < -config.world_model.prediction_future_tolerance_sec ||
          age > config.world_model.topic_timeout_sec) return result;
    }
    result.reason = "obstacle prediction does not cover braking horizon";
    if (!PredictionCoversHorizon(obstacle, config.prediction_obstacle_collision,
                                 horizon))
      return result;
  }

  std::vector<double> times{0.0, std::min(result.response_time_sec, horizon),
                            std::min(stop_time, horizon), horizon};
  const double sample_dt = std::clamp(dt, 0.05, 0.1);
  for (double t = sample_dt; t < horizon; t += sample_dt) {
    times.push_back(t);
  }
  std::sort(times.begin(), times.end());
  times.erase(std::unique(times.begin(), times.end(),
                          [](double a, double b) {
                            return std::abs(a - b) < geom::kEpsilon;
                          }),
              times.end());
  std::vector<WorldModelTrajectoryPoint> timed;
  for (double t : times) {
    const double moving_time =
        std::clamp(t - result.response_time_sec, 0.0, brake_speed / decel);
    const bool reacting = t < result.response_time_sec;
    const double s = reacting ? speed * t + 0.5 * initial_accel * t * t
                              : delay_s + brake_speed * moving_time -
                                    0.5 * decel * moving_time * moving_time;
    auto point = SamplePath(path, s);
    point.relative_time = t;
    point.v = reacting ? speed + initial_accel * t
                       : std::max(0.0, brake_speed - decel * moving_time);
    point.a = reacting ? initial_accel : (t < stop_time ? -decel : 0.0);
    timed.push_back(point);
  }
  auto trajectory_config = config.ego_predicted_trajectory;
  trajectory_config.max_horizon_sec = horizon;
  trajectory_config.sample_dt_sec = sample_dt;
  BuildEgoPredictedFromTimedTrajectory(
      ego, timed, trajectory_config, config.ego_geometry,
      config.ego_geometry.trailer, &result.trajectory);
  result.reason = "braking body trajectory unavailable";
  if (!result.trajectory.HasTimeTrajectory()) return result;
  if (jointed && config.ego_geometry.trailer.enabled &&
      !result.trajectory.trajectory_samples.front().trailer_valid)
    return result;
  if (strict_rear) {
    HasImminentPredictionObstacleCollision(
        result.trajectory, checked_obstacles, jointed, config, horizon,
        /*exclude_currently_behind_ego=*/false, &result.targets,
        /*allow_yaw_rate_relief=*/false);
  } else {
    QueryResponsePathCollision(result.trajectory, frame, config, horizon,
                               &result.targets, escape_path == nullptr && !rear_only);
  }
  // A rear-end threat caused by braking is not evidence that front collision
  // avoidance requires a lateral maneuver. Rear risk stays in its own ledger.
  if (escape_path == nullptr) {
    result.targets.erase(
        std::remove_if(result.targets.begin(), result.targets.end(),
                       [rear_only, strict_rear, &obstacles](const PathCollisionTarget& target) {
                         const auto region = target.contact_detail.region;
                         const bool rear =
                             region == CollisionContactRegion::REAR ||
                             region == CollisionContactRegion::REAR_LEFT ||
                             region == CollisionContactRegion::REAR_RIGHT;
                         if (!rear_only) return rear;
                         if (!rear || target.source !=
                                          PathCollisionTargetSource::PREDICTION) {
                           return true;
                         }
                         if (strict_rear) return false;
                         return std::none_of(
                             obstacles.begin(), obstacles.end(),
                             [&target](const WorldModelObstacle& obstacle) {
                               return obstacle.id == target.obstacle_id &&
                                      !obstacle.is_static;
                             });
                       }),
        result.targets.end());
  }
  if (std::any_of(result.targets.begin(), result.targets.end(),
                  [](const PathCollisionTarget& target) {
                    return !target.contact_detail.valid;
                  })) {
    result.reason = "braking collision contact unavailable";
    return result;
  }
  result.has_collision = !result.targets.empty();
  result.valid = true;
  result.reason = strict_rear
      ? (result.has_collision ? "braking rear collision" : "braking rear clear")
      : (result.has_collision ? "braking path still collides"
                              : "braking path front/side collision free");
  return result;
}

}  // namespace

BrakingPathCollisionResult EvaluateBrakingPathCollision(
    const Frame& frame, const SafetyGuardianConfig& config, double decel) {
  return EvaluateBrakingPathCollisionImpl(frame, config, decel, nullptr);
}

BrakingPathCollisionResult EvaluateBrakingRearCollision(
    const Frame& frame, const SafetyGuardianConfig& config, double decel) {
  auto rear_config = config;
  rear_config.prediction_obstacle_collision.ignore_behind_trailer_rear_m = 0.0;
  rear_config.lateral_escape.current_escape_occ_enabled = false;
  return EvaluateBrakingPathCollisionImpl(frame, rear_config, decel, nullptr,
                                          /*rear_only=*/true);
}

BrakingPathCollisionResult EvaluateStrongBrakingRearCollision(
    const Frame& frame, const SafetyGuardianConfig& config, double decel) {
  auto rear_config = config;
  rear_config.prediction_obstacle_collision.ignore_behind_trailer_rear_m = 0.0;
  rear_config.lateral_escape.current_escape_occ_enabled = false;
  return EvaluateBrakingPathCollisionImpl(
      frame, rear_config, decel, nullptr, /*rear_only=*/true,
      config.lon_brake.strong_brake.rear_horizon_sec);
}

BrakingPathCollisionResult EvaluateBrakingEscapePathCollision(
    const Frame& frame, const SafetyGuardianConfig& config, double decel,
    const std::vector<WorldModelTrajectoryPoint>& escape_path) {
  // The longitudinal risk policy ignores distant rear targets. A checked
  // lateral/braking escape must also consider those that can catch up before
  // the complete stopping horizon, without changing the normal risk policy.
  auto escape_config = config;
  escape_config.prediction_obstacle_collision.ignore_behind_trailer_rear_m =
      0.0;
  escape_config.occ_collision.ignore_behind_trailer_rear_m = 0.0;
  return EvaluateBrakingPathCollisionImpl(frame, escape_config, decel,
                                          &escape_path);
}

}  // namespace safety_guardian
}  // namespace deepway
