/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/geometry/prediction_obstacle_collision_evaluator.h"

#include <algorithm>
#include <chrono>
#include <cmath>

#include "common/ego/planning_path_collision.h"
#include "common/geometry/collision_buffer.h"
#include "common/geometry/collision_decision_stage.h"
#include "common/geometry/collision_rear_filter.h"

namespace deepway {
namespace safety_guardian {
namespace {

namespace geom = geometry;
using SteadyClock = std::chrono::steady_clock;

double ElapsedMs(const SteadyClock::time_point& start) {
  return std::chrono::duration<double, std::milli>(SteadyClock::now() - start)
      .count();
}

void FillBodyCollisionInfo(WorldModelObstacle::CollisionInfo* collision,
                           const CollisionContactDetail& contact,
                           double ttc_sec) {
  if (collision == nullptr || !contact.valid) {
    return;
  }
  collision->evaluated = true;
  collision->has_collision = true;
  collision->contact_region = contact.region;
  collision->ttc_sec =
      geom::IsFinite(contact.time_sec) ? contact.time_sec : ttc_sec;
  collision->collision_x = contact.point.x;
  collision->collision_y = contact.point.y;
  collision->path_s = contact.path_s;
  collision->decision_stage = collision_decision_stage::kPrecise;
  if (!contact.body.empty()) {
    collision->contact_body = contact.body;
  }
}

void FillFutureLateralOverlapInfo(
    const WorldModelObstacle& obstacle, double ego_x, double ego_y,
    double ego_heading, double obstacle_x, double obstacle_y,
    double obstacle_heading, double ego_half_width_m,
    WorldModelObstacle::CollisionInfo* collision) {
  if (collision == nullptr || !collision->has_collision ||
      !std::isfinite(collision->ttc_sec) ||
      collision->ttc_sec <= geom::kEpsilon ||
      collision->contact_body != "TRACTOR" || !std::isfinite(ego_x) ||
      !std::isfinite(ego_y) || !std::isfinite(ego_heading) ||
      !std::isfinite(obstacle_x) || !std::isfinite(obstacle_y) ||
      !std::isfinite(obstacle_heading) || !std::isfinite(obstacle.length) ||
      !std::isfinite(obstacle.width) || obstacle.length <= 0.0 ||
      obstacle.width <= 0.0 || !std::isfinite(ego_half_width_m) ||
      ego_half_width_m <= 0.0) {
    return;
  }
  const double dx = obstacle_x - ego_x;
  const double dy = obstacle_y - ego_y;
  const double center_y =
      -dx * std::sin(ego_heading) + dy * std::cos(ego_heading);
  const double heading = obstacle_heading - ego_heading;
  const double half_y = 0.5 * (std::abs(obstacle.length * std::sin(heading)) +
                               std::abs(obstacle.width * std::cos(heading)));
  const double overlap = std::min(ego_half_width_m, center_y + half_y) -
                         std::max(-ego_half_width_m, center_y - half_y);
  if (std::isfinite(overlap)) {
    collision->future_overlap_valid = true;
    collision->future_lateral_overlap_m = std::max(0.0, overlap);
  }
}

double NonNegative(double value) { return std::max(0.0, value); }

double EstimateLongitudinalClearance(const WorldModelObstacle& obstacle,
                                     const EgoGeometryConfig& ego_geometry) {
  const double obstacle_half_length = NonNegative(obstacle.length) * 0.5;
  return obstacle.x - obstacle_half_length - ego_geometry.ego_front_offset_m;
}

bool IsInEgoDrivingCorridor(const WorldModelObstacle& obstacle,
                            const EgoGeometryConfig& ego_geometry,
                            const PredictionObstacleCollisionConfig& config) {
  if (obstacle.x > config.max_consider_distance_m) {
    return false;
  }
  const double obstacle_half_width = obstacle.width * 0.5;
  const double lateral_limit =
      ego_geometry.ego_half_width_m +
      CollisionBufferOrZero(ego_geometry.collision_buffer_m) +
      obstacle_half_width + CollisionBufferOrZero(config.obstacle_buffer_m);
  return std::fabs(obstacle.y) <= lateral_limit;
}

PredictionObstacleCollisionConfig ConfigWithHorizon(
    const PredictionObstacleCollisionConfig& base, double horizon_sec) {
  PredictionObstacleCollisionConfig config = base;
  config.future_trajectory_horizon_sec = std::max(0.0, horizon_sec);
  return config;
}

PredictionObstacleCollisionEvaluation EvaluateObstacleAgainstEgoTrajectory(
    const WorldModelObstacle& obstacle,
    const EgoPredictedTrajectory& ego_trajectory,
    const EgoGeometryConfig& ego_geometry,
    const PredictionObstacleCollisionConfig& config,
    const TrailerCollisionConfig& trailer_config, bool trailer_jointed,
    PredictionObstacleCollisionDebug* debug) {
  PredictionObstacleCollisionEvaluation eval;
  eval.is_static = obstacle.is_static;
  eval.info.evaluated = true;
  const double evidence_horizon_sec = config.future_trajectory_horizon_sec;
  const bool use_sample_collision = ego_trajectory.HasTimeTrajectory();

  if (obstacle.is_static) {
    const bool in_ego_driving_corridor =
        IsInEgoDrivingCorridor(obstacle, ego_geometry, config);
    eval.longitudinal_clearance =
        EstimateLongitudinalClearance(obstacle, ego_geometry);
    if (!use_sample_collision && !in_ego_driving_corridor) {
      eval.info.decision_stage = collision_decision_stage::kSkipNotInCorridor;
      return eval;
    }

    if (use_sample_collision) {
      const auto path_start = SteadyClock::now();
      if (debug != nullptr) {
        ++debug->static_path_query_count;
      }
      const auto path_clearance = QueryPredictionObstaclePathCollision(
          ego_trajectory, obstacle, ego_geometry, config, trailer_jointed);
      if (debug != nullptr) {
        debug->static_path_ms += ElapsedMs(path_start);
      }
      eval.info.decision_stage = path_clearance.decision_stage;
      if (path_clearance.valid) {
        eval.body_clearance = path_clearance.body_clearance_m;
        eval.buffered_clearance = path_clearance.buffered_clearance_m;
        if (std::isfinite(eval.body_clearance)) {
          eval.geometry_collision_point = path_clearance.closest_point;
          eval.geometry_contact_detail = path_clearance.contact_detail;
          eval.has_geometry_collision_point = true;
        }
      }
    }

    const bool body_overlap = std::isfinite(eval.body_clearance) &&
                              eval.body_clearance <= geom::kEpsilon;
    eval.collision_time_sec =
        eval.geometry_contact_detail.valid
            ? eval.geometry_contact_detail.time_sec
            : (eval.has_geometry_collision_point
                   ? eval.geometry_collision_point.relative_time
                   : 0.0);
    if (!body_overlap || eval.collision_time_sec > evidence_horizon_sec) {
      return eval;
    }
    FillBodyCollisionInfo(&eval.info, eval.geometry_contact_detail,
                          eval.collision_time_sec);
    FillFutureLateralOverlapInfo(
        obstacle, eval.geometry_contact_detail.ego_reference.x,
        eval.geometry_contact_detail.ego_reference.y,
        eval.geometry_contact_detail.ego_heading, obstacle.x, obstacle.y,
        obstacle.heading, ego_geometry.ego_half_width_m, &eval.info);
    return eval;
  }

  const auto future_start = SteadyClock::now();
  if (debug != nullptr) {
    ++debug->dynamic_future_query_count;
  }
  eval.future_result = EvaluatePredictionObstacleFutureCollision(
      obstacle, ego_trajectory, ego_geometry, config, trailer_config,
      trailer_jointed, debug);
  if (debug != nullptr) {
    debug->dynamic_future_ms += ElapsedMs(future_start);
  }
  eval.info.decision_stage = eval.future_result.decision_stage;
  if (eval.future_result.yaw_rate_relieved &&
      eval.future_result.yaw_rate_relieved_time_sec <= evidence_horizon_sec) {
    eval.info.yaw_rate_relieved = true;
    eval.info.yaw_rate_relieved_ttc_sec =
        eval.future_result.yaw_rate_relieved_time_sec;
  }
  const bool future_body_overlap =
      eval.future_result.valid &&
      eval.future_result.body_clearance_m <= geom::kEpsilon &&
      eval.future_result.time_sec <= evidence_horizon_sec;
  if (future_body_overlap) {
    FillBodyCollisionInfo(&eval.info, eval.future_result.contact_detail,
                          eval.future_result.time_sec);
    FillFutureLateralOverlapInfo(
        obstacle, eval.future_result.ego_x, eval.future_result.ego_y,
        eval.future_result.ego_heading, eval.future_result.obstacle_x,
        eval.future_result.obstacle_y, eval.future_result.obstacle_heading,
        ego_geometry.ego_half_width_m, &eval.info);
  }
  return eval;
}

void MergeEarlierBodyEval(
    const PredictionObstacleCollisionEvaluation& candidate,
    EgoCollisionTrajectorySource traj_source,
    PredictionObstacleCollisionEvaluation* best) {
  if (best == nullptr) {
    return;
  }
  if (!candidate.info.has_collision) {
    if (!best->info.evaluated) {
      *best = candidate;
      best->info.evaluated = true;
    } else if (best->info.decision_stage.empty() &&
               !candidate.info.decision_stage.empty()) {
      best->info.decision_stage = candidate.info.decision_stage;
    }
    if (candidate.info.yaw_rate_relieved && !best->info.has_collision) {
      best->info.yaw_rate_relieved = true;
      best->info.yaw_rate_relieved_ttc_sec =
          std::min(best->info.yaw_rate_relieved_ttc_sec,
                   candidate.info.yaw_rate_relieved_ttc_sec);
    }
    return;
  }
  if (!best->info.has_collision ||
      candidate.info.ttc_sec < best->info.ttc_sec) {
    *best = candidate;
    best->info.trajectory_source = traj_source;
  }
}

}  // namespace

PredictionObstacleCollisionEvaluation EvaluatePredictionObstacleCollision(
    const WorldModelObstacle& obstacle, const EgoModel& ego,
    const SafetyGuardianConfig& root, PredictionObstacleCollisionDebug* debug) {
  const SafetyGuardianConfig scaled = MakeSpeedScaledCollisionConfig(
      root, ego.SpeedMpsOr(0.0));
  const auto& config = scaled.prediction_obstacle_collision;
  const auto& ego_geometry = scaled.ego_geometry;
  const bool trailer_jointed =
      ego.HasChassis() && ego.Chassis().trailer_jointed;
  PredictionObstacleCollisionEvaluation best;
  best.info.evaluated = true;
  if (debug != nullptr) {
    ++debug->obstacle_count;
    if (obstacle.is_static) {
      ++debug->static_obstacle_count;
    } else {
      ++debug->dynamic_obstacle_count;
    }
  }
  if (obstacle.x > config.max_consider_distance_m) {
    best.info.decision_stage = collision_decision_stage::kSkipFarAhead;
    if (debug != nullptr) ++debug->skipped_far_ahead_count;
    return best;
  }
  auto obstacle_config = config;
  obstacle_config.obstacle_buffer_m =
      PredictionObstacleBufferM(config, obstacle);
  geometry::Polygon2D polygon;
  const double rear_x = collision_rear_filter::ActiveRearLongitudinalX(
      trailer_jointed, ego_geometry.trailer, ego_geometry.ego_rear_offset_m);
  if (BuildPredictionObstaclePolygon(
          obstacle, obstacle_config.obstacle_buffer_m, &polygon) &&
      collision_rear_filter::IsEntirelyBehindIgnoreZone(
          collision_rear_filter::MaxPolygonX(polygon), rear_x,
          config.ignore_behind_trailer_rear_m)) {
    best.info.decision_stage = collision_decision_stage::kSkipBehind;
    if (debug != nullptr) ++debug->skipped_behind_count;
    return best;
  }
  const auto predicted_eval = EvaluateObstacleAgainstEgoTrajectory(
      obstacle, ego.PredictedTrajectory(), ego_geometry, obstacle_config,
      ego_geometry.trailer, trailer_jointed, debug);
  MergeEarlierBodyEval(predicted_eval, EgoCollisionTrajectorySource::PREDICTED,
                       &best);
  const double predicted_ttc = predicted_eval.info.has_collision
                                   ? predicted_eval.info.ttc_sec
                                   : 1.0e9;
  double yaw_rate_ttc = 1.0e9;
  const double yaw_horizon =
      config.yaw_rate_collision_horizon_sec > 0.0
          ? std::min(config.future_trajectory_horizon_sec,
                     config.yaw_rate_collision_horizon_sec)
          : 0.0;
  if (yaw_horizon > 0.0 &&
      ego.YawRatePredictedTrajectory().HasTimeTrajectory()) {
    const auto yaw_eval = EvaluateObstacleAgainstEgoTrajectory(
        obstacle, ego.YawRatePredictedTrajectory(), ego_geometry,
        ConfigWithHorizon(obstacle_config, yaw_horizon), ego_geometry.trailer,
        trailer_jointed, nullptr);
    MergeEarlierBodyEval(yaw_eval, EgoCollisionTrajectorySource::YAW_RATE,
                         &best);
    if (yaw_eval.info.has_collision) yaw_rate_ttc = yaw_eval.info.ttc_sec;
  }
  best.info.predicted_ttc_sec = predicted_ttc;
  best.info.yaw_rate_ttc_sec = yaw_rate_ttc;
  return best;
}

}  // namespace safety_guardian
}  // namespace deepway
