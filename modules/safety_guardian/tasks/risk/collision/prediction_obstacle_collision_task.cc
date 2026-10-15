/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/collision/prediction_obstacle_collision_task.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <limits>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "common/config/safety_guardian_config.h"
#include "common/debug/prediction_obstacle_collision_debug.h"
#include "common/geometry/collision_decision_stage.h"
#include "common/ego/ego_predicted_trajectory.h"
#include "common/geometry/collision_buffer.h"
#include "common/geometry/collision_query_engine.h"
#include "common/geometry/collision_rear_filter.h"
#include "common/geometry/geometry2d.h"
#include "common/geometry/occupancy_collision_query.h"
#include "common/geometry/prediction_obstacle_path_collision.h"
#include "common/logger.h"
#include "common/risk/risk_common.h"
#include "common/world/prediction_obstacle_utils.h"

namespace deepway {
namespace safety_guardian {
namespace {

namespace geom = ::deepway::safety_guardian::geometry;
using geom::Point2D;
using geom::Polygon2D;
using SteadyClock = std::chrono::steady_clock;

double ElapsedMs(const SteadyClock::time_point& start) {
  return std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(
             SteadyClock::now() - start)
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
  const double half_y =
      0.5 * (std::abs(obstacle.length * std::sin(heading)) +
             std::abs(obstacle.width * std::cos(heading)));
  const double overlap =
      std::min(ego_half_width_m, center_y + half_y) -
      std::max(-ego_half_width_m, center_y - half_y);
  if (std::isfinite(overlap)) {
    collision->future_overlap_valid = true;
    collision->future_lateral_overlap_m = std::max(0.0, overlap);
  }
}

void TagObstacleFusionSource(WorldModelObstacle* obstacle) {
  if (obstacle != nullptr) {
    obstacle->source = TargetSource::FUSION;
  }
}

double NonNegative(double value) { return std::max(0.0, value); }

double EstimateLongitudinalClearance(
    const WorldModelObstacle& obstacle,
    const EgoGeometryConfig& ego_geometry) {
  const double obstacle_half_length = NonNegative(obstacle.length) * 0.5;
  return obstacle.x - obstacle_half_length - ego_geometry.ego_front_offset_m;
}

bool IsInEgoDrivingCorridor(
    const WorldModelObstacle& obstacle,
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


RiskDirection ContactRegionToRiskDirection(CollisionContactRegion region) {
  switch (region) {
    case CollisionContactRegion::LEFT:
    case CollisionContactRegion::FRONT_LEFT:
    case CollisionContactRegion::REAR_LEFT:
      return RiskDirection::LEFT;
    case CollisionContactRegion::RIGHT:
    case CollisionContactRegion::FRONT_RIGHT:
    case CollisionContactRegion::REAR_RIGHT:
      return RiskDirection::RIGHT;
    case CollisionContactRegion::REAR:
      return RiskDirection::REAR;
    case CollisionContactRegion::FRONT:
      return RiskDirection::FRONT;
    case CollisionContactRegion::UNKNOWN:
    default:
      return RiskDirection::NONE;
  }
}


RiskSeverity ClassifyBodyOverlapSeverity(
    double time_sec, const PredictionObstacleCollisionConfig& config) {
  if (!std::isfinite(time_sec) || time_sec > config.warning_ttc_sec) {
    return RiskSeverity::NONE;
  }
  return RiskSeverity::WARNING;
}

CollisionEventDebug BuildCurrentCollisionEvent(
    const WorldModelObstacle& obstacle,
    RiskSeverity severity,
    double effective_clearance,
    bool overlap,
    const WorldModelTrajectoryPoint* ego_collision_point,
    const CollisionContactDetail* contact_detail,
    const std::string& reason) {
  CollisionEventDebug event;
  event.valid = true;
  event.source = CollisionEventSource::PREDICTION;
  event.severity = severity;
  event.target_id = std::to_string(obstacle.id);
  event.ttc_sec =
      ego_collision_point != nullptr ? ego_collision_point->relative_time : 0.0;
  if (contact_detail != nullptr && contact_detail->valid) {
    event.contact_valid = true;
    event.contact_x = contact_detail->point.x;
    event.contact_y = contact_detail->point.y;
    event.contact_region =
        CollisionContactRegionToString(contact_detail->region);
    // Kept for side/rear contact mapping. This task only emits WARNING events.
    (void)ContactRegionToRiskDirection(contact_detail->region);
    event.contact_body = contact_detail->body;
    if (contact_detail->articulation_angle_valid) {
      event.articulation_angle_rad =
          contact_detail->articulation_angle_rad;
    }
  }
  event.ego_x = ego_collision_point != nullptr ? ego_collision_point->x : 0.0;
  event.ego_y = ego_collision_point != nullptr ? ego_collision_point->y : 0.0;
  event.ego_heading =
      ego_collision_point != nullptr ? ego_collision_point->theta : 0.0;
  event.ego_s = ego_collision_point != nullptr ? ego_collision_point->s : 0.0;
  event.path_s_begin = event.ego_s;
  event.path_s_end = event.ego_s;
  event.obstacle_x = obstacle.x;
  event.obstacle_y = obstacle.y;
  event.obstacle_heading = obstacle.heading;
  event.risk_distance_m = effective_clearance;
  event.overlap = overlap;
  event.probability = 1.0;
  event.maneuver_type = 0;
  event.reason = reason;
  return event;
}

CollisionEventDebug BuildFutureCollisionEvent(
    const WorldModelObstacle& obstacle,
    RiskSeverity severity,
    const PredictionObstacleFutureCollision& result,
    const std::string& reason) {
  CollisionEventDebug event;
  event.valid = true;
  event.source = CollisionEventSource::PREDICTION;
  event.severity = severity;
  event.target_id = std::to_string(obstacle.id);
  event.ttc_sec = result.time_sec;
  if (result.contact_detail.valid) {
    event.contact_valid = true;
    event.contact_x = result.contact_detail.point.x;
    event.contact_y = result.contact_detail.point.y;
    event.contact_region =
        CollisionContactRegionToString(result.contact_detail.region);
    event.contact_body = result.contact_detail.body;
    if (result.contact_detail.articulation_angle_valid) {
      event.articulation_angle_rad =
          result.contact_detail.articulation_angle_rad;
    }
  }
  event.ego_x = result.ego_x;
  event.ego_y = result.ego_y;
  event.ego_heading = result.ego_heading;
  event.ego_s = result.ego_s;
  event.path_s_begin = result.ego_s;
  event.path_s_end = result.ego_s;
  event.obstacle_x = result.obstacle_x;
  event.obstacle_y = result.obstacle_y;
  event.obstacle_heading = result.obstacle_heading;
  event.risk_distance_m = result.clearance_m;
  event.overlap = result.body_clearance_m <= geom::kEpsilon;
  event.trigger_type = result.trigger_type;
  event.contour_distance_m = result.body_clearance_m;
  event.buffered_contour_distance_m = result.envelope_clearance_m;
  event.probability = result.probability;
  event.maneuver_type = result.maneuver_type;
  event.reason = reason;
  return event;
}

std::string BuildReason(uint32_t obstacle_id, double longitudinal_distance,
                        double buffered_contour_distance,
                        double lateral_distance,
                        double relative_speed, double ttc_sec) {
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(2)
      << "prediction obstacle collision risk: id=" << obstacle_id
      << " longitudinal_distance_m=" << longitudinal_distance
      << " buffered_contour_distance_m=";
  if (std::isfinite(buffered_contour_distance)) {
    oss << buffered_contour_distance;
  } else {
    oss << "inf";
  }
  oss
      << " lateral_distance_m=" << lateral_distance
      << " relative_speed_mps=" << relative_speed;
  if (std::isfinite(ttc_sec)) {
    oss << " ttc_sec=" << ttc_sec;
  } else {
    oss << " ttc_sec=inf";
  }
  return oss.str();
}

std::string BuildFutureReason(uint32_t obstacle_id,
                              const PredictionObstacleFutureCollision& result) {
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(2)
      << "prediction obstacle future collision risk: id=" << obstacle_id
      << " time_sec=" << result.time_sec
      << " risk_distance_m=" << result.clearance_m
      << " contour_distance_m=" << result.body_clearance_m
      << " buffered_contour_distance_m=" << result.envelope_clearance_m
      << " trigger_type=" << result.trigger_type
      << " probability=" << result.probability
      << " maneuver_type=" << result.maneuver_type
      << " obstacle_xy=(" << result.obstacle_x << "," << result.obstacle_y
      << ")";
  return oss.str();
}

void AppendStaticCollisionEvidence(
    Frame* frame, const WorldModelObstacle& obstacle, double body_clearance,
    double buffered_clearance, double longitudinal_clearance,
    double collision_time_sec, double relative_speed,
    const WorldModelTrajectoryPoint& geometry_collision_point,
    const CollisionContactDetail& geometry_contact_detail,
    bool has_geometry_collision_point,
    const PredictionObstacleCollisionConfig& config,
    std::vector<CollisionEventDebug>* collision_events) {
  (void)frame;
  const RiskSeverity severity =
      ClassifyBodyOverlapSeverity(collision_time_sec, config);
  if (severity == RiskSeverity::NONE) {
    return;
  }
  const std::string reason =
      BuildReason(obstacle.id, longitudinal_clearance, body_clearance,
                  std::fabs(obstacle.y), relative_speed, collision_time_sec);
  if (geometry_contact_detail.valid && collision_events != nullptr) {
    CollisionEventDebug event = BuildCurrentCollisionEvent(
        obstacle, severity, body_clearance, true,
        has_geometry_collision_point ? &geometry_collision_point : nullptr,
        &geometry_contact_detail, reason);
    event.contour_distance_m = body_clearance;
    event.buffered_contour_distance_m = buffered_clearance;
    collision_events->push_back(std::move(event));
  }
}

void AppendFutureCollisionEvidence(
    Frame* frame, const WorldModelObstacle& obstacle,
    const PredictionObstacleFutureCollision& future_result,
    std::vector<CollisionEventDebug>* collision_events) {
  (void)frame;
  if (future_result.severity == RiskSeverity::NONE) {
    return;
  }
  const std::string reason = BuildFutureReason(obstacle.id, future_result);
  if (future_result.contact_detail.valid && collision_events != nullptr) {
    collision_events->push_back(BuildFutureCollisionEvent(
        obstacle, future_result.severity, future_result, reason));
  }
}

struct ObstacleBodyEval {
  WorldModelObstacle::CollisionInfo info;
  bool is_static = false;
  // Static evidence intermediates.
  double body_clearance = std::numeric_limits<double>::infinity();
  double buffered_clearance = std::numeric_limits<double>::infinity();
  double longitudinal_clearance = 0.0;
  double collision_time_sec = 0.0;
  WorldModelTrajectoryPoint geometry_collision_point;
  CollisionContactDetail geometry_contact_detail;
  bool has_geometry_collision_point = false;
  // Dynamic evidence intermediate.
  PredictionObstacleFutureCollision future_result;
};

PredictionObstacleCollisionConfig ConfigWithHorizon(
    const PredictionObstacleCollisionConfig& base, double horizon_sec) {
  PredictionObstacleCollisionConfig config = base;
  config.future_trajectory_horizon_sec = std::max(0.0, horizon_sec);
  return config;
}

ObstacleBodyEval EvaluateObstacleAgainstEgoTrajectory(
    const WorldModelObstacle& obstacle, const EgoPredictedTrajectory& ego_trajectory,
    const EgoGeometryConfig& ego_geometry,
    const PredictionObstacleCollisionConfig& config,
    const TrailerCollisionConfig& trailer_config, bool trailer_jointed,
    PredictionObstacleCollisionDebug* debug) {
  ObstacleBodyEval eval;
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

void MergeEarlierBodyEval(const ObstacleBodyEval& candidate,
                          EgoCollisionTrajectorySource traj_source,
                          ObstacleBodyEval* best) {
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
    return;
  }
  if (!best->info.has_collision ||
      candidate.info.ttc_sec < best->info.ttc_sec) {
    *best = candidate;
    best->info.ego_trajectory_source = traj_source;
  }
}

}  // namespace

PredictionObstacleCollisionTask::PredictionObstacleCollisionTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "PredictionObstacleCollisionTask";
}

bool PredictionObstacleCollisionTask::Init() { return true; }

void PredictionObstacleCollisionTask::Reset() {}

bool PredictionObstacleCollisionTask::Execute(Frame* frame,
                                              GuardianOutput* output) {
  (void)output;
  if (frame == nullptr || injector_ == nullptr) {
    return false;
  }

  auto* debug = frame->mutable_prediction_obstacle_collision_debug();
  *debug = PredictionObstacleCollisionDebug{};
  const auto total_start = SteadyClock::now();

  const auto& guardian_config = injector_->internal()->config();
  const auto& config = guardian_config.prediction_obstacle_collision;
  debug->use_kinematic_trajectory = config.use_kinematic_trajectory;
  if (!config.collision_enabled) {
    ADEBUG << "prediction obstacle collision enabled=N miss=disabled";
    return true;
  }
  const auto& ego_geometry = guardian_config.ego_geometry;
  const auto& trailer_config = ego_geometry.trailer;
  auto* world_model = frame->mutable_world_model();
  const auto& ego_model = frame->ego_model();
  const bool trailer_jointed =
      ego_model.HasChassis() && ego_model.Chassis().trailer_jointed;
  if (world_model == nullptr || !world_model->valid ||
      !world_model->HasProcessedPredictionObstacles()) {
    debug->total_ms = ElapsedMs(total_start);
    return true;
  }
  debug->evaluated = true;
  const auto& predicted_trajectory = ego_model.PredictedTrajectory();
  const auto& yaw_rate_trajectory = ego_model.YawRatePredictedTrajectory();
  const double rear_x = collision_rear_filter::ActiveRearLongitudinalX(
      trailer_jointed, trailer_config, ego_geometry.ego_rear_offset_m);
  const double ignore_behind_m = config.ignore_behind_trailer_rear_m;
  const double yaw_rate_horizon_sec =
      config.yaw_rate_collision_horizon_sec > 0.0
          ? std::min(config.future_trajectory_horizon_sec,
                     config.yaw_rate_collision_horizon_sec)
          : 0.0;
  const bool run_yaw_rate_pass =
      yaw_rate_horizon_sec > 0.0 && yaw_rate_trajectory.HasTimeTrajectory();

  std::vector<CollisionEventDebug> collision_events;

  for (auto& obstacle : world_model->processed_prediction_obstacles) {
    auto obstacle_config = config;
    obstacle_config.obstacle_buffer_m = PredictionObstacleBufferM(config, obstacle);
    const auto predicted_config = ConfigWithHorizon(
        obstacle_config, config.future_trajectory_horizon_sec);
    const auto yaw_rate_config =
        ConfigWithHorizon(obstacle_config, yaw_rate_horizon_sec);
    obstacle.collision_info = WorldModelObstacle::CollisionInfo{};
    TagObstacleFusionSource(&obstacle);
    ++debug->obstacle_count;
    const bool is_static = obstacle.is_static;
    if (is_static) {
      ++debug->static_obstacle_count;
    } else {
      ++debug->dynamic_obstacle_count;
    }
    if (obstacle.x > config.max_consider_distance_m) {
      ++debug->skipped_far_ahead_count;
      obstacle.collision_info.evaluated = true;
      obstacle.collision_info.decision_stage =
          collision_decision_stage::kSkipFarAhead;
      continue;
    }
    Polygon2D obstacle_polygon;
    if (BuildPredictionObstaclePolygon(obstacle, obstacle_config.obstacle_buffer_m,
                             &obstacle_polygon) &&
        collision_rear_filter::IsEntirelyBehindIgnoreZone(
            collision_rear_filter::MaxPolygonX(obstacle_polygon), rear_x,
            ignore_behind_m)) {
      ++debug->skipped_behind_count;
      obstacle.collision_info.evaluated = true;
      obstacle.collision_info.decision_stage =
          collision_decision_stage::kSkipBehind;
      continue;
    }

    // Body-polygon collisions on PredictedTrajectory and (optional)
    // YawRatePredictedTrajectory; keep the earlier TTC in collision_info.
    ObstacleBodyEval best;
    best.info.evaluated = true;

    const ObstacleBodyEval predicted_eval = EvaluateObstacleAgainstEgoTrajectory(
        obstacle, predicted_trajectory, ego_geometry, predicted_config,
        trailer_config, trailer_jointed, debug);
    MergeEarlierBodyEval(predicted_eval, EgoCollisionTrajectorySource::PREDICTED,
                         &best);

    if (run_yaw_rate_pass) {
      const ObstacleBodyEval yaw_eval = EvaluateObstacleAgainstEgoTrajectory(
          obstacle, yaw_rate_trajectory, ego_geometry, yaw_rate_config,
          trailer_config, trailer_jointed, /*debug=*/nullptr);
      MergeEarlierBodyEval(yaw_eval, EgoCollisionTrajectorySource::YAW_RATE,
                           &best);
    }

    obstacle.collision_info = best.info;
    if (!best.info.has_collision) {
      continue;
    }

    if (best.is_static) {
      const double relative_speed =
          frame->ego_model().SpeedMpsOr(0.0) - obstacle.vx;
      AppendStaticCollisionEvidence(
          frame, obstacle, best.body_clearance, best.buffered_clearance,
          best.longitudinal_clearance, best.collision_time_sec, relative_speed,
          best.geometry_collision_point, best.geometry_contact_detail,
          best.has_geometry_collision_point, config, &collision_events);
    } else {
      AppendFutureCollisionEvidence(frame, obstacle, best.future_result,
                                    &collision_events);
    }
  }

  const std::size_t hit_n = collision_events.size();
  for (auto& event : collision_events) {
    frame->mutable_collision_event_debug()->events.emplace_back(
        std::move(event));
  }
  debug->total_ms = ElapsedMs(total_start);
  if (hit_n > 0) {
    ADEBUG << "prediction collision: hits=" << hit_n
           << " obs=" << debug->obstacle_count
           << " static=" << debug->static_obstacle_count
           << " dynamic=" << debug->dynamic_obstacle_count
           << " ms=" << debug->total_ms;
  }
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
