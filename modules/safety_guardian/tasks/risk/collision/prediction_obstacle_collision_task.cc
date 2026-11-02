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
#include "common/ego/ego_predicted_trajectory.h"
#include "common/geometry/collision_buffer.h"
#include "common/geometry/collision_decision_stage.h"
#include "common/geometry/collision_query_engine.h"
#include "common/geometry/collision_rear_filter.h"
#include "common/geometry/geometry2d.h"
#include "common/geometry/occupancy_collision_query.h"
#include "common/geometry/prediction_obstacle_collision_evaluator.h"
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

void TagObstacleFusionSource(WorldModelObstacle* obstacle) {
  if (obstacle != nullptr) {
    obstacle->source = TargetSource::FUSION;
  }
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
    const WorldModelObstacle& obstacle, RiskSeverity severity,
    double effective_clearance, bool overlap,
    const WorldModelTrajectoryPoint* ego_collision_point,
    const CollisionContactDetail* contact_detail, const std::string& reason) {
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
      event.articulation_angle_rad = contact_detail->articulation_angle_rad;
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
    const WorldModelObstacle& obstacle, RiskSeverity severity,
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
                        double lateral_distance, double relative_speed,
                        double ttc_sec) {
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
  oss << " lateral_distance_m=" << lateral_distance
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
      << " maneuver_type=" << result.maneuver_type << " obstacle_xy=("
      << result.obstacle_x << "," << result.obstacle_y << ")";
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
    event.trajectory_source = EgoCollisionTrajectorySourceToString(
        obstacle.collision_info.trajectory_source);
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
    CollisionEventDebug event = BuildFutureCollisionEvent(
        obstacle, future_result.severity, future_result, reason);
    event.trajectory_source = EgoCollisionTrajectorySourceToString(
        obstacle.collision_info.trajectory_source);
    collision_events->push_back(std::move(event));
  }
}

}  // namespace

PredictionObstacleCollisionTask::PredictionObstacleCollisionTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "PredictionObstacleCollisionTask";
}

bool PredictionObstacleCollisionTask::Init() { return true; }

void PredictionObstacleCollisionTask::Reset() {
  if (injector_ != nullptr && injector_->internal() != nullptr) {
    injector_->internal()->risk_triggered_frenet_fit.Reset();
  }
}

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
    Reset();
    ADEBUG << "prediction obstacle collision enabled=N miss=disabled";
    return true;
  }
  auto* world_model = frame->mutable_world_model();
  if (world_model == nullptr || !world_model->valid ||
      !world_model->HasProcessedPredictionObstacles()) {
    debug->total_ms = ElapsedMs(total_start);
    return true;
  }
  debug->evaluated = true;

  std::vector<CollisionEventDebug> collision_events;

  for (auto& obstacle : world_model->processed_prediction_obstacles) {
    TagObstacleFusionSource(&obstacle);
    const auto best = EvaluatePredictionObstacleCollision(
        obstacle, frame->ego_model(), guardian_config, debug);
    obstacle.collision_info = best.info;
    if (best.info.yaw_rate_relieved) {
      AINFO << "YAW_RATE_RELIEF frame=" << frame->sequence_num()
            << " obstacle=" << obstacle.id
            << " primary_ttc=" << best.info.yaw_rate_relieved_ttc_sec
            << " primary_source=" << obstacle.collision_prediction_source
            << " yaw_rate=" << obstacle.history_yaw_rate_radps
            << " rel_heading_deg=" << obstacle.yaw_rate_fit.relative_heading_deg;
    }
    if (guardian_config.prediction_obstacle_processing
            .risk_triggered_frenet_fit_enabled &&
        config.obstacle_trajectory_source == "history_fit") {
      injector_->internal()->risk_triggered_frenet_fit.Observe(
          obstacle, frame->sequence_num(), frame->timestamp_sec());
    }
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
