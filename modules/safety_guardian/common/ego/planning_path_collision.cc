/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/ego/planning_path_collision.h"

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "common/ego/ego_model.h"
#include "common/ego/ego_predicted_trajectory_builder.h"
#include "common/ego/escape_predicted_trajectory.h"
#include "common/foundation/safety_internal.h"
#include "common/frame/frame.h"
#include "common/geometry/collision_buffer.h"
#include "common/geometry/collision_query_engine.h"
#include "common/geometry/collision_rear_filter.h"
#include "common/geometry/geometry2d.h"
#include "common/geometry/occupancy_collision_query.h"
#include "common/risk/risk_common.h"
#include "common/world/world_model.h"

namespace deepway {
namespace safety_guardian {
namespace {

namespace geom = ::deepway::safety_guardian::geometry;

// Matches locp_controller collision_ttc_threshold_sec_ default (2.0s).
constexpr double kPlanningCollisionTtcSec = 2.0;

bool IsImminentBodyOverlap(const OccupancyPathCollisionClearance& clearance) {
  if (!clearance.valid ||
      !(clearance.body_clearance_m <= geom::kEpsilon)) {
    return false;
  }
  const double time_sec =
      clearance.contact_detail.valid ? clearance.contact_detail.time_sec
                                     : clearance.closest_point.relative_time;
  return std::isfinite(time_sec) && time_sec >= 0.0 &&
         time_sec <= kPlanningCollisionTtcSec + geom::kEpsilon;
}

bool BuildObstacleBoxPolygon(double x, double y, double heading, double length,
                             double width, geom::Polygon2D* polygon) {
  if (polygon == nullptr || !geom::IsFinite(x) || !geom::IsFinite(y) ||
      !geom::IsFinite(length) || !geom::IsFinite(width) || length <= 0.0 ||
      width <= 0.0) {
    return false;
  }
  *polygon = geom::BuildOrientedBox({x, y},
                                    geom::IsFinite(heading) ? heading : 0.0,
                                    length * 0.5, width * 0.5);
  return polygon->size() >= 3U;
}

geom::Polygon2D OccPolygonToQueryPolygon(const WorldModelOccPolygon& occ) {
  geom::Polygon2D polygon;
  polygon.reserve(occ.points.size());
  for (const auto& point : occ.points) {
    if (!geom::IsFinite(point.x) || !geom::IsFinite(point.y)) {
      continue;
    }
    polygon.push_back({point.x, point.y});
  }
  return polygon;
}

bool QueryObjectOnPredictedPath(
    const EgoPredictedTrajectory& predicted, const CollisionQueryObject& object,
    const EgoGeometryConfig& ego_geometry, bool trailer_jointed) {
  if (object.polygon.size() < 3U) {
    return false;
  }
  std::vector<CollisionQueryObject> objects;
  objects.push_back(object);
  const auto clearance = QueryStaticPredictionPathCollision(
      predicted, objects, ego_geometry, trailer_jointed,
      kPlanningCollisionTtcSec,
      /*broad_phase_expansion_m=*/0.0);
  return IsImminentBodyOverlap(clearance);
}

bool PredictedHasImminentCollision(const EgoPredictedTrajectory& predicted,
                                   const Frame& frame,
                                   const SafetyGuardianConfig& config) {
  if (!predicted.HasTimeTrajectory()) {
    return false;
  }

  const auto& tractor_config = config.prediction_obstacle_collision;
  const auto& occ_config = config.occ_collision;
  const auto& ego_geometry = config.ego_geometry;
  const auto& trailer_config = ego_geometry.trailer;
  const bool trailer_jointed = frame.ego_model().HasChassis() &&
                               frame.ego_model().Chassis().trailer_jointed;
  const double rear_x = collision_rear_filter::ActiveRearLongitudinalX(
      trailer_jointed, trailer_config, ego_geometry.ego_rear_offset_m);
  const double ignore_behind_m = tractor_config.ignore_behind_trailer_rear_m;

  const auto& world_model = frame.world_model();
  const auto& prediction_obstacles =
      world_model.HasProcessedPredictionObstacles()
          ? world_model.QueryProcessedPredictionObstacles()
          : world_model.QueryPredictionObstacles();
  for (const auto& obstacle : prediction_obstacles) {
    CollisionQueryObject object;
    object.id = std::to_string(obstacle.id);
    object.index = obstacle.id;
    if (!BuildObstacleBoxPolygon(obstacle.x, obstacle.y, obstacle.heading,
                                 obstacle.length +
                                     2.0 * CollisionBufferOrZero(
                                               tractor_config.obstacle_buffer_m),
                                 obstacle.width +
                                     2.0 * CollisionBufferOrZero(
                                               tractor_config.obstacle_buffer_m),
                                 &object.polygon)) {
      continue;
    }
    if (collision_rear_filter::IsEntirelyBehindIgnoreZone(
            collision_rear_filter::MaxPolygonX(object.polygon), rear_x,
            ignore_behind_m)) {
      continue;
    }
    if (QueryObjectOnPredictedPath(predicted, object, ego_geometry,
                                   trailer_jointed)) {
      return true;
    }
  }

  const auto& occ_polygons = world_model.HasProcessedOccPolygons()
                                 ? world_model.QueryProcessedOccPolygons()
                                 : world_model.QueryOccPolygons();
  const double occ_ignore_behind_m = occ_config.ignore_behind_trailer_rear_m;
  for (std::size_t i = 0; i < occ_polygons.size(); ++i) {
    CollisionQueryObject object;
    object.id = "occ/" + std::to_string(i);
    object.index = i;
    object.polygon = geom::InflatePolygon(
        OccPolygonToQueryPolygon(occ_polygons[i]),
        CollisionBufferOrZero(occ_config.collision_buffer_m));
    if (object.polygon.size() < 3U) {
      continue;
    }
    if (collision_rear_filter::IsEntirelyBehindIgnoreZone(
            collision_rear_filter::MaxPolygonX(object.polygon), rear_x,
            occ_ignore_behind_m)) {
      continue;
    }
    if (QueryObjectOnPredictedPath(predicted, object, ego_geometry,
                                   trailer_jointed)) {
      return true;
    }
  }
  return false;
}

}  // namespace

bool PredictedTrajectoryHasImminentCollision(
    const EgoPredictedTrajectory& predicted, const Frame& frame,
    const SafetyGuardianConfig& config) {
  return PredictedHasImminentCollision(predicted, frame, config);
}

bool PlanningPathHasImminentCollision(const Frame& frame,
                                      const SafetyGuardianConfig& config) {
  return PredictedHasImminentCollision(
      frame.ego_model().planning_ego_predicted_trajectory, frame, config);
}

bool EscapePathHasImminentCollision(const Frame& frame,
                                    const SafetyInternal& internal) {
  const auto& config = internal.config();
  const auto& stored = internal.followed_escape_path();
  if (stored.valid) {
    std::vector<WorldModelTrajectoryPoint> path;
    if (LoadFollowedEscapePathInCurrentFrame(internal, frame, &path) &&
        path.size() >= 2U) {
      EgoLongitudinalMotionEstimate motion;
      motion.valid = true;
      motion.speed_mps = frame.ego_model().SpeedMpsOr(0.0);
      if (frame.ego_model().HasState() &&
          std::isfinite(frame.ego_model().State().acceleration_mps2)) {
        motion.acceleration_mps2 = frame.ego_model().State().acceleration_mps2;
      }
      EgoPredictedTrajectory predicted;
      if (BuildEgoPredictedFromTrackedEscapePath(
              frame.ego_model(), path, motion, config, &predicted,
              stored.deceleration_mps2, /*apply_tracking_offset=*/false)) {
        return PredictedHasImminentCollision(predicted, frame, config);
      }
    }
    return true;
  }
  const auto& predicted = frame.ego_model().PredictedTrajectory();
  if (predicted.source == EgoPredictedTrajectorySource::SAFETY_GUARDIAN) {
    return PredictedHasImminentCollision(predicted, frame, config);
  }
  return false;
}

bool HasRiskAtLeastImminent(const Frame& frame) {
  return static_cast<int>(
             frame.safety_codriver_model().risk_ledger.MaxSeverity()) >=
         static_cast<int>(RiskSeverity::IMMINENT);
}

LateralAvoidanceState UpdateLateralAvoidanceState(const Frame& frame,
                                                  SafetyInternal* internal) {
  if (internal == nullptr) {
    return LateralAvoidanceState::IDLE;
  }
  if (!internal->begin_lateral_avoidance_update(frame.sequence_num())) {
    return internal->lateral_avoidance_state();
  }

  LateralAvoidanceState state = internal->lateral_avoidance_state();
  if (state == LateralAvoidanceState::IDLE &&
      internal->followed_escape_path().valid) {
    state = LateralAvoidanceState::ACTIVE;
    internal->set_lateral_avoidance_state(state);
    internal->set_lateral_avoidance_mode(LateralAvoidanceMode::SEARCH);
  }

  if (state == LateralAvoidanceState::IDLE) {
    internal->reset_planning_clear_exit_count();
    internal->set_lateral_avoidance_mode(LateralAvoidanceMode::NONE);
    if (HasRiskAtLeastImminent(frame)) {
      internal->set_lateral_avoidance_state(LateralAvoidanceState::ACTIVE);
      internal->set_lateral_avoidance_mode(LateralAvoidanceMode::SEARCH);
      internal->set_lateral_avoidance_reason(
          "enter avoidance: evidence at or above imminent");
      return LateralAvoidanceState::ACTIVE;
    }
    internal->set_lateral_avoidance_reason("no risk at or above imminent");
    return LateralAvoidanceState::IDLE;
  }

  const auto& config = internal->config();
  if (!frame.ego_model()
           .planning_ego_predicted_trajectory.HasTimeTrajectory()) {
    internal->reset_planning_clear_exit_count();
    internal->set_lateral_avoidance_reason(
        "keep avoidance: planning predicted trajectory unavailable");
    return LateralAvoidanceState::ACTIVE;
  }
  if (PlanningPathHasImminentCollision(frame, config)) {
    internal->reset_planning_clear_exit_count();
    internal->set_lateral_avoidance_reason(
        "keep followed escape while planning path still collides");
    return LateralAvoidanceState::ACTIVE;
  }
  internal->note_planning_clear_exit_frame(frame.sequence_num());
  const std::size_t required = std::max<std::size_t>(
      1U, config.lateral_escape.planning_clear_confirm_frames);
  if (internal->planning_clear_exit_count() < required) {
    internal->set_lateral_avoidance_reason(
        "keep avoidance: waiting planning-clear confirm frames");
    return LateralAvoidanceState::ACTIVE;
  }
  internal->clear_followed_escape_path();
  internal->set_lateral_avoidance_state(LateralAvoidanceState::IDLE);
  internal->set_lateral_avoidance_mode(LateralAvoidanceMode::NONE);
  internal->reset_planning_clear_exit_count();
  internal->set_lateral_avoidance_reason(
      "planning path has no imminent collision");
  return LateralAvoidanceState::IDLE;
}

bool ShouldHoldLateralAvoidance(const Frame& frame, SafetyInternal* internal) {
  return UpdateLateralAvoidanceState(frame, internal) ==
         LateralAvoidanceState::ACTIVE;
}

}  // namespace safety_guardian
}  // namespace deepway
