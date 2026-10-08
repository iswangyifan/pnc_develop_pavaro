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
#include "common/geometry/prediction_obstacle_path_collision.h"
#include "common/risk/risk_common.h"
#include "common/world/world_model.h"

namespace deepway {
namespace safety_guardian {
namespace {

namespace geom = ::deepway::safety_guardian::geometry;

// Escape / non-planning callers (matches previous planning-clear default).
constexpr double kDefaultImminentCollisionTtcSec = 2.0;

bool IsImminentBodyOverlap(const OccupancyPathCollisionClearance& clearance,
                           double imminent_ttc_sec) {
  if (!clearance.valid ||
      !(clearance.body_clearance_m <= geom::kEpsilon)) {
    return false;
  }
  const double time_sec =
      clearance.contact_detail.valid ? clearance.contact_detail.time_sec
                                     : clearance.closest_point.relative_time;
  return std::isfinite(time_sec) && time_sec >= 0.0 &&
         time_sec <= imminent_ttc_sec + geom::kEpsilon;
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
    const EgoGeometryConfig& ego_geometry, bool trailer_jointed,
    double imminent_ttc_sec) {
  if (object.polygon.size() < 3U) {
    return false;
  }
  std::vector<CollisionQueryObject> objects;
  objects.push_back(object);
  const auto clearance = QueryStaticPredictionPathCollision(
      predicted, objects, ego_geometry, trailer_jointed, imminent_ttc_sec,
      /*broad_phase_expansion_m=*/0.0);
  return IsImminentBodyOverlap(clearance, imminent_ttc_sec);
}

bool PredictedHasImminentCollision(const EgoPredictedTrajectory& predicted,
                                   const Frame& frame,
                                   const SafetyGuardianConfig& config,
                                   double imminent_ttc_sec, bool include_occ) {
  if (!predicted.HasTimeTrajectory()) {
    return false;
  }

  const auto& ego_geometry = config.ego_geometry;
  const auto& trailer_config = ego_geometry.trailer;
  const bool trailer_jointed = frame.ego_model().HasChassis() &&
                               frame.ego_model().Chassis().trailer_jointed;
  const double rear_x = collision_rear_filter::ActiveRearLongitudinalX(
      trailer_jointed, trailer_config, ego_geometry.ego_rear_offset_m);

  const auto& world_model = frame.world_model();
  const auto& prediction_obstacles =
      world_model.HasProcessedPredictionObstacles()
          ? world_model.QueryProcessedPredictionObstacles()
          : world_model.QueryPredictionObstacles();
  // Same static/dynamic geometry as PredictionObstacleCollisionTask; does not
  // write obstacle.collision_info.
  if (HasImminentPredictionObstacleCollision(
          predicted, prediction_obstacles, trailer_jointed, config,
          imminent_ttc_sec)) {
    return true;
  }

  const auto& occ_config = config.occ_collision;
  if (!include_occ) {
    return false;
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
                                   trailer_jointed, imminent_ttc_sec)) {
      return true;
    }
  }
  return false;
}

SafetyGuardianConfig MakePlanningClearCollisionConfig(
    const SafetyGuardianConfig& config) {
  SafetyGuardianConfig planning_config = config;
  const auto& escape = config.lateral_escape;
  planning_config.ego_geometry.collision_buffer_m =
      escape.planning_ego_collision_buffer_m;
  planning_config.prediction_obstacle_collision.obstacle_buffer_m =
      escape.planning_obstacle_buffer_m;
  planning_config.prediction_obstacle_collision.vru_obstacle_buffer_m =
      escape.planning_vru_obstacle_buffer_m;
  return planning_config;
}

double PlanningCollisionTtcSec(const SafetyGuardianConfig& config) {
  const double ttc = config.lateral_escape.planning_collision_ttc_sec;
  if (!std::isfinite(ttc) || ttc < 0.0) {
    return kDefaultImminentCollisionTtcSec;
  }
  return ttc;
}

}  // namespace

bool PredictedTrajectoryHasImminentCollision(
    const EgoPredictedTrajectory& predicted, const Frame& frame,
    const SafetyGuardianConfig& config) {
  return PredictedHasImminentCollision(
      predicted, frame, config, kDefaultImminentCollisionTtcSec,
      config.lateral_escape.current_escape_occ_enabled);
}

bool PlanningPathHasImminentCollision(const Frame& frame,
                                      const SafetyGuardianConfig& config) {
  return PredictedHasImminentCollision(
      frame.ego_model().planning_ego_predicted_trajectory, frame,
      MakePlanningClearCollisionConfig(config),
      PlanningCollisionTtcSec(config),
      config.lateral_escape.planning_path_occ_enabled);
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
        return PredictedHasImminentCollision(
            predicted, frame, config, kDefaultImminentCollisionTtcSec,
            config.lateral_escape.current_escape_occ_enabled);
      }
    }
    return true;
  }
  const auto& predicted = frame.ego_model().PredictedTrajectory();
  if (predicted.source == EgoPredictedTrajectorySource::SAFETY_GUARDIAN) {
    return PredictedHasImminentCollision(
        predicted, frame, config, kDefaultImminentCollisionTtcSec,
        config.lateral_escape.current_escape_occ_enabled);
  }
  return false;
}

bool HasRiskAtLeastImminent(const Frame& frame) {
  return static_cast<int>(
             frame.safety_codriver_model().risk_ledger.MaxSeverity()) >=
         static_cast<int>(RiskSeverity::IMMINENT);
}

SearchFsmState UpdateSearchFsm(const Frame& frame, SafetyInternal* internal) {
  if (internal == nullptr) {
    return SearchFsmState::IDLE;
  }
  if (!internal->begin_search_fsm_update(frame.sequence_num())) {
    return internal->search_fsm_state();
  }

  SearchFsmState state = internal->search_fsm_state();
  if (state == SearchFsmState::IDLE) {
    internal->reset_planning_clear_exit_count();
    internal->set_search_fsm_mode(SearchFsmMode::NONE);
    if (HasRiskAtLeastImminent(frame) || internal->followed_escape_path().valid) {
      if (internal->note_search_active_confirm_frame() < 2) {
        internal->set_search_fsm_reason("waiting active-entry confirm: 1/2");
        return SearchFsmState::IDLE;
      }
      internal->reset_search_active_confirm_count();
      internal->set_search_fsm_state(SearchFsmState::ACTIVE);
      internal->set_search_fsm_mode(SearchFsmMode::SEARCH);
      internal->set_search_fsm_reason(
          "enter avoidance: evidence at or above imminent");
      return SearchFsmState::ACTIVE;
    }
    internal->reset_search_active_confirm_count();
    internal->set_search_fsm_reason("no risk at or above imminent");
    return SearchFsmState::IDLE;
  }

  const auto& config = internal->config();
  if (!frame.ego_model()
           .planning_ego_predicted_trajectory.HasTimeTrajectory()) {
    internal->reset_planning_clear_exit_count();
    internal->set_search_fsm_reason(
        "keep avoidance: planning predicted trajectory unavailable");
    return SearchFsmState::ACTIVE;
  }
  if (PlanningPathHasImminentCollision(frame, config)) {
    internal->reset_planning_clear_exit_count();
    internal->set_search_fsm_reason(
        "keep followed escape while planning path still collides");
    return SearchFsmState::ACTIVE;
  }
  internal->note_planning_clear_exit_frame(frame.sequence_num());
  const std::size_t required = std::max<std::size_t>(
      1U, config.lateral_escape.planning_clear_confirm_frames);
  if (internal->planning_clear_exit_count() < required) {
    internal->set_search_fsm_reason(
        "keep avoidance: waiting planning-clear confirm frames");
    return SearchFsmState::ACTIVE;
  }
  internal->clear_followed_escape_path();
  internal->set_search_fsm_state(SearchFsmState::IDLE);
  internal->set_search_fsm_mode(SearchFsmMode::NONE);
  internal->reset_planning_clear_exit_count();
  internal->set_search_fsm_reason(
      "planning path has no imminent collision");
  return SearchFsmState::IDLE;
}

bool IsSearchFsmActive(const Frame& frame, SafetyInternal* internal) {
  return UpdateSearchFsm(frame, internal) == SearchFsmState::ACTIVE;
}

}  // namespace safety_guardian
}  // namespace deepway
