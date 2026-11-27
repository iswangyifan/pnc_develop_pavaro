/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_GEOMETRY_PREDICTION_OBSTACLE_PATH_COLLISION_H_
#define SAFETY_GUARDIAN_GEOMETRY_PREDICTION_OBSTACLE_PATH_COLLISION_H_

#include <cstdint>
#include <limits>
#include <string>
#include <vector>

#include "common/config/safety_guardian_config.h"
#include "common/debug/prediction_obstacle_collision_debug.h"
#include "common/ego/ego_predicted_trajectory.h"
#include "common/geometry/collision_query_engine.h"
#include "common/geometry/geometry2d.h"
#include "common/geometry/path_collision_target.h"
#include "common/risk/risk_common.h"
#include "common/world/world_model.h"

namespace deepway {
namespace safety_guardian {
// Large truck / bus targets that may collide with ego side mirrors.
inline bool IsLargeTruckObstacle(const WorldModelObstacle& obstacle) {
  using SubType = WorldModelObstacle::ObstacleSubType;
  switch (obstacle.sub_type) {
    case SubType::ST_LIGHT_TRUCK:
    case SubType::ST_TOW_TRUCK:
    case SubType::ST_TRAILER:
    case SubType::ST_FREIGHT_HAULER:
    case SubType::ST_ENGINEERING_TRUCK:
    case SubType::ST_FIRE_ENGINE:
    case SubType::ST_BUS:
      return true;
    default:
      return false;
  }
}

inline double PredictionObstacleBufferM(
    const PredictionObstacleCollisionConfig& config,
    const WorldModelObstacle& obstacle) {
  using Type = WorldModelObstacle::ObstacleType;
  using SubType = WorldModelObstacle::ObstacleSubType;
  if ((obstacle.type == Type::PEDESTRIAN || obstacle.type == Type::BICYCLE) &&
      config.vru_obstacle_buffer_m >= 0.0) {
    return config.vru_obstacle_buffer_m;
  }
  // Keep pre-mirror truck-buffer subtypes (ST_BUS intentionally excluded).
  switch (obstacle.sub_type) {
    case SubType::ST_LIGHT_TRUCK:
    case SubType::ST_TOW_TRUCK:
    case SubType::ST_TRAILER:
    case SubType::ST_FREIGHT_HAULER:
    case SubType::ST_ENGINEERING_TRUCK:
    case SubType::ST_FIRE_ENGINE:
      if (config.truck_obstacle_buffer_m >= 0.0) {
        return config.truck_obstacle_buffer_m;
      }
      break;
    default:
      break;
  }
  return config.obstacle_buffer_m;
}

struct PredictionObstaclePathClearance {
  bool valid = false;
  double body_clearance_m = std::numeric_limits<double>::infinity();
  double buffered_clearance_m = std::numeric_limits<double>::infinity();
  WorldModelTrajectoryPoint closest_point;
  CollisionContactDetail contact_detail;
  std::string decision_stage;
};

struct PredictionObstacleFutureCollision {
  bool valid = false;
  RiskSeverity severity = RiskSeverity::NONE;
  double clearance_m = std::numeric_limits<double>::infinity();
  double body_clearance_m = std::numeric_limits<double>::infinity();
  double envelope_clearance_m = std::numeric_limits<double>::infinity();
  double time_sec = std::numeric_limits<double>::infinity();
  double probability = 0.0;
  uint32_t maneuver_type = 0;
  std::string trigger_type;
  double ego_x = 0.0;
  double ego_y = 0.0;
  double ego_heading = 0.0;
  double ego_s = 0.0;
  double obstacle_x = 0.0;
  double obstacle_y = 0.0;
  double obstacle_heading = 0.0;
  CollisionContactDetail contact_detail;
  std::string decision_stage;
  // The primary trajectories had a body overlap at yaw_rate_relieved_time_sec
  // that the yaw-rate relief trajectory does not have; this result is the
  // relief evaluation.
  bool yaw_rate_relieved = false;
  double yaw_rate_relieved_time_sec = std::numeric_limits<double>::infinity();
};

bool BuildPredictionObstaclePolygon(const WorldModelObstacle& obstacle,
                                    double obstacle_buffer_m,
                                    geometry::Polygon2D* polygon);

PredictionObstaclePathClearance QueryPredictionObstaclePathCollision(
    const EgoPredictedTrajectory& predicted_path,
    const WorldModelObstacle& obstacle, const EgoGeometryConfig& ego_geometry,
    const PredictionObstacleCollisionConfig& config, bool trailer_jointed);

// Same geometry as PredictionObstacleCollisionTask dynamic branch. `debug`
// may be null when callers only need a yes/no body-overlap result.
// A body overlap on collision_prediction_trajectories is cancelled when the
// obstacle's yaw_rate_relief_trajectories are clear; relief never adds a
// collision or moves its time earlier. Strict rear admission passes false for
// allow_yaw_rate_relief so a primary hit cannot be cancelled.
PredictionObstacleFutureCollision EvaluatePredictionObstacleFutureCollision(
    const WorldModelObstacle& obstacle,
    const EgoPredictedTrajectory& predicted_path,
    const EgoGeometryConfig& ego_geometry,
    const PredictionObstacleCollisionConfig& config,
    const TrailerCollisionConfig& trailer_config, bool trailer_jointed,
    PredictionObstacleCollisionDebug* debug,
    bool allow_yaw_rate_relief = true);

// Body overlap within [0, imminent_ttc_sec]. Static -> path query; dynamic ->
// future trajectory query. Does not mutate obstacle.collision_info. With a
// non-null targets list, append all hits from this same pass instead of
// returning at the first overlap.
bool HasImminentPredictionObstacleCollision(
    const EgoPredictedTrajectory& predicted,
    const std::vector<WorldModelObstacle>& obstacles, bool trailer_jointed,
    const SafetyGuardianConfig& config, double imminent_ttc_sec,
    bool exclude_currently_behind_ego = false,
    std::vector<PathCollisionTarget>* targets = nullptr,
    bool allow_yaw_rate_relief = true);

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_GEOMETRY_PREDICTION_OBSTACLE_PATH_COLLISION_H_
