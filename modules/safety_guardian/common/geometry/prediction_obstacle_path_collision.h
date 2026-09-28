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
#include "common/risk/risk_common.h"
#include "common/world/world_model.h"

namespace deepway {
namespace safety_guardian {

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
PredictionObstacleFutureCollision EvaluatePredictionObstacleFutureCollision(
    const WorldModelObstacle& obstacle,
    const EgoPredictedTrajectory& predicted_path,
    const EgoGeometryConfig& ego_geometry,
    const PredictionObstacleCollisionConfig& config,
    const TrailerCollisionConfig& trailer_config, bool trailer_jointed,
    PredictionObstacleCollisionDebug* debug);

// Body overlap within [0, imminent_ttc_sec]. Static -> path query; dynamic ->
// future trajectory query. Does not mutate obstacle.collision_info.
bool HasImminentPredictionObstacleCollision(
    const EgoPredictedTrajectory& predicted,
    const std::vector<WorldModelObstacle>& obstacles, bool trailer_jointed,
    const SafetyGuardianConfig& config, double imminent_ttc_sec);

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_GEOMETRY_PREDICTION_OBSTACLE_PATH_COLLISION_H_
