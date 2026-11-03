/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_ACTION_LATERAL_ESCAPE_LATERAL_ESCAPE_SCENE_H_
#define SAFETY_GUARDIAN_ACTION_LATERAL_ESCAPE_LATERAL_ESCAPE_SCENE_H_

#include <string>
#include <vector>

#include "common/ego/ego_predicted_trajectory.h"
#include "common/geometry/geometry2d.h"
#include "common/config/safety_guardian_config.h"
#include "common/world/world_model.h"

namespace deepway {
namespace safety_guardian {

struct LateralEscapeObstaclePolygon {
  geometry::Polygon2D polygon;
  const WorldModelObstacle::PredictionTrajectory* selected_trajectory = nullptr;
  double prediction_half_length_m = 0.0;
  double prediction_half_width_m = 0.0;
  bool prediction_unavailable = false;
  // Prediction id as decimal string, or "occ_polygon:<index>".
  std::string source_id;
  double collision_check_start_time_sec = 0.0;
  bool has_velocity = false;
  double vx = 0.0;
  double vy = 0.0;
  bool has_acceleration = false;
  double ax = 0.0;
  double ay = 0.0;
};

// SEARCH candidate collision time cap for !has_velocity polygons. Moving
// polygons keep LateralEscapeConfig::candidate_collision_horizon_sec.
constexpr double kCandidateStaticCollisionHorizonSec = 3.0;
constexpr double kInitialOverlapCollisionCheckStartSec = 1.0;

std::vector<WorldModelTrajectoryPoint> CollectLateralEscapeTrajectoryPoints(
    const EgoPredictedTrajectory& ego_predicted_trajectory);

std::vector<WorldModelTrajectoryPoint> BuildLateralEscapeSearchTrajectoryPoints(
    const std::vector<WorldModelTrajectoryPoint>& trajectory_points,
    const LateralEscapeConfig& escape_config);

// Prediction obstacles always; OCC only if lateral_escape.search_candidate_occ_enabled.
std::vector<LateralEscapeObstaclePolygon>
CollectLateralEscapeObstaclePolygons(const WorldModel& world_model,
                                     const SafetyGuardianConfig& config);

// SEARCH may remove only its triggering prediction target's own buffer.
// Ego geometry and every other prediction/OCC target keep their buffers.
std::vector<LateralEscapeObstaclePolygon>
CollectLateralEscapeObstaclePolygons(
    const WorldModel& world_model, const SafetyGuardianConfig& config,
    const std::string& unbuffered_prediction_id);

// Keep corridor and current-overlap objects. Current-overlap objects are
// checked from 1 s so peel-away search is not rejected at s=0.
std::vector<LateralEscapeObstaclePolygon>
FilterLateralEscapeObstaclePolygonsForSearch(
    const std::vector<LateralEscapeObstaclePolygon>& obstacle_polygons,
    const std::vector<WorldModelTrajectoryPoint>& trajectory_points,
    const LateralEscapeConfig& escape_config,
    const EgoGeometryConfig& ego_geometry,
    const std::string& force_include_source_id = std::string());

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_ACTION_LATERAL_ESCAPE_LATERAL_ESCAPE_SCENE_H_
