/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_ACTION_LATERAL_ESCAPE_LATERAL_ESCAPE_DYNAMICS_H_
#define SAFETY_GUARDIAN_ACTION_LATERAL_ESCAPE_LATERAL_ESCAPE_DYNAMICS_H_

#include <chrono>
#include <limits>
#include <string>
#include <vector>

#include "common/config/safety_guardian_config.h"
#include "common/debug/lateral_escape_debug.h"
#include "common/ego/ego_model.h"
#include "common/ego/ego_capability_limits.h"
#include "common/world/world_model.h"
#include "tasks/action/lateral_escape/lateral_escape_scene.h"

namespace deepway {
namespace safety_guardian {

struct LateralEscapeDynamicsResult {
  bool valid = false;
  bool dynamics_valid = false;
  bool trailer_jointed = false;
  bool trailer_trajectory_valid = false;
  double max_abs_curvature = 0.0;
  double max_lateral_acceleration_mps2 = 0.0;
  double max_abs_steering_feedforward_deg = 0.0;
  double max_abs_steering_rate_degps = 0.0;
  double max_abs_articulation_angle_deg = 0.0;
  double max_abs_articulation_rate_degps = 0.0;
  double trailer_obstacle_clearance_m =
      std::numeric_limits<double>::infinity();
  double trailer_restricted_line_clearance_m =
      std::numeric_limits<double>::infinity();
  std::string blocked_reason;
};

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
    std::vector<LateralEscapePathPoint>* path);

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_ACTION_LATERAL_ESCAPE_LATERAL_ESCAPE_DYNAMICS_H_
