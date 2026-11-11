/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_ACTION_LATERAL_ESCAPE_LATERAL_ESCAPE_PATH_H_
#define SAFETY_GUARDIAN_ACTION_LATERAL_ESCAPE_LATERAL_ESCAPE_PATH_H_

#include <string>
#include <vector>

#include "common/debug/lateral_escape_debug.h"
#include "common/config/safety_guardian_config.h"
#include "common/ego/ego_model.h"
#include "common/world/world_model.h"

namespace deepway {
namespace safety_guardian {

struct LateralEscapePathPlan {
  std::vector<LateralEscapePathPoint> points;
  LateralEscapeQuinticStitch stitch;
  bool stitch_used = false;
  double target_l_m = 0.0;
  double max_frenet_ay_mps2 = 0.0;
  std::string reject_reason;
};

// Forward-only pure-pursuit rollout on the offset LEAD reference: controller
// period 0.2s, horizon 3s. Uses the same start-state stitch as the search path.
LateralEscapePathPlan PlanElkaPursuitPath(
    const WorldModel& world_model, const EgoModel& ego_model, double target_l,
    const LateralEscapeConfig& escape_config, const ElkaConfig& elka_config,
    const LateralEscapeQuinticStitch& prev_stitch = {});

// Absolute Frenet target_l on the LEAD reference (fallback: predicted path).
// Used while following so the sticky offset is not stacked on current ego_l.
// If already at target_l, samples a constant-l hold along the remaining
// reference instead of rejecting.
LateralEscapePathPlan PlanLateralEscapePathToTargetL(
    const WorldModel& world_model,
    const EgoModel& ego_model,
    const std::vector<WorldModelTrajectoryPoint>& fallback_trajectory,
    double target_l,
    const LateralEscapeConfig& escape_config,
    const LateralEscapeQuinticStitch& prev_stitch = {},
    double max_lateral_acceleration_mps2 = 0.0);

// Fallback-only variant: lengthens the maneuver (within the same reference and
// max_consider_path_s_m) to satisfy the unchanged lateral acceleration limit.
// Does not relax the terminal offset, road constraints or collision checks.
LateralEscapePathPlan PlanAccelerationLimitedEscapePathToTargetL(
    const WorldModel& world_model, const EgoModel& ego_model,
    const std::vector<WorldModelTrajectoryPoint>& fallback_trajectory,
    double target_l, const LateralEscapeConfig& escape_config,
    const LateralEscapeQuinticStitch& prev_stitch,
    double max_lateral_acceleration_mps2);

// LTCP-style quintic l(s) on the LEAD reference (fallback: predicted path).
// s=0 uses ego Frenet (l, l', l''=0) or a stitched previous state;
// s=ds uses (ego_l+sign*shift, 0, 0). Analytic |ay|=v^2|l''| is checked at
// l'''=0 roots. max_lateral_acceleration_mps2<=0 uses 3.0 (SG capability default).
LateralEscapePathPlan PlanLateralEscapeAvoidancePath(
    const WorldModel& world_model,
    const EgoModel& ego_model,
    const std::vector<WorldModelTrajectoryPoint>& fallback_trajectory,
    int direction_sign,
    double lateral_shift_m,
    const LateralEscapeConfig& escape_config,
    const LateralEscapeQuinticStitch& prev_stitch = {},
    double max_lateral_acceleration_mps2 = 0.0);

std::vector<LateralEscapePathPoint> BuildLateralEscapeAvoidancePath(
    const WorldModel& world_model,
    const EgoModel& ego_model,
    const std::vector<WorldModelTrajectoryPoint>& fallback_trajectory,
    int direction_sign,
    double lateral_shift_m,
    const LateralEscapeConfig& escape_config);

std::vector<LateralEscapePathPoint> BuildLateralEscapeAvoidancePath(
    const std::vector<WorldModelTrajectoryPoint>& trajectory_points,
    int direction_sign,
    double lateral_shift_m,
    const LateralEscapeConfig& escape_config);

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_ACTION_LATERAL_ESCAPE_LATERAL_ESCAPE_PATH_H_

