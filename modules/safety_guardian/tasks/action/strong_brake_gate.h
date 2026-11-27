/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#ifndef SAFETY_GUARDIAN_TASKS_ACTION_STRONG_BRAKE_GATE_H_
#define SAFETY_GUARDIAN_TASKS_ACTION_STRONG_BRAKE_GATE_H_

#include <vector>

#include "common/action/trajectory_response.h"
#include "common/config/safety_guardian_config.h"
#include "common/types/trajectory_point.h"

namespace deepway {
namespace safety_guardian {
class Frame;
struct WorldModelObstacle;

// Arc-length mean of |kappa| over the forward interval projected from ego (0,0).
// Zero curvature returns +infinity radius; missing coverage returns false.
bool AverageForwardRadius(const std::vector<WorldModelTrajectoryPoint>& path,
                          double lookahead_m, double* radius_m);
bool IsStrongBrakeRainWiper(uint32_t wiper);

// Cheap checks ONLY: real current overlap -> three curvature paths -> wiper.
// All paths cover min(configured maximum, candidate reaction + stopping distance).
// Never checks target maturity/virtualness/motion state or performs rear rollout.
bool CheckStrongBrakeGeometry(const Frame& frame,
                               const WorldModelObstacle& obstacle,
                               const SafetyGuardianConfig& config,
                               double deceleration_mps2,
                               StrongBrakeDebug* debug);
}  // namespace safety_guardian
}  // namespace deepway
#endif  // SAFETY_GUARDIAN_TASKS_ACTION_STRONG_BRAKE_GATE_H_
