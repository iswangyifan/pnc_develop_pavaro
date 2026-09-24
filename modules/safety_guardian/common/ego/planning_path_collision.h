/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_EGO_PLANNING_PATH_COLLISION_H_
#define SAFETY_GUARDIAN_COMMON_EGO_PLANNING_PATH_COLLISION_H_

#include "common/config/safety_guardian_config.h"
#include "common/ego/ego_predicted_trajectory.h"
#include "common/foundation/safety_internal.h"

namespace deepway {
namespace safety_guardian {

class Frame;

// LTCP Mode A analog: ego body boxes along planning.trajectory (timed poses)
// vs current prediction / occupancy polygons. Body overlap with TTC <= 2.0s
// is treated as imminent collision risk.
bool PlanningPathHasImminentCollision(const Frame& frame,
                                      const SafetyGuardianConfig& config);

// Same geometric imminent check on a predicted trajectory (body overlap,
// TTC <= 2s). Used for the unadjusted planning path and the followed escape.
bool PredictedTrajectoryHasImminentCollision(
    const EgoPredictedTrajectory& predicted, const Frame& frame,
    const SafetyGuardianConfig& config);

// Followed/regenerated escape path still has geometric imminent collision.
bool EscapePathHasImminentCollision(const Frame& frame,
                                    const SafetyInternal& internal);

bool HasRiskAtLeastImminent(const Frame& frame);

// Lateral avoidance FSM, once per frame.sequence_num():
//   IDLE   -- evidence >= IMMINENT --> ACTIVE (mode SEARCH)
//   ACTIVE -- planning path clear for planning_clear_confirm_frames --> IDLE
// SEARCH/HOLD inside ACTIVE is decided by TrajectorySearchTask:
// search frames stay SEARCH; the next frame HOLDs the followed path.
LateralAvoidanceState UpdateLateralAvoidanceState(const Frame& frame,
                                                  SafetyInternal* internal);

// True while the FSM is ACTIVE. Same once-per-sequence transition as Update.
bool ShouldHoldLateralAvoidance(const Frame& frame, SafetyInternal* internal);

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_EGO_PLANNING_PATH_COLLISION_H_
