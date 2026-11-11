/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_RISK_PLANNING_PLANNING_CURVE_SUPPRESS_H_
#define SAFETY_GUARDIAN_TASKS_RISK_PLANNING_PLANNING_CURVE_SUPPRESS_H_

#include <vector>

#include "common/primary_driver/primary_driver_model.h"
#include "common/types/ego_state.h"
#include "common/world/world_model.h"

namespace deepway {
namespace safety_guardian {

// Shared by planner sway (Type B/C) and hard-steering curve suppress.
// Prefer raw Planning().trajectory; fall back to QueryPlanningTrajectory().
const std::vector<WorldModelTrajectoryPoint>* SelectSwayPlanningPath(
    const PrimaryDriverModel& primary);

// Peak |κ| over look-ahead on the selected path: point.kappa and |Δθ|/Δs
// (covers zero-filled κ on U-turns); also |ω|/v when v > 1 m/s.
// Callers should put the sanitized yaw rate on ego_state->yaw_rate.
bool ResolveSwayPeakPathKappa(
    const std::vector<WorldModelTrajectoryPoint>* path,
    const EgoState* ego_state, double look_ahead_sec, double* kappa);

// Hold-until gate: |κ| > kappa_on arms suppress for hold_sec after κ drops.
// kappa_on <= 0 disables the gate (never blocked).
struct CurveSuppressEval {
  bool blocked = false;
  // True only while holding after the instantaneous peak has cleared.
  bool hold_active = false;
};

class PlanningCurveSuppressGate {
 public:
  void Reset();

  CurveSuppressEval Update(double timestamp_sec, bool path_kappa_valid,
                           double path_kappa, double kappa_on,
                           double hold_sec);

 private:
  double suppress_until_sec_ = 0.0;
  bool has_suppress_until_ = false;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_RISK_PLANNING_PLANNING_CURVE_SUPPRESS_H_
