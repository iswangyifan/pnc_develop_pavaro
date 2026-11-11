/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_EGO_PLANNING_PATH_COLLISION_H_
#define SAFETY_GUARDIAN_COMMON_EGO_PLANNING_PATH_COLLISION_H_

#include <vector>

#include "common/config/safety_guardian_config.h"
#include "common/ego/ego_predicted_trajectory.h"
#include "common/ego/planning_path_collision_result.h"
#include "common/foundation/safety_internal.h"

namespace deepway {
namespace safety_guardian {

class Frame;
struct GuardianOutput;

// Capture only an actual released longitudinal command for a front target.
void RecordForwardBrakeForStopHold(const Frame& frame,
                                  const GuardianOutput& output,
                                  SafetyInternal* internal);

// Planning-clear add-on (m) over a risk-task buffer: piecewise-linear lookup
// of add_m on lateral_escape.planning_buffer_add_speed_kph at |ego speed| kph,
// clamped at both ends and at 0. Empty or size-mismatched tables add 0.
double PlanningBufferAddM(const SafetyGuardianConfig& config,
                          const std::vector<double>& add_m,
                          double ego_speed_mps);

// ego_geometry.collision_buffer_m + planning_ego_buffer_add_m(ego speed);
// baked into planning_ego_predicted_trajectory.
double PlanningEgoCollisionBufferM(const SafetyGuardianConfig& config,
                                   double ego_speed_mps);

// Risk config with planning-clear buffers: ego and each obstacle class
// (generic / truck / VRU) get their risk buffer plus the speed-looked-up add.
SafetyGuardianConfig MakePlanningClearCollisionConfig(
    const SafetyGuardianConfig& config, double ego_speed_mps);

// Ego body along planning.trajectory (timed poses) vs prediction obstacles
// (static path + dynamic future) and OCC polygons when
// lateral_escape.planning_path_occ_enabled. Uses lateral_escape.planning_collision_ttc_sec
// and MakePlanningClearCollisionConfig buffers at the current ego speed; does
// not write obstacle.collision_info and does not change risk-task buffers.
bool PlanningPathHasImminentCollision(const Frame& frame,
                                      const SafetyGuardianConfig& config,
                                      std::vector<PathCollisionTarget>* targets = nullptr);

// Evaluate once per frame and share the result through SafetyCoDriverModel.
// Call after planning/world-model construction with the same config throughout
// the frame. An unavailable trajectory is not a clear planning path.
const PlanningPathCollisionResult& EvaluatePlanningPathCollision(
    Frame& frame, const SafetyGuardianConfig& config);

// Same geometric imminent check on a predicted trajectory with the caller's
// config buffers and a fixed 2.0s TTC (escape / non-planning callers).
// OCC scan follows lateral_escape.current_escape_occ_enabled.
bool PredictedTrajectoryHasImminentCollision(
    const EgoPredictedTrajectory& predicted, const Frame& frame,
    const SafetyGuardianConfig& config);

// Caller-specified horizon for action admission. Uses risk-task buffers,
// current_escape_occ_enabled. By default excludes targets currently behind the
// ego; escape validation must pass false to retain rear collision checks.
bool QueryResponsePathCollision(const EgoPredictedTrajectory& predicted,
                                const Frame& frame,
                                const SafetyGuardianConfig& config,
                                double horizon_sec,
                                std::vector<PathCollisionTarget>* targets,
                                bool exclude_currently_behind_ego = true);

// Followed/regenerated escape path still has geometric imminent collision.
bool EscapePathHasImminentCollision(const Frame& frame,
                                    const SafetyInternal& internal);

bool HasRiskAtLeastImminent(const Frame& frame);

// Lateral-admission variant of HasRiskAtLeastImminent: true only when an
// IMMINENT+ evidence is a lateral-steering-capable risk type (see
// IsLateralSteeringRiskType). EGO_* dynamics/planning risks and rear-fast
// must not arm the lateral SearchFSM; their response is brake/alarm only.
bool HasImminentLateralSteeringRisk(const Frame& frame);

// Effective lateral admission gate; existing lateral avoidance and IMMINENT+
// road departure at ACTIVE entry are exempt until IDLE. Curvature updates.
bool UpdateTightCurveBrakeOnly(const Frame& frame, SafetyInternal* internal);

// Search FSM outer IDLE/ACTIVE, once per frame.sequence_num() (C1/C2).
// SEARCH/HOLD/BRAKE_ONLY inside ACTIVE is decided by TrajectorySearchTask.
// Pending separation braking must be updated by search before exit evaluation.
SearchFsmState UpdateSearchFsm(Frame& frame, SafetyInternal* internal,
                              bool separation_brake_pending = false);

// True while the FSM is ACTIVE. Same once-per-sequence transition as Update.
bool IsSearchFsmActive(Frame& frame, SafetyInternal* internal);

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_EGO_PLANNING_PATH_COLLISION_H_
