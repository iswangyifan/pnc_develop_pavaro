/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_SAFETY_CODRIVER_SAFETY_CODRIVER_MODEL_H_
#define SAFETY_GUARDIAN_COMMON_SAFETY_CODRIVER_SAFETY_CODRIVER_MODEL_H_

#include <string>

#include "common/action/action_workspace.h"
#include "common/action/trajectory_tracking_control.h"
#include "common/debug/lateral_escape_debug.h"
#include "common/ego/planning_path_collision_result.h"
#include "common/guardian/guardian_state.h"
#include "common/permission/control_permission.h"
#include "common/risk/risk_ledger.h"
#include "common/safety_codriver/alarm_output.h"

namespace deepway {
namespace safety_guardian {

struct SafetyCoDriverActionSnapshot {
  bool valid = false;
  bool emergency_brake_required = false;
  bool emergency_steering_required = false;
  bool decelerate_isvalid = false;
  bool steering_isvalid = false;
  double decelerate = 0.0;
  double steering = 0.0;
  double steering_rate = 0.0;
};

struct SafetyCoDriverModel {
  bool HasHighestRisk() const {
    return risk_ledger.HighestSeverityEvidence() != nullptr;
  }
  bool HasActionSnapshot() const { return action_snapshot.valid; }
  bool HasFinalOutputSnapshot() const { return final_output_snapshot.valid; }
  bool HasActiveAlarm() const { return alarms.AnyActive(); }

  void ResetForFrame(uint64_t frame_sequence_num) {
    control_permission = ControlPermissionDecision{};
    risk_ledger.ResetForFrame(frame_sequence_num);
    action_workspace.Clear();
    trajectory_tracking_control = TrajectoryTrackingControl{};
    lateral_escape_debug = LateralEscapeDebug{};
    planning_path_collision = PlanningPathCollisionResult{};
    alarms.Clear();
    guardian_state = GuardianState::OBSERVE;
    action_snapshot = SafetyCoDriverActionSnapshot{};
    final_output_snapshot = SafetyCoDriverActionSnapshot{};
    final_output_released = false;
    output_guard_applied = false;
    hnp_output_suppressed = false;
    force_suppress_control = false;
    reason.clear();
  }

  GuardianState guardian_state = GuardianState::OBSERVE;
  ControlPermissionDecision control_permission;

  RiskLedger risk_ledger;
  ActionWorkspace action_workspace;
  TrajectoryTrackingControl trajectory_tracking_control;
  LateralEscapeDebug lateral_escape_debug;
  PlanningPathCollisionResult planning_path_collision;
  AlarmOutput alarms;

  SafetyCoDriverActionSnapshot action_snapshot;
  SafetyCoDriverActionSnapshot final_output_snapshot;

  bool final_output_released = false;
  bool output_guard_applied = false;
  // require=true and HNP not ready → suppress alarms + control.
  bool hnp_output_suppressed = false;
  // require=false and hnp_not_ready_control_permission=false → control only.
  bool force_suppress_control = false;
  std::string reason;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_SAFETY_CODRIVER_SAFETY_CODRIVER_MODEL_H_
