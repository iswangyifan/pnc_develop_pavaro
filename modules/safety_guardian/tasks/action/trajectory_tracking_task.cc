/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/action/trajectory_tracking_task.h"

#include <algorithm>
#include <cmath>

namespace deepway {
namespace safety_guardian {
namespace {

bool IsLateral(ResponseTrajectoryType type) {
  return type == ResponseTrajectoryType::LATERAL_LEFT ||
         type == ResponseTrajectoryType::LATERAL_RIGHT;
}

double Clamp(double value, double lower, double upper) {
  return std::max(lower, std::min(value, upper));
}

void ClearCandidateAction(GuardianOutput* output) {
  output->emergency_brake_required = false;
  output->emergency_steering_required = false;
  output->decelerate_isvalid = false;
  output->steering_isvalid = false;
  output->decelerate = 0.0;
  output->steering = 0.0;
  output->steering_rate = 0.0;
}

void LimitCandidateAction(const Frame& frame, GuardianOutput* output) {
  output->emergency_brake_required = output->decelerate_isvalid;
  output->emergency_steering_required = output->steering_isvalid;

  const auto& limits = frame.ego_model().CapabilityLimits();
  if (!limits.valid) {
    return;
  }
  if (output->decelerate_isvalid) {
    output->decelerate =
        Clamp(output->decelerate, limits.min_allowed_decelerate_mps2,
              limits.max_allowed_decelerate_mps2);
  }
  if (output->steering_isvalid) {
    output->steering = Clamp(output->steering,
                             -limits.max_abs_steering_deg,
                             limits.max_abs_steering_deg);
    output->steering_rate =
        std::min(std::fabs(output->steering_rate),
                 limits.max_abs_steering_rate_degps);
  }
}

}  // namespace

TrajectoryTrackingTask::TrajectoryTrackingTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "TrajectoryTrackingTask";
}

bool TrajectoryTrackingTask::Init() { return true; }

void TrajectoryTrackingTask::Reset() { lateral_tracker_.Reset(); }

bool TrajectoryTrackingTask::Execute(Frame* frame, GuardianOutput* output) {
  if (frame == nullptr || output == nullptr || injector_ == nullptr) {
    return false;
  }
  output->selected_trajectory_id = 0;
  output->controlling_evidence_id.clear();
  output->primary_risk_evidence_id.clear();
  output->state = GuardianState::OBSERVE;
  ClearCandidateAction(output);
  frame->mutable_safety_codriver_model()->trajectory_tracking_control =
      TrajectoryTrackingControl{};
  const auto& selected =
      frame->safety_codriver_model().action_workspace.selected_trajectory();
  if (!selected.valid) {
    lateral_tracker_.Reset();
    return true;
  }

  output->selected_trajectory_id = selected.trajectory_id;
  if (!selected.evidence_ids.empty()) {
    output->primary_risk_evidence_id = selected.evidence_ids.front();
    output->controlling_evidence_id = selected.evidence_ids.front();
  }
  output->risk_severity = selected.severity;
  output->risk_source = selected.source;
  output->risk_target_id = selected.target_id;
  output->reason = selected.reason;

  if (selected.type == ResponseTrajectoryType::WARNING) {
    lateral_tracker_.Reset();
    output->state = GuardianState::WARN;
    return true;
  }

  output->decelerate_isvalid = true;
  output->decelerate = -selected.deceleration_mps2;
  output->state = selected.type == ResponseTrajectoryType::EMERGENCY_BRAKE
      ? GuardianState::FAILSAFE
      : GuardianState::OVERRIDE;

  if (IsLateral(selected.type)) {
    const auto& config = injector_->internal()->config();
    auto control = lateral_tracker_.Evaluate(
        *frame, selected, config.lateral_escape);
    frame->mutable_safety_codriver_model()->trajectory_tracking_control =
        control;
    if (control.tracking_valid) {
      output->steering_isvalid = true;
      output->steering = control.limited_steering_deg;
      output->steering_rate = control.steering_rate_degps;
    } else {
      output->decelerate =
          -frame->safety_codriver_model()
               .action_workspace.search_space()
               .deceleration_max_mps2;
      output->steering_isvalid = false;
      output->state = GuardianState::FAILSAFE;
      if (!output->reason.empty()) {
        output->reason += " | ";
      }
      output->reason += "lateral tracking failed: ";
      output->reason += control.rejection_reason;
    }
  } else {
    lateral_tracker_.Reset();
  }
  LimitCandidateAction(*frame, output);
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
