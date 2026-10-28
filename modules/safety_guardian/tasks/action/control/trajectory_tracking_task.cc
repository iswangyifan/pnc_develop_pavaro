/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/action/control/trajectory_tracking_task.h"

#include <algorithm>
#include <cmath>

#include "common/ego/escape_predicted_trajectory.h"
#include "common/ego/planning_path_collision.h"
#include "common/input/hnp_status.h"
#include "common/risk/risk_common.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/types/trajectory_point.h"

namespace deepway {
namespace safety_guardian {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kRadToDeg = 180.0 / kPi;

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

double FeedforwardSteeringDeg(double kappa, double wheel_base_m) {
  const double L = wheel_base_m > 1.0e-6 ? wheel_base_m : 5.0;
  const double ratio =
      pnc::TruckConfigProvider::GetConfig().tractor_config().steer_ratio();
  return std::atan(L * kappa) * ratio * kRadToDeg;
}

bool IsFinitePlanningPose(const WorldModelTrajectoryPoint& point) {
  return std::isfinite(point.x) && std::isfinite(point.y) &&
         std::isfinite(point.theta) && std::isfinite(point.kappa);
}

ResponseTrajectoryPoint ToTrackingPoint(
    const WorldModelTrajectoryPoint& src,
    const LateralEscapeConfig& escape_config) {
  ResponseTrajectoryPoint point;
  point.x = src.x;
  point.y = src.y;
  point.theta = src.theta;
  point.s = src.s;
  point.v = src.v;
  point.relative_time =
      std::isfinite(src.relative_time) ? src.relative_time : 0.0;
  point.acceleration = src.a;
  point.curvature = src.kappa;
  point.steering_feedforward = FeedforwardSteeringDeg(
      src.kappa, escape_config.tractor_wheel_base_m);
  point.dynamics_valid = true;
  return point;
}

// Same source as control LatController: ADCTrajectory.trajectory_point
// (PrimaryDriverModel.Planning().trajectory). Do not follow path_point,
// tracking-error-shifted predicted path, or control_adjusted trajectory.
SelectedTrajectory BuildPlanningTestTrajectory(
    const Frame& frame, const LateralEscapeConfig& escape_config) {
  SelectedTrajectory selected;
  const auto& planning = frame.primary_driver_model().Planning();
  selected.points.reserve(planning.trajectory.size());
  for (const auto& trajectory_point : planning.trajectory) {
    if (!IsFinitePlanningPose(trajectory_point)) {
      continue;
    }
    selected.points.emplace_back(
        ToTrackingPoint(trajectory_point, escape_config));
  }
  if (selected.points.size() < 2) {
    selected.reason = "tracking test mode: planning path unavailable";
    return selected;
  }

  selected.valid = true;
  selected.collision_avoidable = true;
  selected.dynamics_valid = true;
  // Force lateral type so LateralTracker runs; direction unused.
  selected.type = ResponseTrajectoryType::LATERAL_LEFT;
  selected.trajectory_id = frame.sequence_num();
  selected.create_time_sec = frame.timestamp_sec();
  const double horizon_sec = std::max(0.0, planning.total_path_time);
  selected.valid_until_sec = frame.timestamp_sec() + horizon_sec;
  selected.horizon_sec = horizon_sec;
  selected.deceleration_mps2 = 0.0;
  selected.reason = "tracking test mode: follow planning trajectory";
  return selected;
}

}  // namespace

TrajectoryTrackingTask::TrajectoryTrackingTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "TrajectoryTrackingTask";
}

bool TrajectoryTrackingTask::Init() { return true; }

void TrajectoryTrackingTask::Reset() {
  lateral_tracker_.Reset();
  if (injector_ != nullptr && injector_->internal() != nullptr) {
    injector_->internal()->reset_search_fsm();
  }
}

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

  const auto& config = injector_->internal()->config();
  const bool test_mode = config.lateral_escape.tracking_test_use_planning_path;
  // Tracking-test follows the primary planning curve. Only do that while the
  // primary function is active; otherwise skip compute and output.
  if (test_mode && !IsHnpStatusReady(frame->input_snapshot())) {
    lateral_tracker_.Reset();
    injector_->internal()->reset_search_fsm();
    output->reason = "tracking test mode: skipped, hnp not ready";
    return true;
  }

  SelectedTrajectory planning_test_trajectory;
  const SelectedTrajectory* selected = nullptr;
  if (test_mode) {
    planning_test_trajectory =
        BuildPlanningTestTrajectory(*frame, config.lateral_escape);
    selected = &planning_test_trajectory;
    // Persist for debug / downstream visibility of what Tracking followed.
    *frame->mutable_safety_codriver_model()
         ->action_workspace.mutable_selected_trajectory() =
        planning_test_trajectory;
  } else {
    selected =
        &frame->safety_codriver_model().action_workspace.selected_trajectory();
  }

  if (!test_mode) {
    auto* internal = injector_->internal().get();
    const auto avoidance_state = UpdateSearchFsm(*frame, internal);
    if (avoidance_state != SearchFsmState::ACTIVE) {
      // ELKA correction uses the lane centerline trajectory; track it even
      // when the obstacle-avoidance FSM is not ACTIVE.
      const auto& sg_selected =
          frame->safety_codriver_model().action_workspace.selected_trajectory();
      const bool is_elka =
          sg_selected.source == RiskType::EGO_ROAD_DEPARTURE;
      if (!is_elka) {
        lateral_tracker_.Reset();
        output->reason = internal->search_fsm_reason();
        return true;
      }
    }
    if (internal->followed_escape_path().valid &&
        (selected == nullptr || !selected->valid) &&
        FillSelectedFromFollowedEscapePath(*internal, *frame,
                                           &planning_test_trajectory)) {
      selected = &planning_test_trajectory;
      *frame->mutable_safety_codriver_model()
           ->action_workspace.mutable_selected_trajectory() =
          planning_test_trajectory;
    }
  }

  if (selected == nullptr || !selected->valid) {
    lateral_tracker_.Reset();
    ClearFollowedEscapePath(injector_->internal().get());
    if (test_mode && selected != nullptr) {
      output->reason = selected->reason;
    }
    return true;
  }

  output->selected_trajectory_id = selected->trajectory_id;
  if (!selected->evidence_ids.empty()) {
    output->primary_risk_evidence_id = selected->evidence_ids.front();
    output->controlling_evidence_id = selected->evidence_ids.front();
  }
  output->risk_severity = selected->severity;
  output->risk_source = selected->source;
  output->risk_target_id = selected->target_id;
  output->reason = selected->reason;

  if (selected->type == ResponseTrajectoryType::WARNING) {
    lateral_tracker_.Reset();
    ClearFollowedEscapePath(injector_->internal().get());
    output->state = GuardianState::WARN;
    return true;
  }

  // Test mode tracks planning path with steer only (no forced brake).
  if (selected->deceleration_mps2 > 1.0e-6) {
    output->decelerate_isvalid = true;
    output->decelerate = -selected->deceleration_mps2;
  }
  output->state = selected->type == ResponseTrajectoryType::EMERGENCY_BRAKE
      ? GuardianState::FAILSAFE
      : GuardianState::OVERRIDE;

  if (IsLateral(selected->type) &&
      !UpdateTightCurveBrakeOnly(*frame, injector_->internal().get())) {
    if (injector_->internal()->has_stanley_controller_conf()) {
      lateral_tracker_.Init(
          injector_->internal()->stanley_controller_conf());
    }
    auto control = lateral_tracker_.Evaluate(
        *frame, *selected, config.lateral_escape, config.elka);
    frame->mutable_safety_codriver_model()->trajectory_tracking_control =
        control;
    if (control.tracking_valid) {
      output->steering_isvalid = true;
      output->steering = control.limited_steering_deg;
      output->steering_rate = control.steering_rate_degps;
      if (!test_mode) {
        CaptureFollowedEscapePath(injector_->internal().get(), *frame,
                                  *selected);
        RebuildEgoPredictedFromSelectedEscape(frame, *selected,
                                              config);
      } else {
        ClearFollowedEscapePath(injector_->internal().get());
      }
    } else {
      ClearFollowedEscapePath(injector_->internal().get());
      output->decelerate_isvalid = true;
      const auto& limits = frame->ego_model().CapabilityLimits();
      output->decelerate =
          limits.valid ? SignedMaxBrakeDecelMps2(limits) : -5.0;
      output->steering_isvalid = false;
      output->state = GuardianState::FAILSAFE;
      if (!output->reason.empty()) {
        output->reason += " | ";
      }
      output->reason += "lateral tracking failed: ";
      output->reason += control.rejection_reason;
    }
  } else {
    ClearFollowedEscapePath(injector_->internal().get());
    lateral_tracker_.Reset();
  }
  LimitCandidateAction(*frame, output);
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
