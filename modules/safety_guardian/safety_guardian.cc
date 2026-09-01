/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "safety_guardian.h"

#include <chrono>
#include <cmath>
#include <sstream>

#include "common/config/safety_guardian_config_loader.h"
#include "common/logger.h"
#include "tasks/task_factory.h"

namespace deepway {
namespace safety_guardian {
namespace {

bool IsFresh(const TopicState& topic, double now_sec,
             double topic_timeout_sec) {
  return topic.received &&
         now_sec - topic.last_receive_time_sec <= topic_timeout_sec;
}

bool IsPermissionInputFresh(const TopicState& topic, double now_sec,
                            double timeout_sec) {
  const double age_sec = now_sec - topic.last_receive_time_sec;
  return topic.received && age_sec >= 0.0 && age_sec <= timeout_sec;
}

void AddPermissionBlocker(
    const std::string& code, const std::string& reason,
    std::vector<ControlPermissionBlocker>* blockers) {
  blockers->push_back(ControlPermissionBlocker{code, reason});
}

void AddPermissionHealthIssue(const ControlPermissionBlocker& blocker,
                              const std::string& target,
                              InputHealth* health) {
  health->issues.emplace_back(ModelIssue{blocker.code, blocker.reason, target,
                                         "ready", 0.0, "bool", 0.0});
}

double SelectFrameTimestampSec(const InputSnapshot& input_snapshot,
                               double fallback_timestamp_sec) {
  const double candidates[] = {
      input_snapshot.planning_snapshot.timestamp_sec,
      input_snapshot.control_snapshot.timestamp_sec,
      input_snapshot.localization_snapshot.header().timestamp_sec(),
      input_snapshot.chassis_snapshot.vehicle_speed_info()
          .header()
          .timestamp_sec(),
      input_snapshot.prediction_snapshot.header().timestamp_sec(),
      input_snapshot.occ_obstacle_snapshot.header().timestamp_sec(),
      input_snapshot.map_mark_snapshot.timestamp_sec,
  };
  for (const double timestamp_sec : candidates) {
    if (std::isfinite(timestamp_sec) && timestamp_sec > 0.0) {
      return timestamp_sec;
    }
  }
  return fallback_timestamp_sec;
}

std::string TraceRiskName(RiskSeverity severity) {
  switch (severity) {
    case RiskSeverity::WARNING: return "WARNING";
    case RiskSeverity::IMMINENT: return "IMMINENT";
    case RiskSeverity::CRITICAL: return "CRITICAL";
    case RiskSeverity::NONE:
    default: return "NONE";
  }
}

TaskTraceDebug SnapshotTaskTrace(const std::string& name, const Frame& frame,
                                 const GuardianOutput& output) {
  TaskTraceDebug trace;
  trace.name = name;
  trace.evidence_count_before =
      frame.safety_codriver_model().risk_ledger.evidences().size();
  trace.selected_trajectory_count_before =
      output.selected_trajectory_id == 0 ? 0 : 1;
  trace.risk_before = TraceRiskName(output.risk_severity);
  trace.brake_before = output.emergency_brake_required;
  trace.steer_before = output.emergency_steering_required;
  return trace;
}

void FinishTaskTrace(const Frame& frame, const GuardianOutput& output,
                     bool success, double duration_ms, TaskTraceDebug* trace) {
  trace->success = success;
  trace->duration_ms = duration_ms;
  trace->evidence_count_after =
      frame.safety_codriver_model().risk_ledger.evidences().size();
  trace->selected_trajectory_count_after =
      output.selected_trajectory_id == 0 ? 0 : 1;
  trace->risk_after = TraceRiskName(output.risk_severity);
  trace->brake_after = output.emergency_brake_required;
  trace->steer_after = output.emergency_steering_required;
  std::ostringstream summary;
  if (trace->evidence_count_after != trace->evidence_count_before) {
    summary << "evidence " << trace->evidence_count_before << "->"
            << trace->evidence_count_after;
  }
  if (trace->selected_trajectory_count_after !=
      trace->selected_trajectory_count_before) {
    if (summary.tellp() > 0) summary << ", ";
    summary << "trajectories " << trace->selected_trajectory_count_before
            << "->" << trace->selected_trajectory_count_after;
  }
  if (trace->risk_after != trace->risk_before) {
    if (summary.tellp() > 0) summary << ", ";
    summary << "risk " << trace->risk_before << "->" << trace->risk_after;
  }
  if (trace->brake_after != trace->brake_before) {
    if (summary.tellp() > 0) summary << ", ";
    summary << "brake " << (trace->brake_before ? "on" : "off") << "->"
            << (trace->brake_after ? "on" : "off");
  }
  if (trace->steer_after != trace->steer_before) {
    if (summary.tellp() > 0) summary << ", ";
    summary << "steer " << (trace->steer_before ? "on" : "off") << "->"
            << (trace->steer_after ? "on" : "off");
  }
  trace->summary = summary.str();
}

bool IsStageEnabled(const SafetyGuardianConfig& config,
                    const std::string& stage_name) {
  if (stage_name == "ContextBuildTask") {
    return config.stage.context_build_enabled;
  }
  if (stage_name == "RiskAssessmentTask") {
    return config.stage.risk_assessment_enabled;
  }
  if (stage_name == "ResponseActionTask") {
    return config.stage.response_action_enabled;
  }
  return true;
}

// Mirrors deepway::safety::Safety::IsHNPStatusReady using chassis
// VehicleBodyInfo.hnp_work_status (same enum values as pnc::HNPStatus::Status).
bool IsHnpStatusReady(const InputSnapshot& input) {
  const auto& body = input.chassis_snapshot.vehicle_body_info();
  if (!body.has_hnp_work_status()) {
    return false;
  }
  const int status = body.hnp_work_status();
  if (status == 0 ||  // HNP_OFF
      status == 1 ||  // HNP_REJECT
      status == 2 ||  // HNP_READY
      status == 7) {  // HNP_FAILURE
    return false;
  }
  return true;
}

}  // namespace

bool SafetyGuardian::Init(const std::string& config_file_path) {
  injector_ = std::make_shared<DependencyInjector>();
  injector_->internal()->Init();

  SafetyGuardianConfig config;
  std::string config_error;
  if (!LoadSafetyGuardianConfig(config_file_path, &config, &config_error)) {
    return false;
  }
  injector_->internal()->set_config(config);
  control_permission_state_machine_.Init(
      config.control_permission.configured_level,
      config.control_permission.recovery_stable_sec);

  if (!diagnosis_.Init()) {
    return false;
  }
  stages_ = TaskFactory::CreateDefaultTasks(injector_);
  for (const auto& stage : stages_) {
    if (stage == nullptr || !stage->Init()) {
      return false;
    }
  }
  return true;
}

bool SafetyGuardian::BuildFrame(const InputSnapshot& input_snapshot,
                                 Frame* frame) {
  if (frame == nullptr || injector_ == nullptr ||
      injector_->internal() == nullptr) {
    return false;
  }
  const auto now = std::chrono::system_clock::now().time_since_epoch();
  const double fallback_timestamp_sec =
      std::chrono::duration_cast<std::chrono::duration<double>>(now).count();
  const double timestamp_sec =
      SelectFrameTimestampSec(input_snapshot, fallback_timestamp_sec);
  if (!frame->Init(injector_->internal()->NextSequence(), timestamp_sec,
                   input_snapshot)) {
    return false;
  }
  UpdateInputHealth(input_snapshot, timestamp_sec, frame);
  return true;
}

void SafetyGuardian::UpdateInputHealth(const InputSnapshot& input_snapshot,
                                       double timestamp_sec,
                                       Frame* frame) const {
  auto* health = frame->mutable_input_health();
  const double topic_timeout_sec =
      injector_->internal()->config().input.topic_timeout_sec;
  const bool localization_ready =
      IsFresh(input_snapshot.localization, timestamp_sec, topic_timeout_sec);
  const bool chassis_ready =
      IsFresh(input_snapshot.chassis, timestamp_sec, topic_timeout_sec);
  const bool planning_ready =
      IsFresh(input_snapshot.planning, timestamp_sec, topic_timeout_sec);
  const bool control_ready =
      IsFresh(input_snapshot.control, timestamp_sec, topic_timeout_sec);

  health->required_inputs_ready = localization_ready && chassis_ready;
  health->allow_control_release =
      health->required_inputs_ready && planning_ready && control_ready;

  if (!health->required_inputs_ready) {
    health->reason = "required localization/chassis input is missing or stale";
    health->issues.emplace_back(ModelIssue{
        "INPUT_LOCALIZATION_OR_CHASSIS_UNAVAILABLE", health->reason,
        "localization/chassis", "ready", 0.0, "bool", 0.0});
  } else if (!health->allow_control_release) {
    health->reason = "planning/control input is missing or stale";
    health->issues.emplace_back(ModelIssue{
        "INPUT_PLANNING_OR_CONTROL_UNAVAILABLE", health->reason,
        "planning/control", "ready", 0.0, "bool", 0.0});
  }
}

bool SafetyGuardian::UpdateControlPermission(Frame* frame) {
  if (frame == nullptr || injector_ == nullptr ||
      injector_->internal() == nullptr) {
    return false;
  }
  const auto& input = frame->input_snapshot();
  const auto& config = injector_->internal()->config();
  const double now_sec = frame->timestamp_sec();
  const double timeout_sec = config.input.topic_timeout_sec;
  auto* health = frame->mutable_input_health();
  health->observation_blockers.clear();
  health->longitudinal_blockers.clear();
  health->lateral_blockers.clear();
  health->issues.clear();

  const bool localization_fresh = IsPermissionInputFresh(
      input.localization, now_sec, timeout_sec);
  const bool chassis_fresh = IsPermissionInputFresh(
      input.chassis, now_sec, timeout_sec);
  const bool planning_fresh = IsPermissionInputFresh(
      input.planning, now_sec, timeout_sec);
  const bool control_fresh = IsPermissionInputFresh(
      input.control, now_sec, timeout_sec);
  const bool lane_fresh =
      (IsPermissionInputFresh(input.em_lanes, now_sec, timeout_sec) &&
       (input.em_lane_snapshot.lane_mark_size() > 0 ||
        input.em_lane_snapshot.lane_info_size() > 0 ||
        input.em_lane_snapshot.left_road_boudary_size() > 1 ||
        input.em_lane_snapshot.right_road_boudary_size() > 1)) ||
      (IsPermissionInputFresh(input.reference_lines, now_sec, timeout_sec) &&
       input.reference_line_snapshot.has_message &&
       !input.reference_line_snapshot.lines.empty());

  if (!localization_fresh || !frame->ego_model().HasState()) {
    AddPermissionBlocker("LOCALIZATION_UNAVAILABLE",
                         "localization is missing, stale, or invalid",
                         &health->observation_blockers);
  }
  if (!chassis_fresh || !frame->ego_model().HasChassis()) {
    AddPermissionBlocker("CHASSIS_UNAVAILABLE",
                         "chassis is missing, stale, or invalid",
                         &health->observation_blockers);
  }
  health->observation_ready = health->observation_blockers.empty();
  health->longitudinal_blockers = health->observation_blockers;
  if (!planning_fresh || !input.planning_snapshot.has_message) {
    AddPermissionBlocker("PLANNING_UNAVAILABLE",
                         "planning is missing or stale",
                         &health->longitudinal_blockers);
  }
  if (!control_fresh || !input.control_snapshot.has_message) {
    AddPermissionBlocker("CONTROL_UNAVAILABLE", "control is missing or stale",
                         &health->longitudinal_blockers);
  }
  if (input.chassis_snapshot.brake_info().ebs_fault()) {
    AddPermissionBlocker("EBS_FAULT", "EBS fault prevents brake release",
                         &health->longitudinal_blockers);
  }
  if (!frame->ego_model().HasCapabilityLimits()) {
    AddPermissionBlocker("BRAKE_CAPABILITY_INVALID",
                         "ego braking capability model is invalid",
                         &health->longitudinal_blockers);
  }
  health->longitudinal_ready = health->longitudinal_blockers.empty();

  health->lateral_blockers = health->longitudinal_blockers;
  if (!input.chassis_snapshot.steer_info().steer_angle_isvalid() ||
      !input.chassis_snapshot.steer_info().steer_angle_speed_isvalid()) {
    AddPermissionBlocker(
        "STEERING_FEEDBACK_INVALID",
        "steering angle or steering rate feedback is invalid",
        &health->lateral_blockers);
  }
  if (input.chassis_snapshot.steer_info().steer_fault()) {
    AddPermissionBlocker("STEERING_FAULT",
                         "steering fault prevents lateral release",
                         &health->lateral_blockers);
  }
  if (!lane_fresh) {
    AddPermissionBlocker("LANE_GEOMETRY_UNAVAILABLE",
                         "lane or reference-line geometry is missing or stale",
                         &health->lateral_blockers);
  }
  if (input.chassis_snapshot.vehicle_body_info().is_trailer_jointed()) {
    // Ego trailer pose only; /v2v/.../lidar_trailer_detection is lead-vehicle
    // data and must not gate ego lateral permission.
    const bool trailer_ready =
        IsPermissionInputFresh(input.trailer_detection, now_sec, timeout_sec) &&
        input.trailer_detection_snapshot.valid();
    if (!trailer_ready) {
      AddPermissionBlocker(
          "TRAILER_POSE_UNAVAILABLE",
          "connected trailer pose is missing, stale, or invalid",
          &health->lateral_blockers);
    }
  }
  health->lateral_ready = health->lateral_blockers.empty();
  health->required_inputs_ready = health->observation_ready;
  health->allow_control_release = health->longitudinal_ready;
  if (!health->observation_ready) {
    health->reason = "observation inputs are unavailable";
  } else if (!health->longitudinal_ready) {
    health->reason = "longitudinal control prerequisites are unavailable";
  } else if (!health->lateral_ready) {
    health->reason = "lateral control prerequisites are unavailable";
  } else {
    health->reason.clear();
  }
  for (const auto& blocker : health->observation_blockers) {
    AddPermissionHealthIssue(blocker, "observation", health);
  }
  if (health->observation_ready) {
    for (const auto& blocker : health->longitudinal_blockers) {
      AddPermissionHealthIssue(blocker, "longitudinal", health);
    }
  }
  if (health->longitudinal_ready) {
    for (const auto& blocker : health->lateral_blockers) {
      AddPermissionHealthIssue(blocker, "lateral", health);
    }
  }

  ControlPermissionLevel health_ceiling = ControlPermissionLevel::ALERT_ONLY;
  if (health->longitudinal_ready) {
    health_ceiling = health->lateral_ready
                         ? ControlPermissionLevel::LONGITUDINAL_LATERAL
                         : ControlPermissionLevel::LONGITUDINAL_BRAKE;
  }
  auto* decision =
      &frame->mutable_safety_codriver_model()->control_permission;
  decision->longitudinal_blockers = health->longitudinal_blockers;
  decision->lateral_blockers = health->lateral_blockers;
  control_permission_state_machine_.Update(now_sec, health_ceiling, decision);
  return true;
}

void SafetyGuardian::UpdateSafetyCoDriverActionSnapshot(
    Frame* frame, const GuardianOutput& output) const {
  if (frame == nullptr) {
    return;
  }
  auto* model = frame->mutable_safety_codriver_model();
  // Preserve risk_ledger / action_workspace / tracking / escape / permission
  // already filled during the frame pipeline; only refresh output snapshots.
  model->guardian_state = output.state;
  model->action_snapshot = SafetyCoDriverActionSnapshot{};
  model->action_snapshot.valid = true;
  model->action_snapshot.emergency_brake_required =
      output.emergency_brake_required;
  model->action_snapshot.emergency_steering_required =
      output.emergency_steering_required;
  model->action_snapshot.decelerate_isvalid = output.decelerate_isvalid;
  model->action_snapshot.steering_isvalid = output.steering_isvalid;
  model->action_snapshot.decelerate = output.decelerate;
  model->action_snapshot.steering = output.steering;
  model->action_snapshot.steering_rate = output.steering_rate;
  model->reason = output.reason;
}

void SafetyGuardian::UpdateGuardianState(const Frame& frame,
                                         GuardianOutput* output) {
  if (output == nullptr || injector_ == nullptr ||
      injector_->internal() == nullptr) {
    return;
  }
  const auto configured =
      frame.safety_codriver_model().control_permission.configured_level;
  if (configured == ControlPermissionLevel::MONITOR_ONLY) {
    // Monitor mode: keep OBSERVE on the wire even if internal risks fired.
    output->state = GuardianState::OBSERVE;
    injector_->internal()->set_guardian_state(output->state);
    return;
  }
  if (output->emergency_brake_required ||
      output->emergency_steering_required || output->decelerate_isvalid ||
      output->steering_isvalid) {
    output->state = GuardianState::OVERRIDE;
  } else if (output->risk_severity != RiskSeverity::NONE) {
    output->state = GuardianState::WARN;
  } else {
    output->state = GuardianState::OBSERVE;
  }
  injector_->internal()->set_guardian_state(output->state);
}

bool SafetyGuardian::ApplyOutputGuards(const Frame& frame,
                                       GuardianOutput* output) const {
  if (output == nullptr) {
    return false;
  }
  const bool requested_brake = output->emergency_brake_required ||
                               output->decelerate_isvalid;
  const bool requested_steer = output->emergency_steering_required ||
                               output->steering_isvalid;
  bool brake_blocked = false;
  bool steer_blocked = false;
  const auto& permission = frame.safety_codriver_model().control_permission;
  const auto released_level = permission.released_level;
  const bool monitor_only =
      permission.configured_level == ControlPermissionLevel::MONITOR_ONLY ||
      released_level == ControlPermissionLevel::MONITOR_ONLY;
  if (!AllowsLongitudinalBrake(released_level) || monitor_only) {
    brake_blocked = requested_brake;
    output->emergency_brake_required = false;
    output->decelerate_isvalid = false;
    output->decelerate = 0.0;
  }
  if (!AllowsLateralControl(released_level) || monitor_only) {
    steer_blocked = requested_steer;
    output->emergency_steering_required = false;
    output->steering_isvalid = false;
    output->steering = 0.0;
    output->steering_rate = 0.0;
  }
  if (brake_blocked || steer_blocked || monitor_only) {
    if (!output->reason.empty()) {
      output->reason += " | ";
    }
    if (monitor_only) {
      output->reason += "control_permission_monitor_only";
      output->reason += " configured_level=";
      output->reason +=
          ControlPermissionLevelName(permission.configured_level);
      output->reason += " released_level=";
      output->reason += ControlPermissionLevelName(released_level);
    } else {
      output->reason += "control_permission_blocked:";
      if (brake_blocked) {
        output->reason += " longitudinal";
      }
      if (steer_blocked) {
        output->reason += " lateral";
      }
      output->reason += " released_level=";
      output->reason += ControlPermissionLevelName(released_level);
    }
  }
  return true;
}

void SafetyGuardian::UpdateSafetyCoDriverFinalOutput(
    const GuardianOutput& output, Frame* frame) const {
  if (frame == nullptr) {
    return;
  }
  auto* model = frame->mutable_safety_codriver_model();
  model->guardian_state = output.state;
  model->final_output_snapshot.valid = true;
  model->final_output_snapshot.emergency_brake_required =
      output.emergency_brake_required;
  model->final_output_snapshot.emergency_steering_required =
      output.emergency_steering_required;
  model->final_output_snapshot.decelerate_isvalid = output.decelerate_isvalid;
  model->final_output_snapshot.steering_isvalid = output.steering_isvalid;
  model->final_output_snapshot.decelerate = output.decelerate;
  model->final_output_snapshot.steering = output.steering;
  model->final_output_snapshot.steering_rate = output.steering_rate;
  model->final_output_released = output.emergency_brake_required ||
                                 output.emergency_steering_required ||
                                 output.decelerate_isvalid ||
                                 output.steering_isvalid;
  model->output_guard_applied = model->action_snapshot.valid &&
      (model->action_snapshot.emergency_brake_required !=
           output.emergency_brake_required ||
       model->action_snapshot.emergency_steering_required !=
           output.emergency_steering_required ||
       model->action_snapshot.decelerate_isvalid != output.decelerate_isvalid ||
       model->action_snapshot.steering_isvalid != output.steering_isvalid);
  model->reason = output.reason;
}

const SafetyGuardianConfig* SafetyGuardian::config() const {
  if (injector_ == nullptr || injector_->internal() == nullptr) {
    return nullptr;
  }
  return &injector_->internal()->config();
}

bool SafetyGuardian::Process(const InputSnapshot& input_snapshot,
                             GuardianOutput* output) {
  if (injector_ != nullptr && injector_->internal() != nullptr) {
    AINFO << " ================ safety sequence_num: "
          << injector_->internal()->sequence_num();
  }
  return RunOnce(input_snapshot, output);
}

bool SafetyGuardian::RunOnce(const InputSnapshot& input_snapshot,
                             GuardianOutput* output) {
  if (output == nullptr) {
    return false;
  }
  *output = GuardianOutput{};

  if (injector_ != nullptr && injector_->internal() != nullptr &&
      injector_->internal()->config().require_hnp_ready_to_run &&
      !IsHnpStatusReady(input_snapshot)) {
    output->reason = "skipped:hnp_not_ready";
    AINFO << "HNP status not ready, skip safety_guardian";
    return true;
  }

  Frame frame;
  if (!BuildFrame(input_snapshot, &frame)) {
    return false;
  }
  for (std::size_t stage_index = 0; stage_index < stages_.size();
       ++stage_index) {
    const auto& stage = stages_[stage_index];
    if (stage == nullptr) {
      return false;
    }
    auto trace = SnapshotTaskTrace(stage->name(), frame, *output);
    if (!IsStageEnabled(injector_->internal()->config(), stage->name())) {
      FinishTaskTrace(frame, *output, true, 0.0, &trace);
      trace.summary = "skipped:disabled";
      frame.mutable_task_trace_debug()->emplace_back(std::move(trace));
    } else {
      const auto begin = std::chrono::steady_clock::now();
      const bool success = stage->Execute(&frame, output);
      const auto end = std::chrono::steady_clock::now();
      const double duration_ms =
          std::chrono::duration<double, std::milli>(end - begin).count();
      FinishTaskTrace(frame, *output, success, duration_ms, &trace);
      frame.mutable_task_trace_debug()->emplace_back(std::move(trace));
      if (!success) {
        return false;
      }
    }
    if (stage_index == 0 && !UpdateControlPermission(&frame)) {
      return false;
    }
  }

  UpdateSafetyCoDriverActionSnapshot(&frame, *output);
  if (!ApplyOutputGuards(frame, output)) {
    return false;
  }
  UpdateGuardianState(frame, output);
  UpdateSafetyCoDriverFinalOutput(*output, &frame);
  diagnosis_.Proc(frame, *output);
  last_frame_ = frame;
  has_last_frame_ = true;
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
