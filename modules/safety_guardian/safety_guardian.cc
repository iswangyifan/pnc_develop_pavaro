/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "safety_guardian.h"
#include "common/ego/planning_path_collision.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <sstream>

#include "common/config/safety_guardian_config_loader.h"
#include "common/input/hnp_status.h"
#include "common/logger.h"
#include "tasks/task_factory.h"

namespace deepway {
namespace safety_guardian {
namespace {

// Small inter-topic timestamp skew is allowed. The cycle clock must advance
// independently of planning; geometry has a separate localization time base.
bool IsFresh(const TopicState& topic, double now_sec,
             double topic_timeout_sec) {
  return topic.received &&
         now_sec - topic.last_receive_time_sec <= topic_timeout_sec;
}

void AddPermissionBlocker(
    const std::string& code, const std::string& reason,
    std::vector<ControlPermissionBlocker>* blockers) {
  blockers->push_back(ControlPermissionBlocker{code, reason});
}

void SuppressHardSteeringForSafetySteering(Frame* frame) {
  if (frame == nullptr) {
    return;
  }
  auto* model = frame->mutable_safety_codriver_model();
  model->alarms.ego_hard_steering_warn.active = false;
  auto* evidences = model->risk_ledger.mutable_evidences();
  evidences->erase(std::remove_if(evidences->begin(), evidences->end(),
                                  [](const RiskEvidence& evidence) {
                                    return evidence.type ==
                                           RiskType::EGO_HARD_STEERING;
                                  }),
                   evidences->end());
  auto* issues = &frame->mutable_primary_driver_model()->issues;
  issues->erase(std::remove_if(issues->begin(), issues->end(),
                               [](const ModelIssue& issue) {
                                 return issue.code == "VEHICLE_HARD_STEERING";
                               }),
                issues->end());
}

void AddPermissionHealthIssue(const ControlPermissionBlocker& blocker,
                              const std::string& target,
                              InputHealth* health) {
  health->issues.emplace_back(ModelIssue{blocker.code, blocker.reason, target,
                                         "ready", 0.0, "bool", 0.0});
}

double SelectFrameTimestampSec(const InputSnapshot& input_snapshot,
                               double fallback_timestamp_sec) {
  if (std::isfinite(input_snapshot.cycle_timestamp_sec) &&
      input_snapshot.cycle_timestamp_sec > 0.0) {
    return input_snapshot.cycle_timestamp_sec;
  }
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
  double newest = 0.0;
  for (const double timestamp_sec : candidates) {
    if (std::isfinite(timestamp_sec) && timestamp_sec > 0.0) {
      newest = std::max(newest, timestamp_sec);
    }
  }
  return newest > 0.0 ? newest : fallback_timestamp_sec;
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

}  // namespace

bool SafetyGuardian::Init(const std::string& config_file_path) {
  injector_ = std::make_shared<DependencyInjector>();
  injector_->internal()->Init();

  SafetyGuardianConfig config;
  std::string config_error;
  if (!LoadSafetyGuardianConfig(config_file_path, &config, &config_error)) {
    AERROR << "LoadSafetyGuardianConfig failed: " << config_error;
    return false;
  }
  injector_->internal()->set_config(config);
  deepway::control::StanleyControllerConf stanley_conf;
  std::string stanley_error;
  if (!LoadStanleyControllerConf(config_file_path,
                                 config.lateral_escape.stanley_controller_conf_file,
                                 &stanley_conf, &stanley_error)) {
    AERROR << stanley_error;
    return false;
  }
  injector_->internal()->set_stanley_controller_conf(stanley_conf);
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

  const bool localization_fresh =
      IsFresh(input.localization, now_sec, timeout_sec);
  const bool chassis_fresh = IsFresh(input.chassis, now_sec, timeout_sec);
  const bool planning_fresh = IsFresh(input.planning, now_sec, timeout_sec);
  const bool control_fresh = IsFresh(input.control, now_sec, timeout_sec);
  const bool lane_fresh =
      (IsFresh(input.em_lanes, now_sec, timeout_sec) &&
       (input.em_lane_snapshot.lane_mark_size() > 0 ||
        input.em_lane_snapshot.lane_info_size() > 0 ||
        input.em_lane_snapshot.left_road_boudary_size() > 1 ||
        input.em_lane_snapshot.right_road_boudary_size() > 1)) ||
      (IsFresh(input.reference_lines, now_sec, timeout_sec) &&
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
  if (frame->world_model().HasUnalignedObstacleGeometry()) {
    AddPermissionBlocker("OBSTACLE_ALIGNMENT_UNAVAILABLE",
                         "unaligned obstacle geometry prevents lateral release",
                         &health->lateral_blockers);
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
  if (configured == ControlPermissionLevel::MONITOR_ONLY ||
      frame.safety_codriver_model().hnp_output_suppressed) {
    // Output caps: keep OBSERVE on the wire even if internal risks fired.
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
  if (UpdateTightCurveBrakeOnly(frame, injector_->internal().get())) {
    // Withdraw the safety steering override; normal PNC continues steering
    // through the curve. Do not command the wheels back to zero.
    output->emergency_steering_required = false;
    output->steering_isvalid = false;
    output->reason += "; tight planning curve: safety steering inhibited";
  }
  const bool requested_brake = output->emergency_brake_required ||
                               output->decelerate_isvalid;
  const bool requested_steer = output->emergency_steering_required ||
                               output->steering_isvalid;
  const auto& permission = frame.safety_codriver_model().control_permission;
  const auto configured_level = permission.configured_level;
  const bool monitor_only =
      configured_level == ControlPermissionLevel::MONITOR_ONLY;
  const bool hnp_blocked =
      frame.safety_codriver_model().hnp_output_suppressed;
  const bool force_suppress_control =
      frame.safety_codriver_model().force_suppress_control;
  const bool permission_blocks_brake =
      monitor_only || !AllowsLongitudinalBrake(configured_level);
  const bool permission_blocks_steer =
      monitor_only || !AllowsLateralControl(configured_level);

  if (hnp_blocked || force_suppress_control || permission_blocks_brake) {
    output->emergency_brake_required = false;
    output->decelerate_isvalid = false;
    output->decelerate = 0.0;
  }
  if (hnp_blocked || force_suppress_control || permission_blocks_steer) {
    output->emergency_steering_required = false;
    output->steering_isvalid = false;
    output->steering = 0.0;
    output->steering_rate = 0.0;
  }

  const bool permission_brake_blocked =
      permission_blocks_brake && requested_brake;
  const bool permission_steer_blocked =
      permission_blocks_steer && requested_steer;
  if (hnp_blocked || force_suppress_control || monitor_only ||
      permission_brake_blocked || permission_steer_blocked) {
    if (!output->reason.empty()) {
      output->reason += " | ";
    }
    if (hnp_blocked) {
      output->reason += "hnp_not_ready";
    } else if (force_suppress_control) {
      output->reason += "hnp_gate_alert_only";
    }
    if (monitor_only) {
      if (hnp_blocked || force_suppress_control) {
        output->reason += " | ";
      }
      output->reason += "control_permission_monitor_only configured_level=";
      output->reason += ControlPermissionLevelName(configured_level);
    } else if (permission_brake_blocked || permission_steer_blocked) {
      if (hnp_blocked || force_suppress_control) {
        output->reason += " | ";
      }
      output->reason += "control_permission_blocked:";
      if (permission_brake_blocked) {
        output->reason += " longitudinal";
      }
      if (permission_steer_blocked) {
        output->reason += " lateral";
      }
      output->reason += " configured_level=";
      output->reason += ControlPermissionLevelName(configured_level);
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

  const bool have_config =
      injector_ != nullptr && injector_->internal() != nullptr;
  const bool require_hnp =
      have_config && injector_->internal()->config().require_hnp_ready_to_run;
  const bool hnp_not_ready =
      require_hnp && !IsHnpStatusReady(input_snapshot);
  // require=false + permission=false → suppress control only (alarms keep
  // publishing). No extra HNP-ready check: inactive HNP already drops control.
  const bool force_suppress_control =
      have_config && !require_hnp &&
      !injector_->internal()->config().hnp_not_ready_control_permission;

  Frame frame;
  const auto process_begin = std::chrono::steady_clock::now();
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
        last_frame_ = frame;
        has_last_frame_ = true;
        return false;
      }
    }
    if (stage_index == 0 && !UpdateControlPermission(&frame)) {
      last_frame_ = frame;
      has_last_frame_ = true;
      return false;
    }
  }

  if (hnp_not_ready) {
    frame.mutable_safety_codriver_model()->hnp_output_suppressed = true;
    AINFO << "HNP status not ready, suppress alarms and control";
  }
  if (force_suppress_control) {
    frame.mutable_safety_codriver_model()->force_suppress_control = true;
  }
  UpdateSafetyCoDriverActionSnapshot(&frame, *output);
  if (!ApplyOutputGuards(frame, output)) {
    last_frame_ = frame;
    has_last_frame_ = true;
    return false;
  }
  {
    // Release slew starts from what was actually sent, after output guards.
    auto& published = injector_->internal()->published_brake;
    published.valid = output->decelerate_isvalid;
    published.decel_mps2 =
        output->decelerate_isvalid ? std::max(0.0, -output->decelerate) : 0.0;
    published.time_sec = frame.timestamp_sec();
  }
  if (hnp_not_ready || force_suppress_control) {
    injector_->internal()->forward_stop_hold = SafetyInternal::ForwardStopHold{};
  } else {
    RecordForwardBrakeForStopHold(frame, *output, injector_->internal().get());
  }
  UpdateGuardianState(frame, output);
  UpdateSafetyCoDriverFinalOutput(*output, &frame);
  // Chassis steer rate during an override is the command being followed.
  // Clear this cycle and latch HardSteeringSuppressed for
  // planning.safety_steering_suppress_hold_sec, refreshed while steering is
  // valid (post-release hold). hold_sec<=0 disables the cross-frame latch.
  if (output->steering_isvalid && injector_ != nullptr &&
      injector_->internal() != nullptr) {
    SuppressHardSteeringForSafetySteering(&frame);
    const double hold_sec = injector_->internal()
                                ->config()
                                .planning_trajectory_sanity
                                .safety_steering_suppress_hold_sec;
    if (hold_sec > 0.0) {
      injector_->internal()->safety_steering_suppress_until_sec =
          frame.timestamp_sec() + hold_sec;
    } else {
      injector_->internal()->safety_steering_suppress_until_sec = -1.0;
    }
  }
  diagnosis_.Proc(frame, *output);
  const double process_time_ms =
      std::chrono::duration<double, std::milli>(
          std::chrono::steady_clock::now() - process_begin)
          .count();
  frame.set_process_time_ms(process_time_ms);
  last_frame_ = frame;
  has_last_frame_ = true;
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
