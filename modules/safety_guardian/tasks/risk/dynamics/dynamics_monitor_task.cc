/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/dynamics/dynamics_monitor_task.h"

namespace deepway {
namespace safety_guardian {

DynamicsMonitorTask::DynamicsMonitorTask(
  const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "EgoModelDiagnosticsTask";
}

bool DynamicsMonitorTask::Init() { return true; }

void DynamicsMonitorTask::Reset() {
  slippery_road_check_.Reset();
  rollover_check_.Reset();
  drifting_check_.Reset();
}

void DynamicsMonitorTask::RecordIssue(
    const DynamicsMonitorCheckResult& result, Frame* frame) const {
  if (frame == nullptr || !result.triggered) {
    return;
  }
  ModelIssue issue;
  issue.code = result.code;
  issue.reason = result.reason;
  issue.target_id = result.target_id;
  issue.metric_name = result.metric_name;
  issue.metric_value = result.metric;
  issue.metric_unit = result.metric_unit;
  issue.duration_sec = result.duration_sec;
  frame->mutable_ego_model()->issues.emplace_back(std::move(issue));
}

bool DynamicsMonitorTask::Execute(Frame* frame, GuardianOutput* output) {
  (void)output;
  if (frame == nullptr || injector_ == nullptr) {
    return false;
  }
  const auto& config = injector_->internal()->config().dynamics_monitor;
  auto* alarm =
      &frame->mutable_safety_codriver_model()->alarms.rollover_warning;
  alarm->active = false;
  if (!config.enabled) {
    return true;
  }

  const auto& ego_model = frame->ego_model();
  if (ego_model.HasChassis()) {
    RecordIssue(slippery_road_check_.Check(ego_model.Chassis(), config),
                frame);
  }
  if (ego_model.HasState()) {
    const auto rollover = rollover_check_.Check(
        frame->timestamp_sec(), ego_model.State(), config);
    alarm->active = rollover.warning_active;
    RecordIssue(rollover, frame);
  }
  if (ego_model.HasState() && ego_model.HasChassis()) {
    RecordIssue(drifting_check_.Check(frame->timestamp_sec(),
                                      ego_model.State(),
                                      ego_model.Chassis(), config),
                frame);
  }
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
