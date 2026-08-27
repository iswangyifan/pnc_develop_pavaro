/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/planning/planning_monitor_task.h"

namespace deepway {
namespace safety_guardian {

PlanningMonitorTask::PlanningMonitorTask(
  const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "PlanningBehaviorDiagnosticsTask";
}

bool PlanningMonitorTask::Init() { return true; }

void PlanningMonitorTask::Reset() {
  sway_check_.Reset();
  crosslane_check_.Reset();
  road_departure_check_.Reset();
}

void PlanningMonitorTask::RecordIssue(
    const PlanningMonitorCheckResult& result, Frame* frame) const {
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
  frame->mutable_primary_driver_model()->issues.emplace_back(
      std::move(issue));
}

bool PlanningMonitorTask::Execute(Frame* frame, GuardianOutput* output) {
  (void)output;
  if (frame == nullptr || injector_ == nullptr) {
    return false;
  }
  const auto& config = injector_->internal()->config().planning_monitor;
  auto* alarm = &frame->mutable_safety_codriver_model()
                     ->alarms.road_departure_warning;
  alarm->active = false;
  if (!config.enabled) {
    return true;
  }

  const auto& world_model = frame->world_model();
  const auto& ego_model = frame->ego_model();
  if (ego_model.HasChassis()) {
    RecordIssue(sway_check_.Check(frame->timestamp_sec(),
                                  ego_model.Chassis(), config),
                frame);
  }
  RecordIssue(crosslane_check_.Check(frame->timestamp_sec(), world_model,
                                     config),
              frame);
  const auto road_departure = road_departure_check_.Check(*frame, config);
  alarm->active = road_departure.triggered;
  RecordIssue(road_departure, frame);
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
