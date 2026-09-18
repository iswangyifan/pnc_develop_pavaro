/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/planning/planning_monitor_task.h"

#include "common/risk/risk_evidence_builder.h"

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
  sway_hold_.Reset();
  crosslane_hold_.Reset();
  road_departure_hold_.Reset();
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
  RiskType type = RiskType::UNKNOWN;
  if (result.code == "PLANNER_SWAY") {
    type = RiskType::EGO_SWAY;
  } else if (result.code == "PLANNER_CROSSLANE") {
    type = RiskType::EGO_CROSSLANE;
  } else if (result.code == "PLANNER_ROAD_DEPARTURE") {
    type = RiskType::EGO_ROAD_DEPARTURE;
  }
  if (type != RiskType::UNKNOWN) {
    frame->mutable_safety_codriver_model()->risk_ledger.AddEvidence(
        BuildEgoPlanningEvidence(type, result.reason, result.side,
                                 result.metric_name, result.metric,
                                 result.metric_unit, result.duration_sec));
  }
}

PlanningMonitorCheckResult PlanningMonitorTask::HoldIssue(
    TriggeredIssueHold<PlanningMonitorCheckResult>* hold,
    const PlanningMonitorCheckResult& raw, double timestamp_sec) {
  if (hold == nullptr || injector_ == nullptr) {
    return raw;
  }
  return hold->Apply(raw, timestamp_sec,
                     injector_->internal()->config().risk.min_alarm_hold_sec);
}

bool PlanningMonitorTask::Execute(Frame* frame, GuardianOutput* output) {
  (void)output;
  if (frame == nullptr || injector_ == nullptr) {
    return false;
  }
  const auto& config = injector_->internal()->config().planning_monitor;
  auto* alarms = &frame->mutable_safety_codriver_model()->alarms;
  auto* alarm = &alarms->road_departure_warn;
  alarm->active = false;
  if (!config.enabled) {
    sway_hold_.Reset();
    crosslane_hold_.Reset();
    road_departure_hold_.Reset();
    return true;
  }

  const auto& world_model = frame->world_model();
  const auto& ego_model = frame->ego_model();
  const double timestamp_sec = frame->timestamp_sec();
  if (ego_model.HasChassis()) {
    RecordIssue(HoldIssue(&sway_hold_,
                          sway_check_.Check(timestamp_sec, ego_model.Chassis(),
                                            config),
                          timestamp_sec),
                frame);
  }
  RecordIssue(HoldIssue(&crosslane_hold_,
                        crosslane_check_.Check(timestamp_sec, world_model,
                                               config),
                        timestamp_sec),
              frame);
  const auto road_departure = road_departure_check_.Check(*frame, config);
  alarm->active = road_departure.triggered;
  if (alarm->active) {
    if (road_departure.side == "left") {
      alarms->left_warn.active = true;
    } else if (road_departure.side == "right") {
      alarms->right_warn.active = true;
    }
  }
  RecordIssue(HoldIssue(&road_departure_hold_, road_departure, timestamp_sec),
              frame);
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
