/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/dynamics/dynamics_monitor_task.h"

#include "common/logger.h"
#include "common/risk/risk_evidence_builder.h"

namespace deepway {
namespace safety_guardian {
namespace {

const char* Yn(bool value) { return value ? "Y" : "N"; }

void LogDynamics(const char* name, const DynamicsMonitorCheckResult& held,
                 bool include_warning = false) {
  const bool noteworthy =
      held.triggered || (include_warning && held.warning_active);
  if (include_warning) {
    if (noteworthy) {
      AINFO << name << ": active=" << Yn(held.triggered)
            << " warning=" << Yn(held.warning_active) << " " << held.info;
    } else {
      ADEBUG << name << ": active=" << Yn(held.triggered)
             << " warning=" << Yn(held.warning_active) << " " << held.info;
    }
    return;
  }
  if (noteworthy) {
    AINFO << name << ": active=" << Yn(held.triggered) << " " << held.info;
  } else {
    ADEBUG << name << ": active=" << Yn(held.triggered) << " " << held.info;
  }
}

}  // namespace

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
  insufficient_braking_check_.Reset();
  slippery_hold_.Reset();
  rollover_hold_.Reset();
  drifting_hold_.Reset();
  insufficient_braking_hold_.Reset();
}

DynamicsMonitorCheckResult DynamicsMonitorTask::HoldIssue(
    TriggeredIssueHold<DynamicsMonitorCheckResult>* hold,
    const DynamicsMonitorCheckResult& raw, double timestamp_sec) {
  if (hold == nullptr || injector_ == nullptr) {
    return raw;
  }
  return hold->Apply(raw, timestamp_sec,
                     injector_->internal()->config().risk.min_alarm_hold_sec);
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
  RiskType type = RiskType::UNKNOWN;
  if (result.code == "SLIPPERY_ROAD") {
    type = RiskType::EGO_SLIPPERY_ROAD;
  } else if (result.code == "VEHICLE_ROLLOVER") {
    type = RiskType::EGO_ROLLOVER;
  } else if (result.code == "VEHICLE_DRIFTING") {
    type = RiskType::EGO_DRIFTING;
  } else if (result.code == "INSUFFICIENT_BRAKING_CAPACITY") {
    type = RiskType::EGO_INSUFFICIENT_BRAKING;
  }
  if (type != RiskType::UNKNOWN) {
    frame->mutable_safety_codriver_model()->risk_ledger.AddEvidence(
        BuildEgoDynamicsEvidence(type, result.reason, result.metric_name,
                                 result.metric, result.metric_unit,
                                 result.duration_sec));
  }
}

bool DynamicsMonitorTask::Execute(Frame* frame, GuardianOutput* output) {
  (void)output;
  if (frame == nullptr || injector_ == nullptr) {
    return false;
  }
  const auto& config = injector_->internal()->config().dynamics_monitor;
  auto* alarm =
      &frame->mutable_safety_codriver_model()->alarms.ego_rollover_warn;
  alarm->active = false;
  if (!config.enabled) {
    slippery_hold_.Reset();
    rollover_hold_.Reset();
    drifting_hold_.Reset();
    insufficient_braking_hold_.Reset();
    return true;
  }

  const auto& ego_model = frame->ego_model();
  const double timestamp_sec = frame->timestamp_sec();
  DynamicsMonitorCheckResult slippery;
  if (ego_model.HasChassis()) {
    slippery = slippery_road_check_.Check(ego_model.Chassis(), config);
  } else {
    slippery.info = "skip=no_chassis";
  }
  const auto held_slippery =
      HoldIssue(&slippery_hold_, slippery, timestamp_sec);
  LogDynamics("slippery road", held_slippery);
  RecordIssue(held_slippery, frame);

  DynamicsMonitorCheckResult rollover;
  if (ego_model.HasState()) {
    rollover = rollover_check_.Check(timestamp_sec, ego_model.State(), config);
  } else {
    rollover.info = "skip=no_ego";
  }
  const auto held_rollover =
      HoldIssue(&rollover_hold_, rollover, timestamp_sec);
  alarm->active = rollover.warning_active;
  LogDynamics("vehicle rollover", held_rollover, true);
  RecordIssue(held_rollover, frame);

  DynamicsMonitorCheckResult drifting;
  if (ego_model.HasState() && ego_model.HasChassis()) {
    drifting = drifting_check_.Check(timestamp_sec, ego_model.State(),
                                     ego_model.Chassis(), config);
  } else {
    drifting.info = "skip=no_ego_or_chassis";
  }
  const auto held_drifting =
      HoldIssue(&drifting_hold_, drifting, timestamp_sec);
  LogDynamics("vehicle drifting", held_drifting);
  RecordIssue(held_drifting, frame);

  const auto& control = frame->input_snapshot().control_snapshot;
  const ChassisState chassis_state =
      ego_model.HasChassis() ? ego_model.Chassis() : ChassisState{};
  const auto held_braking = HoldIssue(
      &insufficient_braking_hold_,
      insufficient_braking_check_.Check(chassis_state, control.vehicle_mass_kg,
                                        control.has_message, config),
      timestamp_sec);
  LogDynamics("insufficient braking", held_braking);
  RecordIssue(held_braking, frame);
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
