/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/dynamics/dynamics_monitor_task.h"

#include <cmath>

#include "common/input/hnp_status.h"
#include "common/logger.h"
#include "common/risk/risk_evidence_builder.h"
#include "tasks/risk/dynamics/dynamics_monitor_util.h"

namespace deepway {
namespace safety_guardian {
namespace {

void LogDynamics(const char* name, const DynamicsMonitorCheckResult& held) {
  if (held.triggered) {
    AINFO << name << ": active=" << Yn(held.triggered) << " " << held.info;
  } else {
    ADEBUG << name << ": active=" << Yn(held.triggered) << " " << held.info;
  }
}

RiskType RiskTypeForDynamicsCode(const std::string& code) {
  if (code == "SLIPPERY_ROAD") {
    return RiskType::EGO_SLIPPERY_ROAD;
  }
  if (code == "VEHICLE_ROLLOVER") {
    return RiskType::EGO_ROLLOVER;
  }
  if (code == "VEHICLE_DRIFTING") {
    return RiskType::EGO_DRIFTING;
  }
  if (code == "INSUFFICIENT_BRAKING_CAPACITY") {
    return RiskType::EGO_INSUFFICIENT_BRAKING;
  }
  return RiskType::UNKNOWN;
}

void ClearDynamicsAlarms(AlarmOutput* alarms) {
  if (alarms == nullptr) {
    return;
  }
  alarms->ego_rollover_warn.active = false;
  alarms->ego_drifting_warn.active = false;
  alarms->ego_inssufficient_braking_warn.active = false;
  alarms->road_slippery_warn.active = false;
}

struct SgDecelCmd {
  bool valid = false;
  double mps2 = 0.0;
};

SgDecelCmd ResolvePublishedSgDecel(
    const std::shared_ptr<DependencyInjector>& injector) {
  SgDecelCmd cmd;
  if (injector == nullptr || injector->internal() == nullptr) {
    return cmd;
  }
  const auto& published = injector->internal()->published_brake;
  cmd.valid = published.valid && published.decel_mps2 > 0.0;
  cmd.mps2 = cmd.valid ? -published.decel_mps2 : 0.0;
  return cmd;
}

void FillChannelDebug(DynamicsChannelDebug* channel, bool enabled,
                      const DynamicsMonitorCheckResult& raw,
                      const DynamicsMonitorCheckResult& held) {
  if (channel == nullptr) {
    return;
  }
  channel->enabled = enabled;
  channel->triggered = raw.triggered;
  channel->held = held.triggered;
  channel->code = held.triggered ? held.code : raw.code;
  channel->metric_name =
      held.triggered ? held.metric_name : raw.metric_name;
  channel->metric = held.triggered ? held.metric : raw.metric;
  channel->metric_unit =
      held.triggered ? held.metric_unit : raw.metric_unit;
  channel->duration_sec =
      held.triggered ? held.duration_sec : raw.duration_sec;
  channel->info = raw.info.empty() ? held.info : raw.info;
}

bool WheelSpeedUsableForDebug(bool flag_valid, double speed_kph) {
  return flag_valid || std::isfinite(speed_kph);
}

void FillChassisDebug(DynamicsChassisDebug* out, const ChassisState& chassis) {
  if (out == nullptr) {
    return;
  }
  out->valid = chassis.valid;
  // Mirror slippery-road usable rule so JSONL valid bits match the check.
  out->front_left_wheel_speed_valid = WheelSpeedUsableForDebug(
      chassis.front_left_wheel_speed_valid, chassis.front_left_wheel_speed_kph);
  out->front_right_wheel_speed_valid = WheelSpeedUsableForDebug(
      chassis.front_right_wheel_speed_valid,
      chassis.front_right_wheel_speed_kph);
  out->rear_left_wheel_speed_valid = WheelSpeedUsableForDebug(
      chassis.rear_left_wheel_speed_valid, chassis.rear_left_wheel_speed_kph);
  out->rear_right_wheel_speed_valid = WheelSpeedUsableForDebug(
      chassis.rear_right_wheel_speed_valid,
      chassis.rear_right_wheel_speed_kph);
  out->front_left_wheel_speed_kph = chassis.front_left_wheel_speed_kph;
  out->front_right_wheel_speed_kph = chassis.front_right_wheel_speed_kph;
  out->rear_left_wheel_speed_kph = chassis.rear_left_wheel_speed_kph;
  out->rear_right_wheel_speed_kph = chassis.rear_right_wheel_speed_kph;
  out->steer_angle_valid = chassis.steer_angle_valid;
  out->steer_angle_rad = chassis.steer_angle_rad;
  out->steer_angle_speed_valid = chassis.steer_angle_speed_valid;
  out->steer_angle_speed_radps = chassis.steer_angle_speed_radps;
  out->wiper_valid = chassis.wiper_valid;
  out->wiper = chassis.wiper;
}

void FillEgoDebug(DynamicsEgoDebug* out, bool has_state, const EgoState& ego) {
  if (out == nullptr) {
    return;
  }
  out->valid = has_state && ego.valid;
  if (!out->valid) {
    return;
  }
  out->speed_mps = ego.speed_mps;
  out->ay_mps2 = ego.lateral_acceleration_mps2;
  out->yaw_rate_radps = ego.yaw_rate;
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

  const RiskType type = RiskTypeForDynamicsCode(result.code);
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
  auto* alarms = &frame->mutable_safety_codriver_model()->alarms;
  ClearDynamicsAlarms(alarms);

  auto* debug = frame->mutable_dynamics_monitor_debug();
  *debug = DynamicsMonitorDebug{};
  debug->enabled = config.enabled;

  if (!config.enabled) {
    slippery_hold_.Reset();
    rollover_hold_.Reset();
    drifting_hold_.Reset();
    insufficient_braking_hold_.Reset();
    return true;
  }

  const auto& ego_model = frame->ego_model();
  const double timestamp_sec = frame->timestamp_sec();
  const auto& control = frame->input_snapshot().control_snapshot;
  const ChassisState chassis_state =
      ego_model.HasChassis() ? ego_model.Chassis() : ChassisState{};
  FillChassisDebug(&debug->chassis, chassis_state);
  if (ego_model.HasState()) {
    FillEgoDebug(&debug->ego, true, ego_model.State());
  } else {
    FillEgoDebug(&debug->ego, false, EgoState{});
  }

  DynamicsMonitorCheckResult slippery;
  if (ego_model.HasChassis()) {
    slippery = slippery_road_check_.Check(timestamp_sec, ego_model.Chassis(),
                                          config, &debug->slippery_extras);
  } else {
    slippery.info = "skip=no_chassis";
  }
  const auto held_slippery =
      HoldIssue(&slippery_hold_, slippery, timestamp_sec);
  alarms->road_slippery_warn.active = slippery.triggered;
  FillChannelDebug(&debug->slippery, config.slippery_road_enabled, slippery,
                   held_slippery);
  LogDynamics("slippery road", held_slippery);
  RecordIssue(held_slippery, frame);

  DynamicsMonitorCheckResult rollover;
  if (ego_model.HasState()) {
    rollover = rollover_check_.Check(
        timestamp_sec, ego_model.State(), control.has_message,
        control.vehicle_mass_kg, chassis_state.ebs_vehicle_mass_kg, config,
        &debug->rollover_extras);
  } else {
    rollover.info = "skip=no_ego";
  }
  const auto held_rollover =
      HoldIssue(&rollover_hold_, rollover, timestamp_sec);
  alarms->ego_rollover_warn.active = rollover.triggered;
  FillChannelDebug(&debug->rollover, config.vehicle_rollover_enabled, rollover,
                   held_rollover);
  LogDynamics("vehicle rollover", held_rollover);
  RecordIssue(held_rollover, frame);

  DynamicsMonitorCheckResult drifting;
  if (ego_model.HasState() && ego_model.HasChassis()) {
    drifting = drifting_check_.Check(timestamp_sec, ego_model.State(),
                                     ego_model.Chassis(), config,
                                     &debug->drifting_extras);
  } else {
    drifting.info = "skip=no_ego_or_chassis";
  }
  const auto held_drifting =
      HoldIssue(&drifting_hold_, drifting, timestamp_sec);
  alarms->ego_drifting_warn.active = drifting.triggered;
  FillChannelDebug(&debug->drifting, config.vehicle_drifting_enabled, drifting,
                   held_drifting);
  LogDynamics("vehicle drifting", held_drifting);
  RecordIssue(held_drifting, frame);

  const SgDecelCmd sg_decel = ResolvePublishedSgDecel(injector_);
  const bool ego_ax_valid =
      ego_model.HasState() &&
      std::isfinite(ego_model.State().acceleration_mps2);
  const double ego_ax_mps2 =
      ego_ax_valid ? ego_model.State().acceleration_mps2 : 0.0;
  DynamicsMonitorCheckResult braking;
  if (!IsHnpControl(frame->input_snapshot())) {
    // Premises: evaluate only in HNP_CONTROL.
    insufficient_braking_check_.Reset();
    insufficient_braking_hold_.Reset();
    braking.info = "skip=non_hnp_control";
  } else {
    braking = insufficient_braking_check_.Check(
        chassis_state, ego_ax_valid, ego_ax_mps2, control.vehicle_mass_kg,
        control.has_message, control.decelerate_isvalid, control.decelerate,
        sg_decel.valid, sg_decel.mps2, config);
  }
  const auto held_braking =
      HoldIssue(&insufficient_braking_hold_, braking, timestamp_sec);
  alarms->ego_inssufficient_braking_warn.active = braking.triggered;
  FillChannelDebug(&debug->braking, config.insufficient_braking_enabled,
                   braking, held_braking);
  LogDynamics("insufficient braking", held_braking);
  RecordIssue(held_braking, frame);
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
