/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/planning/planning_monitor_task.h"

#include <algorithm>
#include <cmath>

#include "common/logger.h"
#include "common/risk/risk_evidence_builder.h"
#include "common/scene/scene_context.h"

namespace deepway {
namespace safety_guardian {
namespace {

bool ShouldSuppressRoadDepartureForToll(const SceneContext& scene,
                                        const PlanningMonitorConfig& config) {
  const auto& toll = scene.toll_station;
  if (toll.state == SceneState::ON) {
    return true;
  }
  if (toll.state != SceneState::APPROACH && toll.state != SceneState::EXIT) {
    return false;
  }
  if (!toll.distance_valid || !std::isfinite(toll.distance_m)) {
    return false;
  }
  const double buffer = std::max(0.0, config.road_departure_toll_buffer_m);
  return toll.distance_m <= buffer;
}

}  // namespace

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
  const auto& guardian_config = injector_->internal()->config();
  const auto& config = guardian_config.planning_monitor;
  const double ego_half_width_m = guardian_config.ego_geometry.ego_half_width_m;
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
  // safety_monitor CheckPlanningPlannerSway only needs steer_info + isvalid,
  // not vehicle_speed / HasChassis().
  const auto& chassis = ego_model.chassis;
  if (chassis.steer_angle_valid) {
    const auto sway = sway_check_.Check(timestamp_sec, chassis, config);
    if (sway.triggered) {
      AWARN << "PlanningMonitorPlannerSway " << sway.reason;
    }
    RecordIssue(HoldIssue(&sway_hold_, sway, timestamp_sec), frame);
  }
  RecordIssue(HoldIssue(&crosslane_hold_,
                        crosslane_check_.Check(timestamp_sec, world_model,
                                               config, ego_half_width_m),
                        timestamp_sec),
              frame);
  PlanningMonitorCheckResult road_departure;
  if (ShouldSuppressRoadDepartureForToll(world_model.scene_context, config)) {
    road_departure_check_.Reset();
    road_departure_hold_.Reset();
  } else {
    road_departure =
        road_departure_check_.Check(*frame, config, ego_half_width_m);
  }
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
