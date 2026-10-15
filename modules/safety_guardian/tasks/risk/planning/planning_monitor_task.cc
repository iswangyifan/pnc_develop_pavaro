/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/planning/planning_monitor_task.h"

#include <algorithm>
#include <cmath>

#include "common/ego/ego_model.h"
#include "common/logger.h"
#include "common/risk/risk_evidence_builder.h"
#include "common/scene/scene_context.h"

namespace deepway {
namespace safety_guardian {
namespace {

// Chassis VehicleBodyInfo.IptsFuncModeReq::TRAJ_FOLLOW.
constexpr uint32_t kIptsTrajectoryFollowModeReq = 2;

bool ShouldSkipCrosslaneInFollow(const EgoModel& ego,
                                 const PlanningMonitorConfig& config) {
  if (!config.skip_crosslane_in_follow_mode || !ego.has_chassis) {
    return false;
  }
  const auto& chassis = ego.chassis;
  if (!chassis.has_ipts_function_mode_req) {
    return false;
  }
  return chassis.ipts_function_mode_req == kIptsTrajectoryFollowModeReq;
}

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
  hard_steering_check_.Reset();
  road_departure_check_.Reset();
  sway_hold_.Reset();
  sway_brake_hold_.Reset();
  crosslane_hold_.Reset();
  hard_steering_hold_.Reset();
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
  int oscillation_count = 0;
  RiskSeverity severity = RiskSeverity::WARNING;
  if (result.code == "PLANNER_SWAY") {
    type = RiskType::EGO_SWAY;
    oscillation_count = static_cast<int>(std::lround(result.metric));
    if (result.brake_triggered &&
        injector_->internal()->config().planning_monitor.sway_upgrade_enabled) {
      severity = RiskSeverity::IMMINENT;
    }
  } else if (result.code == "PLANNER_CROSSLANE") {
    type = RiskType::EGO_CROSSLANE;
  } else if (result.code == "VEHICLE_HARD_STEERING") {
    type = RiskType::EGO_HARD_STEERING;
  } else if (result.code == "PLANNER_ROAD_DEPARTURE") {
    type = RiskType::EGO_ROAD_DEPARTURE;
    // Use predicted TTC from freespace_prediction to set severity.
    // The prediction detects future road-boundary departure via yaw-rate
    // trajectory projection before the vehicle physically reaches the edge.
    const auto& config = injector_->internal()->config();
    const auto& elka = config.elka;
    if (config.planning_monitor.road_departure_upgrade_enabled &&
        std::isfinite(result.predicted_ttc_sec) &&
        result.predicted_ttc_sec < 100.0) {
      if (result.predicted_ttc_sec < elka.prediction_critical_ttc_sec) {
        severity = RiskSeverity::CRITICAL;
      } else if (result.predicted_ttc_sec < elka.prediction_imminent_ttc_sec) {
        severity = RiskSeverity::IMMINENT;
      }
    }
  }
  if (type != RiskType::UNKNOWN) {
    frame->mutable_safety_codriver_model()->risk_ledger.AddEvidence(
        BuildEgoPlanningEvidence(type, result.reason, result.side,
                                 result.metric_name, result.metric,
                                 result.metric_unit, result.duration_sec,
                                 oscillation_count, severity));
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
  alarms->ego_sway_warn.active = false;
  alarms->ego_sway_brake.active = false;
  alarms->ego_crosslane_warn.active = false;
  alarms->ego_hard_steering_warn.active = false;
  if (!config.enabled) {
    sway_hold_.Reset();
    sway_brake_hold_.Reset();
    crosslane_hold_.Reset();
    hard_steering_hold_.Reset();
    road_departure_hold_.Reset();
    return true;
  }

  const auto& world_model = frame->world_model();
  const auto& ego_model = frame->ego_model();
  const double timestamp_sec = frame->timestamp_sec();
  const double ego_speed_mps = ego_model.SpeedMpsOr(0.0);
  const bool ego_speed_ok = std::isfinite(ego_speed_mps) &&
                            ego_speed_mps > config.min_ego_speed_mps;
  const bool sway_speed_ok = std::isfinite(ego_speed_mps) &&
                             ego_speed_mps > config.sway_min_ego_speed_mps;
  // Soft ay veto inside PlannerSwayCheck (strong opposite ay only).
  const auto& chassis = ego_model.chassis;
  if (chassis.steer_angle_valid && sway_speed_ok) {
    const EgoState* ego_state =
        ego_model.HasState() ? &ego_model.State() : nullptr;
    const auto sway =
        sway_check_.Check(timestamp_sec, chassis, config, ego_state);
    if (!config.sway_upgrade_enabled) {
      sway_brake_hold_.Reset();
    }
    alarms->ego_sway_warn.active = sway.triggered;
    alarms->ego_sway_brake.active = sway.brake_triggered;
    if (sway.brake_triggered) {
      AWARN << "PlanningMonitorPlannerSwayBrake " << sway.reason;
    } else if (sway.triggered) {
      AWARN << "PlanningMonitorPlannerSway " << sway.reason;
    }
    PlanningMonitorCheckResult warn_raw = sway;
    PlanningMonitorCheckResult brake_raw = sway;
    brake_raw.triggered = sway.brake_triggered;
    const auto held_warn = HoldIssue(&sway_hold_, warn_raw, timestamp_sec);
    const auto held_brake =
        HoldIssue(&sway_brake_hold_, brake_raw, timestamp_sec);
    if (held_brake.triggered) {
      auto issued = held_brake;
      issued.brake_triggered = true;
      RecordIssue(issued, frame);
    } else {
      RecordIssue(held_warn, frame);
    }
  } else if (chassis.steer_angle_valid) {
    sway_check_.Reset();
  }
  if (ShouldSkipCrosslaneInFollow(ego_model, config)) {
    crosslane_check_.Reset();
    crosslane_hold_.Reset();
    AINFO << "CheckPlanningPlannerCrosslane leader_vehicle_mode is "
             "TRAJECTORY_FOLLOW";
  } else if (!ego_speed_ok) {
    crosslane_check_.Reset();
  } else {
    const auto crosslane = crosslane_check_.Check(
        timestamp_sec, world_model, config, ego_half_width_m);
    alarms->ego_crosslane_warn.active = crosslane.triggered;
    RecordIssue(HoldIssue(&crosslane_hold_, crosslane, timestamp_sec), frame);
  }
  if (ego_model.HasState()) {
    const auto hard_steering = hard_steering_check_.Check(
        timestamp_sec, ego_model.State(), chassis, config);
    if (hard_steering.triggered) {
      AWARN << "PlanningMonitorHardSteering " << hard_steering.reason;
    }
    alarms->ego_hard_steering_warn.active = hard_steering.triggered;
    RecordIssue(HoldIssue(&hard_steering_hold_, hard_steering, timestamp_sec),
                frame);
  }
  PlanningMonitorCheckResult road_departure;
  if (ShouldSuppressRoadDepartureForToll(world_model.scene_context, config)) {
    road_departure_check_.Reset();
    road_departure_hold_.Reset();
  } else if (!ego_speed_ok) {
    road_departure_check_.Reset();
  } else {
    road_departure =
        road_departure_check_.Check(*frame, config, ego_half_width_m);
  }
  alarm->active = road_departure.triggered;
  RecordIssue(HoldIssue(&road_departure_hold_, road_departure, timestamp_sec),
              frame);
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
