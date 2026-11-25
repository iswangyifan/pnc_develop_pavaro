/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/stages/risk_assessment_task.h"

#include <algorithm>
#include <cmath>
#include <sstream>
#include <string>

#include "common/input/hnp_status.h"
#include "common/logger.h"
#include "common/risk/risk_evidence.h"
#include "common/risk/risk_identity.h"
#include "tasks/risk/collision/classified_alarm_utils.h"
#include "tasks/risk/collision/collision_risk_task.h"
#include "tasks/risk/dynamics/dynamics_monitor_task.h"
#include "tasks/risk/planning/planning_risk_task.h"
#include "tasks/risk/platoon/platoon_safety_task.h"
#include "tasks/stages/stage_info_log.h"

namespace deepway {
namespace safety_guardian {
namespace {

bool IsTrackingCountLimitedType(WorldModelObstacle::ObstacleType type) {
  using Type = WorldModelObstacle::ObstacleType;
  return type == Type::VEHICLE || type == Type::PEDESTRIAN ||
         type == Type::BICYCLE;
}

// Apply after observer confirmation so it cannot bypass target maturity.
void CapShortTrackedObstacleEvidence(const WorldModel& world,
                                    std::size_t min_tracking_times,
                                    bool defer_lead_message_source,
                                    RiskEvidence* evidence) {
  if (!IsObstacleRiskType(evidence->type) ||
      evidence->type == RiskType::OCC_BODY_COLLISION ||
      evidence->type == RiskType::PLATOON_LEAD_FCW ||
      evidence->severity < RiskSeverity::IMMINENT) {
    return;
  }
  uint32_t id = 0;
  uint32_t type = 0;
  if (const auto* collision =
          std::get_if<ObstacleCollisionDetails>(&evidence->details)) {
    id = collision->obstacle_id;
    type = collision->obstacle_type;
  } else if (const auto* near =
                 std::get_if<ObstacleNearDetails>(&evidence->details)) {
    id = near->obstacle_id;
    type = near->obstacle_type;
  } else {
    return;
  }

  const WorldModelObstacle* target = nullptr;
  for (const auto& obstacle : world.QueryProcessedPredictionObstacles()) {
    if (obstacle.id == id) {
      target = &obstacle;
      break;
    }
  }
  if (target == nullptr) {
    for (const auto& obstacle : world.QueryPredictionObstacles()) {
      if (obstacle.id == id) {
        target = &obstacle;
        break;
      }
    }
  }
  if (target != nullptr) {
    // Guardrails remain exempt even when a coarse traffic type is supplied.
    // Lead message_source exemption only while deferred to platoon (HNP_CONTROL).
    if (target->is_platoon_lead ||
        (defer_lead_message_source && target->message_source != 0) ||
        target->source == TargetSource::OCC || target->fusion_state == 8 ||
        target->fusion_state == 10 ||
        target->type == WorldModelObstacle::ObstacleType::BARRIER ||
        target->sub_type == WorldModelObstacle::ObstacleSubType::ST_BARRIER ||
        (!classified_alarm::IsVehicle(*target) &&
         !classified_alarm::IsVru(*target))) {
      return;
    }
    if (target->tracking_times > min_tracking_times) {
      return;
    }
  } else if (!IsTrackingCountLimitedType(
                 static_cast<WorldModelObstacle::ObstacleType>(type))) {
    return;
  }

  // Missing current targets in the observer hold have no verified track count.
  evidence->severity = RiskSeverity::WARNING;
  evidence->upgraded_by_observer_emergency = false;
  evidence->suggested_action = SuggestedAction{};
  classified_alarm::StampEvidenceSeverityCap(
      evidence, true, classified_alarm::kCapReasonTrackingTimes);
  AINFO << "obstacle_tracking_times_gate: id=" << id
        << " tracking_times=" << (target != nullptr ? target->tracking_times : 0)
        << " threshold=" << min_tracking_times << " severity=WARNING";
}

std::string ObserverEmUpgradeHits(const RiskLedger& ledger) {
  std::ostringstream hits;
  std::size_t n = 0;
  for (const auto& evidence : ledger.evidences()) {
    if (!evidence.upgraded_by_observer_emergency) {
      continue;
    }
    if (n++ > 0) {
      hits << ",";
    }
    hits << RiskTypeIdToken(evidence.type);
  }
  return n == 0 ? std::string("-") : hits.str();
}

// Ego hazard (双闪) and lead PredictionLeadVehicle
// veh_body_info.leader_veh_safe_stop_req (按键确认) are independent confirm sources.
bool EgoEmergencyLightOn(const InputSnapshot& input) {
  return input.chassis_snapshot.has_vehicle_body_info() &&
         input.chassis_snapshot.vehicle_body_info().emergency_light_signal();
}

bool LeadSafeStopReqOn(const InputSnapshot& input) {
  if (!input.lead_vehicles.received) {
    return false;
  }
  for (const auto& lead : input.lead_vehicles_snapshot.lead_vehicles()) {
    if (lead.has_vehicle_body_info() &&
        lead.vehicle_body_info().leader_veh_safe_stop_req()) {
      return true;
    }
  }
  return false;
}


}  // namespace

RiskAssessmentTask::RiskAssessmentTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "RiskAssessmentTask";
  pipeline_.AddStep(std::make_shared<PlanningRiskTask>(injector));
  pipeline_.AddStep(std::make_shared<DynamicsMonitorTask>(injector));
  pipeline_.AddStep(std::make_shared<CollisionRiskTask>(injector));
  pipeline_.AddStep(std::make_shared<PlatoonSafetyTask>(injector));
}

bool RiskAssessmentTask::Init() { return pipeline_.Init(); }

void RiskAssessmentTask::Reset() {
  pipeline_.Reset();
  alarm_hold_.Reset();
  observer_emergency_confirm_.Reset();
}

bool RiskAssessmentTask::Execute(Frame* frame, GuardianOutput* output) {
  if (!pipeline_.Run(name_, frame, output)) {
    return false;
  }
  if (frame != nullptr && injector_ != nullptr) {
    auto* ledger =
        &frame->mutable_safety_codriver_model()->risk_ledger;
    const auto& config = injector_->internal()->config();
    const bool enabled =
        config.platoon_safety.observer_emergency_confirm_enabled;
    const bool hazard_on =
        EgoEmergencyLightOn(frame->input_snapshot());
    const bool lead_safe_stop_on =
        LeadSafeStopReqOn(frame->input_snapshot());
    const std::size_t hold_before = observer_emergency_confirm_.hold().size();
    const std::size_t frames_before =
        observer_emergency_confirm_.frames_remaining();
    const bool trailer_jointed =
        frame->ego_model().HasChassis() &&
        frame->ego_model().Chassis().trailer_jointed;
    const auto confirm_result = observer_emergency_confirm_.Apply(
        enabled, hazard_on, lead_safe_stop_on, frame->timestamp_sec(), ledger,
        frame->world_model(), config.ego_geometry, trailer_jointed,
        config.platoon_safety.observer_emergency_warning_hold_sec,
        config.platoon_safety.observer_emergency_upgrade_hold_frames);
    // Observer confirmation must respect per-risk WARNING-only switches.
    for (auto& evidence : *ledger->mutable_evidences()) {
      const WorldModelObstacle* wrong_way_target = nullptr;
      if (evidence.type == RiskType::WRONG_WAY) {
        if (const auto* details =
                std::get_if<ObstacleCollisionDetails>(&evidence.details)) {
          for (const auto& obstacle :
               frame->world_model().QueryProcessedPredictionObstacles()) {
            if (obstacle.id == details->obstacle_id) {
              wrong_way_target = &obstacle;
              break;
            }
          }
        }
      }
      const bool warning_only =
          (evidence.type == RiskType::WRONG_WAY &&
           !classified_alarm::AllowsWrongWayUpgrade(
               wrong_way_target, config.classified_risk.wrong_way_vehicle)) ||
          (evidence.type == RiskType::EGO_ROAD_DEPARTURE &&
           !config.planning_monitor.road_departure_upgrade_enabled) ||
          (evidence.type == RiskType::EGO_SWAY &&
           !config.planning_monitor.sway_upgrade_enabled) ||
          (evidence.type == RiskType::FRONT_VRU &&
           !config.classified_risk.front_vru_collision.upgrade_enabled);
      if (warning_only) {
        evidence.severity = RiskSeverity::WARNING;
        evidence.upgraded_by_observer_emergency = false;
        evidence.suggested_action = SuggestedAction{};
      }
      // Side VRU / rear-fast stay alarm-only but keep forbidden lateral side.
      if ((evidence.type == RiskType::SIDE_VRU &&
           !config.classified_risk.side_vru.upgrade_enabled) ||
          (evidence.type == RiskType::REAR_FAST_APPROACH &&
           !config.classified_risk.rear_fast_approaching.upgrade_enabled)) {
        evidence.severity = RiskSeverity::WARNING;
        evidence.upgraded_by_observer_emergency = false;
      }
      CapShortTrackedObstacleEvidence(
          frame->world_model(),
          config.risk.min_obstacle_tracking_times_for_upgrade,
          IsHnpControl(frame->input_snapshot()), &evidence);
    }
    const std::size_t hold_after = observer_emergency_confirm_.hold().size();
    const std::size_t frames_after =
        observer_emergency_confirm_.frames_remaining();
    const bool rising =
        confirm_result.hazard_rising || confirm_result.lead_safe_stop_rising;

    if (enabled && confirm_result.upgrade_started) {
      AINFO << "observer_em_confirm: rising upgrade hold=" << hold_before
            << " frames_left=" << frames_after
            << " hazard_rising=" << confirm_result.hazard_rising
            << " lead_safe_stop_rising="
            << confirm_result.lead_safe_stop_rising
            << " upgraded=" << ObserverEmUpgradeHits(*ledger);
    } else if (enabled && rising && confirm_result.upgrade_active) {
      AINFO << "observer_em_confirm: rising during upgrade window"
            << " hazard_rising=" << confirm_result.hazard_rising
            << " lead_safe_stop_rising="
            << confirm_result.lead_safe_stop_rising
            << " frames_left=" << frames_after
            << " upgraded=" << ObserverEmUpgradeHits(*ledger);
    } else if (enabled && rising) {
      AINFO << "observer_em_confirm: rising ignored hold=0"
            << " hazard_rising=" << confirm_result.hazard_rising
            << " lead_safe_stop_rising="
            << confirm_result.lead_safe_stop_rising;
    } else if (enabled && hold_after > hold_before) {
      AINFO << "observer_em_confirm: hold+ n=" << hold_after;
    } else if (enabled && frames_before > 0 && frames_after == 0) {
      AINFO << "observer_em_confirm: window done cleared_hold";
    }


    for (auto& evidence : *ledger->mutable_evidences()) {
      FillSuggestedAction(&evidence);
    }
    auto* alarms = &frame->mutable_safety_codriver_model()->alarms;
    if (injector_->internal()->HardSteeringSuppressed(frame->timestamp_sec())) {
      alarm_hold_.ResetHardSteering();
    }
    alarm_hold_.Apply(alarms, frame->timestamp_sec(),
                      config.risk.min_alarm_hold_sec);
    // Hold can keep a hard-steering light on after the raw frame was already
    // masked. Level-1 and level-2 sway alarms both take priority.
    if (alarms->ego_sway_warn.active || alarms->ego_sway_brake.active) {
      alarms->ego_hard_steering_warn.active = false;
      auto* evidences = frame->mutable_safety_codriver_model()
                            ->risk_ledger.mutable_evidences();
      evidences->erase(
          std::remove_if(evidences->begin(), evidences->end(),
                         [](const RiskEvidence& evidence) {
                           return evidence.type == RiskType::EGO_HARD_STEERING;
                         }),
          evidences->end());
      auto* issues = &frame->mutable_primary_driver_model()->issues;
      issues->erase(std::remove_if(issues->begin(), issues->end(),
                                   [](const ModelIssue& issue) {
                                     return issue.code == "VEHICLE_HARD_STEERING";
                                   }),
                    issues->end());
    }
    // Prefill follows held alarms (same duration as the HMI lights).
    if (output != nullptr) {
      output->brake_prefill_required = alarms->AnyActive();
    }
    stage_info::LogRiskAssessmentSummary(frame->safety_codriver_model());
  }
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
