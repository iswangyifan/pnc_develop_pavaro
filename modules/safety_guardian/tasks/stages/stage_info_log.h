/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_STAGES_STAGE_INFO_LOG_H_
#define SAFETY_GUARDIAN_TASKS_STAGES_STAGE_INFO_LOG_H_

#include <sstream>
#include <string>

#include "common/action/trajectory_response.h"
#include "common/guardian/guardian_output.h"
#include "common/guardian/guardian_state.h"
#include "common/logger.h"
#include "common/risk/risk_common.h"
#include "common/risk/risk_evidence.h"
#include "common/risk/risk_identity.h"
#include "common/risk/risk_ledger.h"
#include "common/safety_codriver/alarm_output.h"
#include "common/safety_codriver/safety_codriver_model.h"

namespace deepway {
namespace safety_guardian {
namespace stage_info {

inline const char* Yn(bool value) { return value ? "Y" : "N"; }

inline const char* SeverityShort(RiskSeverity severity) {
  switch (severity) {
    case RiskSeverity::WARNING:
      return "WARN";
    case RiskSeverity::IMMINENT:
      return "IMMINENT";
    case RiskSeverity::CRITICAL:
      return "CRITICAL";
    case RiskSeverity::NONE:
    default:
      return "NONE";
  }
}

inline const char* LateralBandName(LateralBand band) {
  switch (band) {
    case LateralBand::IN_LANE:
      return "IN_LANE";
    case LateralBand::NEIGHBOR:
      return "NEIGHBOR";
    case LateralBand::NONE:
    default:
      return "NONE";
  }
}

inline const char* TrajTypeName(ResponseTrajectoryType type) {
  switch (type) {
    case ResponseTrajectoryType::WARNING:
      return "WARNING";
    case ResponseTrajectoryType::BRAKE:
      return "BRAKE";
    case ResponseTrajectoryType::LATERAL_LEFT:
      return "LAT_LEFT";
    case ResponseTrajectoryType::LATERAL_RIGHT:
      return "LAT_RIGHT";
    case ResponseTrajectoryType::EMERGENCY_BRAKE:
      return "E_BRAKE";
    case ResponseTrajectoryType::NONE:
    default:
      return "NONE";
  }
}

inline const char* GuardianStateName(GuardianState state) {
  switch (state) {
    case GuardianState::WARN:
      return "WARN";
    case GuardianState::REQUEST_MAIN_FUNCTION:
      return "REQ_MAIN";
    case GuardianState::CONSTRAIN:
      return "CONSTRAIN";
    case GuardianState::OVERRIDE:
      return "OVERRIDE";
    case GuardianState::RECOVER:
      return "RECOVER";
    case GuardianState::FAILSAFE:
      return "FAILSAFE";
    case GuardianState::OBSERVE:
    default:
      return "OBSERVE";
  }
}

inline void LogRiskAssessmentSummary(const SafetyCoDriverModel& model) {
  const auto& ledger = model.risk_ledger;
  const auto& alarms = model.alarms;
  RiskSeverity max_sev = RiskSeverity::NONE;
  std::size_t obstacle_n = 0;
  std::size_t planning_n = 0;
  std::size_t dynamics_n = 0;
  std::ostringstream hazards;
  for (const auto& evidence : ledger.evidences()) {
    if (static_cast<int>(evidence.severity) > static_cast<int>(max_sev)) {
      max_sev = evidence.severity;
    }
    if (IsObstacleRiskType(evidence.type)) {
      ++obstacle_n;
    } else if (evidence.type == RiskType::EGO_TRAJECTORY_SANITY ||
               evidence.type == RiskType::EGO_SWAY ||
               evidence.type == RiskType::EGO_CROSSLANE ||
               evidence.type == RiskType::EGO_ROAD_DEPARTURE) {
      ++planning_n;
    } else if (evidence.type == RiskType::EGO_SLIPPERY_ROAD ||
               evidence.type == RiskType::EGO_ROLLOVER ||
               evidence.type == RiskType::EGO_DRIFTING ||
               evidence.type == RiskType::EGO_INSUFFICIENT_BRAKING) {
      ++dynamics_n;
    }
    if (evidence.severity != RiskSeverity::NONE) {
      if (!hazards.str().empty()) {
        hazards << ",";
      }
      hazards << RiskTypeIdToken(evidence.type) << "/"
              << SeverityShort(evidence.severity);
      if (ForbidsLeft(evidence.suggested_action.lateral_not_action) ||
          ForbidsRight(evidence.suggested_action.lateral_not_action) ||
          ForbidsBrake(evidence.suggested_action.lon_not_action)) {
        hazards << "(F";
        if (ForbidsLeft(evidence.suggested_action.lateral_not_action)) {
          hazards << "L";
        }
        if (ForbidsRight(evidence.suggested_action.lateral_not_action)) {
          hazards << "R";
        }
        if (ForbidsBrake(evidence.suggested_action.lon_not_action)) {
          hazards << "B";
        }
        hazards << ")";
      }
    }
  }

  std::ostringstream line;
  line << "risk assess: alarms=" << Yn(alarms.AnyActive())
       << " ledger=" << ledger.evidences().size() << " obs=" << obstacle_n
       << " plan=" << planning_n << " dyn=" << dynamics_n
       << " max_sev=" << SeverityShort(max_sev)
       << " hits=" << (hazards.str().empty() ? "-" : hazards.str());
  if (alarms.AnyActive() || max_sev != RiskSeverity::NONE ||
      !ledger.evidences().empty()) {
    AINFO << line.str();
  } else {
    ADEBUG << line.str();
  }
}

inline void LogResponseActionSummary(const SafetyCoDriverModel& model,
                                     const GuardianOutput& output) {
  const auto& space = model.action_workspace.search_space();
  const auto& selected = model.action_workspace.selected_trajectory();
  std::ostringstream line;
  line << "response action: state=" << GuardianStateName(output.state)
       << " search=" << Yn(space.search_required)
       << " warn_only=" << Yn(space.warning_only) << " axes=B"
       << Yn(space.allow_brake) << "/S" << Yn(space.allow_small_brake)
       << "/IL" << Yn(space.allow_in_lane_left) << "/IR"
       << Yn(space.allow_in_lane_right) << "/NL"
       << Yn(space.allow_neighbor_left) << "/NR"
       << Yn(space.allow_neighbor_right);
  if (!space.left_deny_code.empty() || !space.right_deny_code.empty()) {
    line << " deny=L" << (space.left_deny_code.empty() ? "-" : space.left_deny_code)
         << "/R"
         << (space.right_deny_code.empty() ? "-" : space.right_deny_code);
  }
  line << " traj=" << TrajTypeName(selected.type)
       << " band=" << LateralBandName(selected.lateral_band)
       << " avoid=" << Yn(selected.collision_avoidable)
       << " decel=" << selected.deceleration_mps2
       << " shift=" << selected.lateral_shift_m
       << " brake_cmd=" << Yn(output.decelerate_isvalid) << "/"
       << output.decelerate << " steer_cmd=" << Yn(output.steering_isvalid)
       << "/" << output.steering << " primary="
       << (space.primary_evidence_id.empty() ? "-" : space.primary_evidence_id)
       << " reason="
       << (selected.reason.empty()
               ? (space.reason.empty() ? "-" : space.reason)
               : selected.reason);
  if (output.state != GuardianState::OBSERVE || space.search_required ||
      space.warning_only || selected.valid ||
      selected.type != ResponseTrajectoryType::NONE) {
    AINFO << line.str();
  } else {
    ADEBUG << line.str();
  }
}

}  // namespace stage_info
}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_STAGES_STAGE_INFO_LOG_H_
