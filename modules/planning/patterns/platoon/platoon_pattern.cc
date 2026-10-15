/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#include "patterns/platoon/platoon_pattern.h"

#include "scenarios/lane_follow/lane_follow_scenario.h"
#include "scenarios/ramp/ramp_scenario.h"
#include "scenarios/emergency_stop/emergency_stop_scenario.h"
#include "scenarios/emergency_pull_over/emergency_pull_over_scenario.h"
#include "scenarios/platoon/platoon_scenario.h"
#include "common/planning_gflags/planning_gflags.h"
#include "planning_scenario_config.pb.h"
#include "sl_boundary.pb.h"
#include "common/logger.h"
#include "common/truck_state/truck_state_provider.h"
#include "scenarios/scenario_factory.h"
#include "patterns/pattern_fsm.h"
#include "common/frame/frame.h"
#include "platoon/lead_vehicle.h"
#include "common/math/math_utils.h"
#include "common/util/truck_helper.h"
#include "platoon/platoon_instruction.h"

namespace deepway {
namespace planning {

PlatoonPattern::PlatoonPattern(
    const PatternConfig& config,
    std::shared_ptr<PlanningInternal>& internal)
    : Pattern(config, internal) {
  default_scenario_type_ = pnc::ScenarioType::LANE_FOLLOW;
  current_scenario_ =
      ScenarioFactory::CreateScenario(default_scenario_type_, internal);
}

bool PlatoonPattern::Init(
    std::shared_ptr<PlanningInternal>& internal) {
  internal_ = internal;
  default_scenario_type_ = pnc::ScenarioType::LANE_FOLLOW;
  Pattern::Init(internal);
  current_scenario_ =
      ScenarioFactory::CreateScenario(default_scenario_type_, internal);
  return true;
}

Pattern::Status PlatoonPattern::Process(
    Frame* frame, DiscretizedTrajectory* const adc_trajectory) {
  Update(frame);

  internal_->mutable_planning_status()->mutable_platooning_status()
                                     ->set_pattern_type(config_.pattern_type());
  internal_->mutable_planning_status()->mutable_platooning_status()
           ->set_platoon_mode(PatternFsm::Instance()->platoon_mode());

  pnc::ScenarioType scenario_type = current_scenario_->scenario_type();
  const auto& command = PlatoonInstruction::Instance()->command();

  // pnc::ScenarioType scenario_type = pnc::ScenarioType::INTERACTIVE;

  // if (current_scenario_->scenario_type() != pnc::ScenarioType::PLATOON) {
  //   if (PatternFsm::Instance()->pattern_type() == PatternType::PLATOON) {
  //     scenario_type = pnc::ScenarioType::PLATOON;
  //   }
  // }
  // if (current_scenario_->scenario_type() == pnc::ScenarioType::PLATOON) {
  //   if (PatternFsm::Instance()->pattern_type() == PatternType::AUTONOMY) {
  //     scenario_type = pnc::ScenarioType::LANE_FOLLOW;
  //   }
  // }

  bool is_leader_ref_line_usable = IsLeaderReferenceLineUsable(frame);
  ADEBUG << "Is leader reference line usable: " << is_leader_ref_line_usable;
  if (!is_leader_ref_line_usable || !LeadVehicle::Instance()->is_valided()) {
    emergency_counter_++;
  } else {
    emergency_counter_ = 0;
  }
  constexpr int emergency_counter_thres = 2;

  const double toll_gate_distance = CalculateTollGateDistance(frame);
  ADEBUG << "Toll gate distance: " << toll_gate_distance;
  constexpr double max_toll_gate_distance_thres = 45.0;
  constexpr double min_toll_gate_distance_thres = -15.0;
  const bool manual_brake =
      PlatoonInstruction::Instance()->command().manual_emergency_brake() ||
      frame->GetManualEmergencyBrakeStatus();
  ADEBUG << "Manual brake: " << manual_brake;

  switch (current_scenario_->scenario_type()) {
    case pnc::ScenarioType::LANE_FOLLOW:
    case pnc::ScenarioType::VEHICLE_FOLLOW:
      if (PatternFsm::Instance()->pattern_type() == PatternType::PLATOON &&
          is_leader_ref_line_usable) {
        scenario_type = pnc::ScenarioType::PLATOON;
      }
      if (frame->GetHNPStatus() == pnc::HNPStatus::HNP_MRM_1) {
        scenario_type = pnc::ScenarioType::EMERGENCY_PULL_OVER;
      } else if (frame->GetHNPStatus() == pnc::HNPStatus::HNP_MRM_2 ||
                 frame->GetHNPStatus() == pnc::HNPStatus::HNP_MRM_3 ||
                 manual_brake ||
                 frame->EmergencyStopByRemote()) {
        scenario_type = pnc::ScenarioType::EMERGENCY_STOP;
      }
      break;
    case pnc::ScenarioType::PLATOON:
      if (PatternFsm::Instance()->pattern_type() == PatternType::AUTONOMY) {
        scenario_type = pnc::ScenarioType::LANE_FOLLOW;
      }
      if (command.toll_gate_control_req() !=
              planning::PlatoonCommand::TOLL_GATE_CONTROL_NONE ||
          (toll_gate_distance < max_toll_gate_distance_thres &&
           toll_gate_distance > min_toll_gate_distance_thres)) {
        scenario_type = pnc::ScenarioType::PLATOON_TOLL_GATE;
      }
      if (frame->GetHNPStatus() == pnc::HNPStatus::HNP_MRM_1) {
        if (frame->IsCurrentLaneMarkingValid() &&
            frame->GetCurrentReferenceLineInfo() != nullptr) {
          scenario_type = pnc::ScenarioType::EMERGENCY_PULL_OVER;
        } else {
          scenario_type = pnc::ScenarioType::EMERGENCY_STOP;
        }
      } else if (frame->GetHNPStatus() == pnc::HNPStatus::HNP_MRM_2 ||
                 emergency_counter_ > emergency_counter_thres ||
                 frame->GetHNPStatus() == pnc::HNPStatus::HNP_MRM_3 ||
                 manual_brake ||
                 frame->EmergencyStopByRemote()) {
        scenario_type = pnc::ScenarioType::EMERGENCY_STOP;
      }
      break;
    case pnc::ScenarioType::EMERGENCY_PULL_OVER:
      if (frame->GetHNPStatus() != pnc::HNPStatus::HNP_MRM_1 &&
          frame->GetHNPStatus() != pnc::HNPStatus::HNP_MRM_2 &&
          frame->GetHNPStatus() != pnc::HNPStatus::HNP_MRM_3 && !manual_brake &&
          !frame->EmergencyStopByRemote()) {
        if (PatternFsm::Instance()->pattern_type() == PatternType::PLATOON &&
            is_leader_ref_line_usable) {
          scenario_type = pnc::ScenarioType::PLATOON;
        } else {
          scenario_type = pnc::ScenarioType::LANE_FOLLOW;
        }
      } else if (((frame->GetHNPStatus() == pnc::HNPStatus::HNP_MRM_2 ||
                   frame->GetHNPStatus() == pnc::HNPStatus::HNP_MRM_3) &&
                  !IsPullOverStopping()) ||
                 manual_brake || emergency_counter_ > emergency_counter_thres ||
                 frame->EmergencyStopByRemote() ||
                 !frame->IsCurrentLaneMarkingValid() ||
                 frame->GetCurrentReferenceLineInfo() == nullptr) {
        scenario_type = pnc::ScenarioType::EMERGENCY_STOP;
      }
      break;
    case pnc::ScenarioType::EMERGENCY_STOP:
      if (frame->GetHNPStatus() != pnc::HNPStatus::HNP_MRM_1 &&
          frame->GetHNPStatus() != pnc::HNPStatus::HNP_MRM_2 && 
          frame->GetHNPStatus() != pnc::HNPStatus::HNP_MRM_3 && !manual_brake &&
          !frame->EmergencyStopByRemote()) {
        if (PatternFsm::Instance()->pattern_type() == PatternType::PLATOON &&
            is_leader_ref_line_usable) {
          scenario_type = pnc::ScenarioType::PLATOON;
        } else {
          scenario_type = pnc::ScenarioType::LANE_FOLLOW;
        }
      } else if (frame->GetHNPStatus() == pnc::HNPStatus::HNP_MRM_1) {
        if (emergency_counter_ <= emergency_counter_thres &&
            frame->IsCurrentLaneMarkingValid() &&
            frame->GetCurrentReferenceLineInfo() != nullptr) {
          scenario_type = pnc::ScenarioType::EMERGENCY_PULL_OVER;
        } else {
          scenario_type = pnc::ScenarioType::EMERGENCY_STOP;
        }
      }
      break;
    case pnc::ScenarioType::PLATOON_TOLL_GATE:
      if (command.toll_gate_control_req() ==
              planning::PlatoonCommand::TOLL_GATE_CONTROL_NONE &&
          (toll_gate_distance > max_toll_gate_distance_thres ||
           toll_gate_distance < min_toll_gate_distance_thres)) {
        if (PatternFsm::Instance()->pattern_type() == PatternType::AUTONOMY) {
          scenario_type = pnc::ScenarioType::LANE_FOLLOW;
        } else {
          scenario_type = pnc::ScenarioType::PLATOON;
        }
      }
      if (frame->GetHNPStatus() == pnc::HNPStatus::HNP_MRM_1 ||
          frame->GetHNPStatus() == pnc::HNPStatus::HNP_MRM_2 ||
          frame->GetHNPStatus() == pnc::HNPStatus::HNP_MRM_3 || manual_brake ||
          emergency_counter_ > emergency_counter_thres ||
          frame->EmergencyStopByRemote()) {
        scenario_type = pnc::ScenarioType::EMERGENCY_STOP;
      }
      break;
    default:
      break;
  }

  ADEBUG << "Current scenario: "
         << pnc::ScenarioType_Name(current_scenario_->scenario_type())
         << ", new scenario: " << pnc::ScenarioType_Name(scenario_type);
  UpdatePlanningInternal(scenario_type);
  if (current_scenario_->scenario_type() != scenario_type) {
    current_scenario_ =
        ScenarioFactory::CreateScenario(scenario_type, internal_);
  }

  Scenario::Status status = current_scenario_->Process(frame, adc_trajectory);
  return StatusTrans(status);
}

bool PlatoonPattern::IsLeaderReferenceLineUsable(Frame* const frame) {
  auto leader_ref_line_info = frame->GetPlatoonLeaderReferenceLineInfo();
  if (!leader_ref_line_info) {
    return false;
  }
  if (leader_ref_line_info->reference_line().reference_points().size() < 2) {
    return false;
  }
  return true;
}

double PlatoonPattern::CalculateTollGateDistance(Frame* const frame) {
  double distance = pnc::kMathBigEpsilon;
  std::shared_ptr<ReferenceLineInfo> reference_line_info = nullptr;
  const auto& cur_refrence_line_info = frame->GetCurrentReferenceLineInfo();
  const auto& leader_refence_line_info =
      frame->GetPlatoonLeaderReferenceLineInfo();

  if (leader_refence_line_info) {
    reference_line_info = leader_refence_line_info;
  } else if (cur_refrence_line_info) {
    reference_line_info = cur_refrence_line_info;
  } else {
    ADEBUG << "leader_refence_line_info and cur_refrence_line_info are empty";
    return distance;
  }

  const double ego_end_s = reference_line_info->tractor_sl_boundary().end_s();
  double min_lateral_distance = std::numeric_limits<double>::infinity();
  constexpr double longi_distance_buffer = 20.0;
  constexpr double lateral_distance_thres = 5.0;

  for (const auto& stop_line : frame->toll_gate_stop_lines()) {
    pnc::Vec2d center(stop_line.mark_center().x(), stop_line.mark_center().y());
    ADEBUG << "Toll gate stop line, center: (" << center.x() << ", " << center.y() << ")";
    pnc::SLPoint center_sl;
    reference_line_info->reference_line().XYToSL(center, &center_sl);
    if (center_sl.s() < ego_end_s - longi_distance_buffer) {
      continue;
    }
    if (std::fabs(center_sl.l()) < min_lateral_distance) {
      min_lateral_distance = std::fabs(center_sl.l());
      distance = center_sl.s() - ego_end_s;
    }    
  }
  if (min_lateral_distance > lateral_distance_thres) {
    ADEBUG << "No valid stop line for toll gate, min lateral distance: "
           << min_lateral_distance;
    return pnc::kMathBigEpsilon;
  }
  return distance;
}

} // namespace planning
} // namespace deepway