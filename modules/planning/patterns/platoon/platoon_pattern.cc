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
  auto command = PlatoonInstruction::Instance()->command();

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
                 frame->EmergencyStopByRemote()) {
        scenario_type = pnc::ScenarioType::EMERGENCY_STOP;
      }
      break;
    case pnc::ScenarioType::PLATOON:
      if (PatternFsm::Instance()->pattern_type() == PatternType::AUTONOMY) {
        scenario_type = pnc::ScenarioType::LANE_FOLLOW;
      }
      if (command.toll_gate_control_req() !=
          planning::PlatoonCommand::TOLL_GATE_CONTROL_NONE) {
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
                 frame->EmergencyStopByRemote()) {
        scenario_type = pnc::ScenarioType::EMERGENCY_STOP;
      }
      break;
    case pnc::ScenarioType::EMERGENCY_PULL_OVER:
      if (frame->GetHNPStatus() != pnc::HNPStatus::HNP_MRM_1 &&
          frame->GetHNPStatus() != pnc::HNPStatus::HNP_MRM_2 &&
          !frame->EmergencyStopByRemote()) {
        if (PatternFsm::Instance()->pattern_type() == PatternType::PLATOON &&
            is_leader_ref_line_usable) {
          scenario_type = pnc::ScenarioType::PLATOON;
        } else {
          scenario_type = pnc::ScenarioType::LANE_FOLLOW;
        }
      } else if (frame->GetHNPStatus() == pnc::HNPStatus::HNP_MRM_2 ||
                 emergency_counter_ > emergency_counter_thres ||
                 frame->EmergencyStopByRemote() ||
                 !frame->IsCurrentLaneMarkingValid() ||
                 frame->GetCurrentReferenceLineInfo() == nullptr) {
        scenario_type = pnc::ScenarioType::EMERGENCY_STOP;
      }
      break;
    case pnc::ScenarioType::EMERGENCY_STOP:
      if (frame->GetHNPStatus() != pnc::HNPStatus::HNP_MRM_1 &&
          frame->GetHNPStatus() != pnc::HNPStatus::HNP_MRM_2 && 
          !frame->EmergencyStopByRemote()) {
        if (PatternFsm::Instance()->pattern_type() == PatternType::PLATOON &&
            is_leader_ref_line_usable) {
          scenario_type = pnc::ScenarioType::PLATOON;
        } else {
          scenario_type = pnc::ScenarioType::LANE_FOLLOW;
        }
      } else if (frame->GetHNPStatus() == pnc::HNPStatus::HNP_MRM_1) {
        if (frame->IsCurrentLaneMarkingValid() &&
            frame->GetCurrentReferenceLineInfo() != nullptr) {
          scenario_type = pnc::ScenarioType::EMERGENCY_PULL_OVER;
        } else {
          scenario_type = pnc::ScenarioType::EMERGENCY_STOP;
        }
      }
      break;
    case pnc::ScenarioType::PLATOON_TOLL_GATE:
      if (command.toll_gate_control_req() ==
          planning::PlatoonCommand::TOLL_GATE_CONTROL_NONE) {
        if (PatternFsm::Instance()->pattern_type() == PatternType::AUTONOMY) {
          scenario_type = pnc::ScenarioType::LANE_FOLLOW;
        } else {
          scenario_type = pnc::ScenarioType::PLATOON;
        }
      }
      if (frame->GetHNPStatus() == pnc::HNPStatus::HNP_MRM_1) {
        scenario_type = pnc::ScenarioType::EMERGENCY_PULL_OVER;
      } else if (frame->GetHNPStatus() == pnc::HNPStatus::HNP_MRM_2 ||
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

} // namespace planning
} // namespace deepway