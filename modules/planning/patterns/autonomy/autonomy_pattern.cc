/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "patterns/autonomy/autonomy_pattern.h"

#include "scenarios/lane_follow/lane_follow_scenario.h"
#include "scenarios/ramp/ramp_scenario.h"
#include "scenarios/emergency_stop/emergency_stop_scenario.h"
#include "scenarios/emergency_pull_over/emergency_pull_over_scenario.h"
#include "scenarios/vehicle_follow/vehicle_follow_scenario.h"
#include "common/planning_gflags/planning_gflags.h"
#include "planning_scenario_config.pb.h"
#include "common/logger.h"
#include "common/truck_state/truck_state_provider.h"
#include "scenarios/scenario_factory.h"
#include "platoon/target_vehicle.h"
#include "common/math/math_utils.h"
#include "platoon/platoon_instruction.h"

namespace deepway {
namespace planning {

AutonomyPattern::AutonomyPattern(
    const PatternConfig& config,
    std::shared_ptr<PlanningInternal>& internal)
    : Pattern(config, internal) {
  default_scenario_type_ = pnc::ScenarioType::LANE_FOLLOW;
  current_scenario_ = ScenarioFactory::CreateScenario(default_scenario_type_, internal);
}

bool AutonomyPattern::Init(
    std::shared_ptr<PlanningInternal>& internal) {
  internal_ = internal;
  default_scenario_type_ = pnc::ScenarioType::LANE_FOLLOW;
  Pattern::Init(internal);
  current_scenario_ = ScenarioFactory::CreateScenario(default_scenario_type_, internal);
  return true;
}

Pattern::Status AutonomyPattern::Process(
    Frame* frame, DiscretizedTrajectory* const adc_trajectory){
  Update(frame);

  internal_->mutable_planning_status()->mutable_platooning_status()
                                      ->set_pattern_type(config_.pattern_type());
  pnc::ScenarioType scenario_type = current_scenario_->scenario_type();
 
  // enter emergency pull over by rviz panel
  // static bool transit_to_emergency_pull_over = false;
  // if ((frame->PulloverSignalByPanel() &&
  //      frame->LaneChangeByPanelTriggerStatus()) ||
  //     transit_to_emergency_pull_over) {
  //   scenario_type = pnc::ScenarioType::EMERGENCY_PULL_OVER;
  //   transit_to_emergency_pull_over = true;
  // }
  // if (transit_to_emergency_pull_over && !frame->PulloverSignalByPanel()) {
  //   scenario_type = pnc::ScenarioType::LANE_FOLLOW;
  //   transit_to_emergency_pull_over = false;
  // }

  // if (current_scenario_->scenario_type() !=
  //     pnc::ScenarioType::EMERGENCY_PULL_OVER) {
  //   if (frame->GetHNPStatus() == pnc::HNPStatus::HNP_MRM_1 ||
  //       frame->is_near_destination()) {
  //     scenario_type = pnc::ScenarioType::EMERGENCY_PULL_OVER;
  //   }
  // }
  // if (current_scenario_->scenario_type() ==
  //     pnc::ScenarioType::EMERGENCY_PULL_OVER) {
  //   if (frame->GetHNPStatus() != pnc::HNPStatus::HNP_MRM_1 &&
  //       !frame->is_near_destination()) {
  //     scenario_type = pnc::ScenarioType::LANE_FOLLOW;
  //   }
  // }

  // if (current_scenario_->scenario_type() != pnc::ScenarioType::RAMP &&
  //     (frame->DistToChangePoint() > 0.0 &&
  //      frame->DistToChangePoint() < FLAGS_ramp_in_distance_threshold)) {
  //   scenario_type = pnc::ScenarioType::RAMP;
  // }
  // if (current_scenario_->scenario_type() == pnc::ScenarioType::RAMP &&
  //     (frame->DistToChangePoint() < 0.0 ||
  //      frame->DistToChangePoint() > FLAGS_ramp_out_distance_threshold)) {
  //   scenario_type = pnc::ScenarioType::LANE_FOLLOW;
  //   internal_->mutable_planning_status()->clear_path_point_to_pass_through();
  //   internal_->mutable_planning_status()
  //       ->mutable_lane_change_status()
  //       ->set_turn_signal(pnc::TurnSignal::TURN_NONE);
  // }

  // 车道线有效： lane_follow;  车道线无效 && 前面有目标：vehicle_follow
  // 车道线无效 && 前面没目标： emergency_stop
  // emergency_stop需要考虑没有车道线的情况
  bool is_current_lane_valid = frame->IsCurrentLaneMarkingValid();
  bool is_current_ref_line_usable = IsCurReferenceLineUsable(frame);
  ADEBUG << "is_current_lane_valid: " << is_current_lane_valid
         << ", is_current_ref_line_usable: " << is_current_ref_line_usable;
  if ((!is_current_lane_valid || !is_current_ref_line_usable) &&
      (!TargetVehicle::Instance()->has_target_vehicle() ||
       !FLAGS_enable_vehicle_follow_scenario)) {
    emergency_counter_++;
  } else {
    emergency_counter_ = 0;
  }
  constexpr int emergency_counter_thres = 2;

  const bool manual_brake =
      PlatoonInstruction::Instance()->command().manual_emergency_brake() ||
      frame->GetManualEmergencyBrakeStatus();
  ADEBUG << "Manual brake: " << manual_brake;

  switch (current_scenario_->scenario_type()) {
    case pnc::ScenarioType::LANE_FOLLOW:
      if (!is_current_lane_valid || !is_current_ref_line_usable) {
        if (TargetVehicle::Instance()->has_target_vehicle() &&
            FLAGS_enable_vehicle_follow_scenario) {
          scenario_type = pnc::ScenarioType::VEHICLE_FOLLOW;
        } else if (emergency_counter_ > emergency_counter_thres) {
          scenario_type = pnc::ScenarioType::EMERGENCY_STOP;
        }
      }
      if (frame->GetHNPStatus() == pnc::HNPStatus::HNP_MRM_1 ||
          frame->is_near_destination()) {
        scenario_type = pnc::ScenarioType::EMERGENCY_PULL_OVER;
      } else if (frame->GetHNPStatus() == pnc::HNPStatus::HNP_MRM_2 ||
                 frame->GetHNPStatus() == pnc::HNPStatus::HNP_MRM_3 ||
                 manual_brake || frame->EmergencyStopByRemote()) {
        scenario_type = pnc::ScenarioType::EMERGENCY_STOP;
      }
      break;
    case pnc::ScenarioType::VEHICLE_FOLLOW:
      if (is_current_lane_valid && is_current_ref_line_usable) {
        scenario_type = pnc::ScenarioType::LANE_FOLLOW;
      } else if (emergency_counter_ > emergency_counter_thres) {
        scenario_type = pnc::ScenarioType::EMERGENCY_STOP;
      }
      if (frame->GetHNPStatus() == pnc::HNPStatus::HNP_MRM_1) {
        scenario_type = pnc::ScenarioType::EMERGENCY_PULL_OVER;
      } else if (frame->GetHNPStatus() == pnc::HNPStatus::HNP_MRM_2 ||
                 frame->GetHNPStatus() == pnc::HNPStatus::HNP_MRM_3 ||
                 manual_brake || frame->EmergencyStopByRemote()) {
        scenario_type = pnc::ScenarioType::EMERGENCY_STOP;
      }
      break;
    case pnc::ScenarioType::EMERGENCY_PULL_OVER:
      if (frame->GetHNPStatus() != pnc::HNPStatus::HNP_MRM_1 &&
          frame->GetHNPStatus() != pnc::HNPStatus::HNP_MRM_2 &&
          frame->GetHNPStatus() != pnc::HNPStatus::HNP_MRM_3 && !manual_brake &&
          !frame->is_near_destination()) {
        scenario_type = pnc::ScenarioType::LANE_FOLLOW;
      } else if (((frame->GetHNPStatus() == pnc::HNPStatus::HNP_MRM_2 ||
                   frame->GetHNPStatus() == pnc::HNPStatus::HNP_MRM_3) &&
                  !IsPullOverStopping()) ||
                 manual_brake || frame->EmergencyStopByRemote() ||
                 emergency_counter_ > emergency_counter_thres) {
        scenario_type = pnc::ScenarioType::EMERGENCY_STOP;
      }
      break;
    case pnc::ScenarioType::EMERGENCY_STOP:
      if (frame->GetHNPStatus() != pnc::HNPStatus::HNP_MRM_1 &&
          frame->GetHNPStatus() != pnc::HNPStatus::HNP_MRM_2 &&
          frame->GetHNPStatus() != pnc::HNPStatus::HNP_MRM_3 && !manual_brake &&
          !frame->EmergencyStopByRemote()) {
        if (is_current_lane_valid && is_current_ref_line_usable) {
          scenario_type = pnc::ScenarioType::LANE_FOLLOW;
        } else if (TargetVehicle::Instance()->has_target_vehicle() &&
                   FLAGS_enable_vehicle_follow_scenario) {
          scenario_type = pnc::ScenarioType::VEHICLE_FOLLOW;
        }
      } else if (frame->GetHNPStatus() == pnc::HNPStatus::HNP_MRM_1 &&
                 is_current_lane_valid && is_current_ref_line_usable) {
        scenario_type = pnc::ScenarioType::EMERGENCY_PULL_OVER;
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
    current_scenario_ = ScenarioFactory::CreateScenario(scenario_type, internal_);
  }

  Scenario::Status status = current_scenario_->Process(frame, adc_trajectory);
  return StatusTrans(status);
}

bool AutonomyPattern::IsCurReferenceLineUsable(Frame* const frame) {
  auto planning_start_point = frame->planning_start_point();
  auto cur_ref_line_info = frame->GetCurrentReferenceLineInfo();
  if (!cur_ref_line_info) {
    return false;
  }
  pnc::SLPoint start_sl;
  cur_ref_line_info->reference_line().XYToSL(
      pnc::Vec2d(planning_start_point.path_point().x(),
                 planning_start_point.path_point().y()),
      &start_sl);

  constexpr double front_length_thres = 10.0;
  double front_length =
      cur_ref_line_info->reference_line().reference_points().back().s() -
      start_sl.s();
  if (front_length < front_length_thres) {
    ADEBUG << "Cur ref line is short, front_length is " << front_length
           << ", shorter than " << front_length_thres;
    return false;
  }

  constexpr double lateral_offset_thres = 3.5;
  if (std::fabs(start_sl.l()) > lateral_offset_thres) {
    ADEBUG << "Lateral offset to cur ref line is " << start_sl.l()
           << ", larger than " << lateral_offset_thres;
    return false;
  }
  constexpr double longi_offset_thres = 5.0;
  if (start_sl.s() < cur_ref_line_info->reference_line()
                       .reference_points().front().s() - longi_offset_thres ||
      start_sl.s() > cur_ref_line_info->reference_line()
                       .reference_points().back().s() + longi_offset_thres) {
    ADEBUG << "Longi offset to cur ref line is larger than "
           << longi_offset_thres;
    return false;
  }

  constexpr double heading_offset_thres = M_PI / 6.0;
  const double ref_heading =
      cur_ref_line_info->reference_line().GetReferencePoint(start_sl.s())
          .theta();
  const double heading_offset = std::fabs(
      pnc::AngleDiff(planning_start_point.path_point().theta(), ref_heading));
  if (heading_offset > heading_offset_thres) {
    ADEBUG << "Heading offset to cur ref line is " << heading_offset
           << ", larger than " << heading_offset_thres;
    return false;
  }

  return true;
}

} // namespace planning
} // namespace deepway