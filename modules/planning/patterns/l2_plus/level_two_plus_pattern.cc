/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#include "patterns/l2_plus/level_two_plus_pattern.h"

#include "scenarios/lane_follow/lane_follow_scenario.h"
#include "scenarios/emergency_stop/emergency_stop_scenario.h"
#include "scenarios/emergency_pull_over/emergency_pull_over_scenario.h"
#include "common/planning_gflags/planning_gflags.h"
#include "planning_scenario_config.pb.h"
#include "common/logger.h"
#include "common/truck_state/truck_state_provider.h"
#include "scenarios/scenario_factory.h"
#include "patterns/pattern_fsm.h"
#include "common/frame/frame.h"
#include "common/math/math_utils.h"
#include "common/util/truck_helper.h"
#include "platoon/target_vehicle.h"

namespace deepway {
namespace planning {

LevelTwoPlusPattern::LevelTwoPlusPattern(
    const PatternConfig& config, std::shared_ptr<PlanningInternal>& internal)
    : Pattern(config, internal) {
  default_scenario_type_ = pnc::ScenarioType::ADAPTIVE_CRUISE;
  current_scenario_ =
      ScenarioFactory::CreateScenario(default_scenario_type_, internal);
}

bool LevelTwoPlusPattern::Init(std::shared_ptr<PlanningInternal>& internal) {
  internal_ = internal;
  default_scenario_type_ = pnc::ScenarioType::ADAPTIVE_CRUISE;
  Pattern::Init(internal);
  current_scenario_ =
      ScenarioFactory::CreateScenario(default_scenario_type_, internal);
  return true;
}

Pattern::Status LevelTwoPlusPattern::Process(
    Frame* frame, DiscretizedTrajectory* const adc_trajectory) {
  Update(frame);

  internal_->mutable_planning_status()
      ->mutable_level_two_plus_status()
      ->set_pattern_type(config_.pattern_type());
  internal_->mutable_planning_status()
      ->mutable_level_two_plus_status()
      ->set_level_two_plus_mode(PatternFsm::Instance()->level_two_plus_mode());

  pnc::ScenarioType scenario_type = current_scenario_->scenario_type();

  bool is_current_lane_valid = frame->IsCurrentLaneMarkingValid();
  bool is_current_ref_line_usable = IsCurReferenceLineUsable(frame);
  bool has_target_vehicle = TargetVehicle::Instance()->has_target_vehicle();
  ADEBUG << "is_current_lane_valid: " << is_current_lane_valid
         << ", is_current_ref_line_usable: " << is_current_ref_line_usable
         << ", has_target_vehicle: " << has_target_vehicle;
  // TODO(wsy): need to check lane and target vehicle for scenario switching

  switch (current_scenario_->scenario_type()) {
    case pnc::ScenarioType::ADAPTIVE_CRUISE:
      if (PatternFsm::Instance()->pattern_type() == PatternType::L2_PLUS) {
        if (PatternFsm::Instance()->level_two_plus_mode() ==
            LevelTwoPlusMode::ICA) {
          scenario_type = pnc::ScenarioType::INTEGRATED_CRUISE;
        } else if (PatternFsm::Instance()->level_two_plus_mode() ==
                   LevelTwoPlusMode::IPA) {
          scenario_type = pnc::ScenarioType::VEHICLE_FOLLOW;
        }
        if (frame->GetHNPStatus() == pnc::HNPStatus::HNP_MRM_1) {
          scenario_type = pnc::ScenarioType::EMERGENCY_PULL_OVER;
        } else if (frame->GetHNPStatus() == pnc::HNPStatus::HNP_MRM_2) {
          scenario_type = pnc::ScenarioType::EMERGENCY_STOP;
        }
      }
      break;
    case pnc::ScenarioType::INTEGRATED_CRUISE:
      if (PatternFsm::Instance()->pattern_type() == PatternType::L2_PLUS) {
        if (PatternFsm::Instance()->level_two_plus_mode() ==
            LevelTwoPlusMode::ACC) {
          scenario_type = pnc::ScenarioType::ADAPTIVE_CRUISE;
        } else if (PatternFsm::Instance()->level_two_plus_mode() ==
                   LevelTwoPlusMode::IPA) {
          scenario_type = pnc::ScenarioType::VEHICLE_FOLLOW;
        }
        if (frame->GetHNPStatus() == pnc::HNPStatus::HNP_MRM_1) {
          scenario_type = pnc::ScenarioType::EMERGENCY_PULL_OVER;
        } else if (frame->GetHNPStatus() == pnc::HNPStatus::HNP_MRM_2) {
          scenario_type = pnc::ScenarioType::EMERGENCY_STOP;
        }
      }
      break;
    case pnc::ScenarioType::VEHICLE_FOLLOW:
      if (PatternFsm::Instance()->pattern_type() == PatternType::L2_PLUS) {
        if (PatternFsm::Instance()->level_two_plus_mode() ==
            LevelTwoPlusMode::ACC) {
          scenario_type = pnc::ScenarioType::ADAPTIVE_CRUISE;
        } else if (PatternFsm::Instance()->level_two_plus_mode() ==
                   LevelTwoPlusMode::ICA) {
          scenario_type = pnc::ScenarioType::INTEGRATED_CRUISE;
        }
        if (frame->GetHNPStatus() == pnc::HNPStatus::HNP_MRM_1) {
          scenario_type = pnc::ScenarioType::EMERGENCY_PULL_OVER;
        } else if (frame->GetHNPStatus() == pnc::HNPStatus::HNP_MRM_2) {
          scenario_type = pnc::ScenarioType::EMERGENCY_STOP;
        }
      }
      break;
    case pnc::ScenarioType::EMERGENCY_PULL_OVER:
      if (frame->GetHNPStatus() != pnc::HNPStatus::HNP_MRM_1 &&
          frame->GetHNPStatus() != pnc::HNPStatus::HNP_MRM_2) {
        if (PatternFsm::Instance()->pattern_type() == PatternType::L2_PLUS) {
          if (PatternFsm::Instance()->level_two_plus_mode() ==
              LevelTwoPlusMode::ACC) {
            scenario_type = pnc::ScenarioType::ADAPTIVE_CRUISE;
          } else if (PatternFsm::Instance()->level_two_plus_mode() ==
                     LevelTwoPlusMode::ICA) {
            scenario_type = pnc::ScenarioType::INTEGRATED_CRUISE;
          } else if (PatternFsm::Instance()->level_two_plus_mode() ==
                     LevelTwoPlusMode::IPA) {
            scenario_type = pnc::ScenarioType::VEHICLE_FOLLOW;
          }
        }
      } else if (frame->GetHNPStatus() == pnc::HNPStatus::HNP_MRM_2 &&
                 !IsPullOverStopping()) {
        scenario_type = pnc::ScenarioType::EMERGENCY_STOP;
      }
      break;
    case pnc::ScenarioType::EMERGENCY_STOP:
      if (frame->GetHNPStatus() != pnc::HNPStatus::HNP_MRM_1 &&
          frame->GetHNPStatus() != pnc::HNPStatus::HNP_MRM_2) {
        if (PatternFsm::Instance()->pattern_type() == PatternType::L2_PLUS) {
          if (PatternFsm::Instance()->level_two_plus_mode() ==
              LevelTwoPlusMode::ACC) {
            scenario_type = pnc::ScenarioType::ADAPTIVE_CRUISE;
          } else if (PatternFsm::Instance()->level_two_plus_mode() ==
                     LevelTwoPlusMode::ICA) {
            scenario_type = pnc::ScenarioType::INTEGRATED_CRUISE;
          } else if (PatternFsm::Instance()->level_two_plus_mode() ==
                     LevelTwoPlusMode::IPA) {
            scenario_type = pnc::ScenarioType::VEHICLE_FOLLOW;
          }
        }
      } else if (frame->GetHNPStatus() == pnc::HNPStatus::HNP_MRM_1) {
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
    current_scenario_ =
        ScenarioFactory::CreateScenario(scenario_type, internal_);
  }

  Scenario::Status status = current_scenario_->Process(frame, adc_trajectory);
  return StatusTrans(status);
}

bool LevelTwoPlusPattern::IsCurReferenceLineUsable(Frame* const frame) {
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