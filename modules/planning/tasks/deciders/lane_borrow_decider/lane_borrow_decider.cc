/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/deciders/lane_borrow_decider/lane_borrow_decider.h"

#include "common/logger.h"
#include "common/time/time.h"
#include "common/planning_gflags/planning_gflags.h"
#include "platoon/target_vehicle.h"
#include "common/util/truck_helper.h"

namespace deepway {
namespace planning {

bool IsStaticObstacle(const Obstacle& obstacle) {
  if (obstacle.is_virtual()) {
    ADEBUG << "obstacle(" << obstacle.id() << ") is virtual.";
    return false;
  }
  if (obstacle.IsIgnore()) {
    ADEBUG << "obstacle(" << obstacle.id() << ") is ignore.";
    return false;
  }
  // Obstacle should not be moving obstacle.
  if (obstacle.speed() > FLAGS_static_obstacle_speed_threshold) {
  // if (!obstacle.is_static()) {
    ADEBUG << "obstacle(" << obstacle.id() << ") is not static, and speed is "
           << obstacle.speed();
    return false;
  }
  return true;
}

LaneBorrowDecider::LaneBorrowDecider(
    const pnc::TaskConfig& config,
    const std::shared_ptr<PlanningInternal>& internal)
    : Task(config, internal) {
  task_config_ = config_.lane_borrow_decider_config();
}

void LaneBorrowDecider::Init(const pnc::TaskConfig& config) {
  config_ = config;
  task_config_ = config_.lane_borrow_decider_config();
}

void LaneBorrowDecider::Reset() {}

bool LaneBorrowDecider::Process(
    std::shared_ptr<ReferenceLineInfo> const reference_line_info,
    Frame* const frame) {
  Task::Process(reference_line_info, frame);
  
  // First run.
  if (!internal_->planning_status().has_lane_borrow_status()) {
    ADEBUG << "First run. There is no lane borrow status.";
    UpdateLaneBorrowStatus(false, "", LaneBorrowStatus::NONE, 0.0, "");
  }

  if (!task_config_.enabled()) {
    UpdateLaneBorrowStatus(false, "", LaneBorrowStatus::NONE, 0.0, "");
    return true;
  }
  
  bool is_lane_borrow = false;
  std::string nudge_obstacle_id = "";
  LaneBorrowStatus::LaneBorrowDirection direction = LaneBorrowStatus::NONE;
  double lane_borrow_start_time = internal_->planning_status().
      lane_borrow_status().lane_borrow_start_time();
  std::string path_id = "";

  if (internal_->planning_status().lane_borrow_status().
        is_in_lane_borrow_scenario()) {
    ADEBUG << "Already in Lane Borrow.";
    if (!IsLaneChangeStatus()  &&
        !IsLaneBorrowTimeOut() &&
        !IsLaneBorrowPathIDChange()) {
      if (IsNecessaryToBorrowLane(&nudge_obstacle_id, &direction)) {
        is_lane_borrow = true;
        path_id = reference_line_info_->path_id();
        Arbitration(&is_lane_borrow, &nudge_obstacle_id, 
                    &direction, &lane_borrow_start_time, &path_id);
      } else {
        is_lane_borrow = false;
        Arbitration(&is_lane_borrow, &nudge_obstacle_id, 
                    &direction, &lane_borrow_start_time, &path_id);
      }
    } else {
      ADEBUG << "Cancle LaneBorrow directly.";
      is_lane_borrow = false;
      nudge_obstacle_id = "";
      direction = LaneBorrowStatus::NONE;
      lane_borrow_start_time = frame_->planning_start_time();
      path_id = "";

      hold_on_nudge_count_ = 0;
      hold_on_cancle_count_ = 0;
      hold_on_nudge_obstacle_count_ = 0;
    }
  } else {
    ADEBUG << "Not in Lane Borrow.";
    if (IsNecessaryToBorrowLane(&nudge_obstacle_id, &direction)) {
      is_lane_borrow = true;
      path_id = reference_line_info_->path_id();
      Arbitration(&is_lane_borrow, &nudge_obstacle_id, 
                  &direction, &lane_borrow_start_time, &path_id);
    } else {
      ADEBUG << "Still No Need LaneBorrow.";
      is_lane_borrow = false;
      nudge_obstacle_id = "";
      direction = LaneBorrowStatus::NONE;
      lane_borrow_start_time = frame_->planning_start_time();
      path_id = "";

      hold_on_nudge_count_ = 0;
      hold_on_cancle_count_ = 0;
      hold_on_nudge_obstacle_count_ = 0;
    }
  }

  UpdateLaneBorrowStatus(is_lane_borrow, nudge_obstacle_id, 
                         direction, lane_borrow_start_time, path_id);
  
  ADEBUG << "Finally, is in lane borrow: " 
         << (is_lane_borrow ? "TRUE; " : "FALSE; ")
         << "LaneBorrow Direction: " << LaneBorrowDirection(direction)
         << ", Nudge Obstacle: " << nudge_obstacle_id
         << "; Start time: " 
         << pnc::Time::NowInDateWithSec(lane_borrow_start_time); 

  ResetLateralShiftStatus(is_lane_borrow, direction);
  return true;
}

bool LaneBorrowDecider::UpdateADCState() {
  const ReferenceLine& reference_line =
      reference_line_info_->reference_line();
  const pnc::TrajectoryPoint& planning_start_point =
      frame_->planning_start_point();
  pnc::FrenetFramePoint adc_sl_info =
      reference_line.GetFrenetPoint(planning_start_point.path_point());
  adc_frenet_s_ = adc_sl_info.s();
  adc_frenet_l_ = adc_sl_info.l();
  adc_speed_ = planning_start_point.v();
  ADEBUG << "adc_frenet_s: " << adc_frenet_s_ 
         << ", adc_frenet_l: " << adc_frenet_l_
         << ", adc_speed: " << adc_speed_;

  pnc::PathPoint ego_pt;
  ego_pt.set_x(0.0); ego_pt.set_y(0.0); ego_pt.set_theta(0.0);
  auto ego_box = pnc::TruckHelper::TractorBox(ego_pt);
  SLBoundary ego_sl_boundary;
  reference_line.GetSLBoundary(ego_box, &ego_sl_boundary);
  ego_start_s_ = ego_sl_boundary.start_s();
  ego_end_s_ = ego_sl_boundary.end_s();

  // if (reference_line_info_->truck_state().trailer_state_valid()) {
  //   ADEBUG << "Trailer state is valid.";
  //   double tractor_heading =
  //       reference_line_info_->truck_state().tractor_state().heading();
  //   double trailer_heading =
  //       reference_line_info_->truck_state().trailer_state().heading();
  //   ADEBUG << "Trailer heading is " << trailer_heading 
  //          << ", Tractor_heading is "<< tractor_heading;
  //   if (std::fabs(trailer_heading - tractor_heading) > M_PI / 6.0) {
  //     AERROR << "Trailer and tractor heading error is too large.";
  //     return false;
  //   }
  // } else {
  //   ADEBUG << "Trailer state is invalid.";
  // }
  return true;
}

bool LaneBorrowDecider::IsNecessaryToBorrowLane(
    std::string* const nudge_obstacle_id,
    LaneBorrowStatus::LaneBorrowDirection* const direction) {
  if (internal_->planning_status().lane_change_status().status() == 
          LaneChangeStatus::LANE_CHANGE) {
    ADEBUG << "In LaneChange status, not to LaneBorrow.";
    return false;
  }

  if (!UpdateADCState()) {
    ADEBUG << "Failed to calculate ADC status, not to LaneBorrow.";
    return false;
  }

  if (IsSingleReferenceLine()) {
    ADEBUG << "Only single lane, not to LaneBorrow.";
    return false;
  }

  if (!IsEgoSpeedInRange()) {
    ADEBUG << "ego speed out of range, not to LaneBorrow.";
    return false;
  }
  
  Obstacle static_obstacle;
  if (!IsStaticObstacleFront(&static_obstacle)) {
    ADEBUG << "No static Obstacle in front, not to LaneBorrow.";
    return false;
  }

  if (IsSkipInFollowModel(static_obstacle)) {
    ADEBUG << "Static Obstacle " << static_obstacle.id() 
           << " is in front of Lead Vehicle, not to LaneBorrow.";
    return false;
  }

  if (IsBlockInEgoLane(static_obstacle)) {
    ADEBUG << "Ego lane block. not to LaneBorrow.";
    return false;
  }

  *direction = LaneBorrowDirection(static_obstacle);

  if (!HasReferenceLineInTargetDirection(static_obstacle, *direction)) {
    ADEBUG << "No lane in lane borrow direction, not to LaneBorrow.";
  
    if (task_config_.enable_lane_shift_reset()) {
      ReComputeLaneShift(*direction, static_obstacle);
    }

    return false;
  }

  if (task_config_.check_lane_marker() &&
      !IsLaneMarkingAllow(static_obstacle, *direction)) {
    ADEBUG << "Lane marker of Lane Borrow direction if not satisfed.";
    return false;
  }

  if (!IsLaneBorrowSafety(static_obstacle, *direction)) {
    ADEBUG << "Lane Borrow is not safy.";
    return false;
  }

  *nudge_obstacle_id = static_obstacle.id();
  return true;
}

void LaneBorrowDecider::ReComputeLaneShift(
    const LaneBorrowStatus::LaneBorrowDirection& direction,
    const Obstacle& obstacle) {
  if (direction == LaneBorrowStatus::NONE) {
    return;
  }

  const double lane_width = reference_line_info_->reference_line().lane_width() / 2.0;
  const double adc_width = pnc::TruckConfigProvider::GetConfig().tractor_config().width() / 2.0;

  ADEBUG << "Has no Lane to Borrow, To Shift.";

  // const auto& obj_sl_boundary = obstacle->sl_boundary();
  std::string obs_id = obstacle.id();
  double shift_dis = lane_width - adc_width - 0.05;

  constexpr double kLookForward = 10.0;
  double look_forward_s = ego_end_s_ + kLookForward;
  auto look_forward_pt = reference_line_info_->reference_line().GetReferencePoint(look_forward_s);
  pnc::Vec2d look_forward_vec(look_forward_pt.x(), look_forward_pt.y());
  pnc::SLPoint look_forward_sl_pt;
  double left_road_width = 5.0;
  double right_road_width = 5.0;
  double current_lane_width = lane_width;
  
  auto cur_lane_info_ptr = frame_->GetCurrentReferenceLineInfo();
  if (cur_lane_info_ptr != nullptr) {
    cur_lane_info_ptr->reference_line().XYToSL(look_forward_vec, &look_forward_sl_pt);
    cur_lane_info_ptr->reference_line().GetRoadWidth(look_forward_sl_pt.s(), &left_road_width, &right_road_width);
    current_lane_width = cur_lane_info_ptr->reference_line().lane_width() / 2.0;
  } else {
    AWARN << "cur_lane_info_ptr is nullptr in ReComputeLaneShift, use default values.";
    look_forward_sl_pt.set_l(0.0);
  }

  if (direction == LaneBorrowStatus::LEFT_BORROW) {
    if (IsADCInLeftMostLane() && std::fabs(look_forward_sl_pt.l()) < 2.0) {
      shift_dis = std::fmin(shift_dis, current_lane_width - look_forward_sl_pt.l() - adc_width - 0.2);
      shift_dis = std::fmin(shift_dis, left_road_width - look_forward_sl_pt.l() - adc_width - 0.5);
      shift_dis = std::fmax(shift_dis, 0.0);
    }    
    internal_->mutable_planning_status()
          ->mutable_lateral_shift_status()
              ->set_obstacle_id(obs_id);
    internal_->mutable_planning_status()
        ->mutable_lateral_shift_status()
            ->set_type(LateralShiftStatus::LEFT);
    internal_->mutable_planning_status()
        ->mutable_lateral_shift_status()
            ->set_distance_m(shift_dis);
  }

  if (direction == LaneBorrowStatus::RIGHT_BORROW) {
    if (IsADCInRightMostLane() && std::fabs(look_forward_sl_pt.l()) < 2.0) {
      shift_dis = std::fmin(shift_dis, current_lane_width + look_forward_sl_pt.l() - adc_width - 0.2);
      shift_dis = std::fmin(shift_dis, right_road_width + look_forward_sl_pt.l() - adc_width - 0.5);
      shift_dis = std::fmax(shift_dis, 0.0);
    }    
    internal_->mutable_planning_status()
          ->mutable_lateral_shift_status()
              ->set_obstacle_id(obs_id);
    internal_->mutable_planning_status()
        ->mutable_lateral_shift_status()
            ->set_type(LateralShiftStatus::RIGHT);
    internal_->mutable_planning_status()
        ->mutable_lateral_shift_status()
            ->set_distance_m(shift_dis);
  }
  ADEBUG << "Shift Distance: " << shift_dis << "m, LaneBorrowDirection: " << LaneBorrowDirection(direction);
}

bool LaneBorrowDecider::IsADCInLeftMostLane() const {
  if (frame_->GetCurrentReferenceLineInfo() != nullptr &&
      frame_->GetLeftReferenceLineInfo() == nullptr) {
    return true;
  }
  return false;
}

bool LaneBorrowDecider::IsADCInRightMostLane() const {
  if (frame_->GetCurrentReferenceLineInfo() != nullptr &&
      frame_->GetRightReferenceLineInfo() == nullptr) {
    return true;
  }
  return false;
}

bool LaneBorrowDecider::IsSingleReferenceLine() {
  return frame_->ReferenceLineInfoSize() == 1;
}

bool LaneBorrowDecider::IsEgoSpeedInRange() {
  return frame_->truck_state().tractor_state().linear_velocity() < 
      task_config_.lane_borrow_max_speed();
}

bool LaneBorrowDecider::IsStaticObstacleFront(
    Obstacle* const static_obstacle) {
  if (static_obstacle == nullptr) {
    return false;
  }

  std::string last_nudge_id = "";
  if (internal_->planning_status().has_lane_borrow_status() &&
      internal_->planning_status().lane_borrow_status().is_in_lane_borrow_scenario() &&
      internal_->planning_status().lane_borrow_status().has_front_static_obstacle_id()) {
    last_nudge_id = internal_->planning_status().lane_borrow_status().front_static_obstacle_id();
  }

  double front_check_distance = 
      std::fmax(adc_speed_ * task_config_.forward_check_time(), 
                task_config_.forward_check_min_distance());

  double lane_width_left = task_config_.default_lane_width() / 2.0;
  double lane_width_right = task_config_.default_lane_width() / 2.0;

  std::multimap<double, Obstacle> block_obstacles;
  ADEBUG << "obstacle size: " 
         << reference_line_info_->path_decision()->obstacles().
               Items().size();
  for (const auto* obstacle : 
           reference_line_info_->path_decision()->obstacles().Items()) {
    if (!IsStaticObstacle(*obstacle)) {
      ADEBUG << "Obstacle " << obstacle->id() << " is Not Static.";
      continue;
    }

    if (obstacle->is_occ()) {
      continue;
    }

    if (obstacle->is_occ() && obstacle->is_lead_vehicle()) {
      ADEBUG << "Obstacle " << obstacle->id() << " is Occ Obstacle of Lead Vehicle.";
      continue;
    }

    const auto& obj_sl_boundary = obstacle->sl_boundary();

    if (obj_sl_boundary.end_s() < adc_frenet_s_) {
      ADEBUG << "Obstacle " << obstacle->id() << " is back of ADC.";
      continue;
    } else if (obj_sl_boundary.start_s() > adc_frenet_s_ + front_check_distance) {
      ADEBUG << "Obstacle " << obstacle->id() << " is not in front check range.";
      continue;
    }

    if (obj_sl_boundary.end_s() < ego_end_s_ + 2.0 &&
        obstacle->id() != last_nudge_id) {
      continue;
    }

    double mid_s = (obj_sl_boundary.start_s() + obj_sl_boundary.end_s()) / 2.0;
    if (!reference_line_info_->reference_line().GetLaneWidth(
            mid_s, &lane_width_left, &lane_width_right)) {
      AWARN << "Failed to get lane width at s (" << mid_s << "). Use default lane width.";
      lane_width_left = task_config_.default_lane_width() / 2.0;
      lane_width_right = task_config_.default_lane_width() / 2.0;
    }

    if (obj_sl_boundary.end_l() < 
         -lane_width_right - task_config_.safe_distance_of_pass_obstacle()) {
      ADEBUG << "Obstacle " << obstacle->id() << " is far away right lane marking.";
      continue;
    } else if (obj_sl_boundary.start_l() > 
        lane_width_left + task_config_.safe_distance_of_pass_obstacle()) {
      ADEBUG << "Obstacle " << obstacle->id() << " is far away left lane marking.";
      continue;
    } else if (obj_sl_boundary.start_l() * obj_sl_boundary.end_l() < pnc::kMathEpsilon) {
      ADEBUG << "Obstacle " << obstacle->id() << " is cross reference line.";
      continue;
    } else if (obj_sl_boundary.start_l() < 0.0 &&
               obj_sl_boundary.end_l() > 
                 -lane_width_right + task_config_.pass_obstacle_max_invade_to_nudge()) {
      ADEBUG << "Obstacle " << obstacle->id() << " is in the right, but invade too much.";
      continue;
    } else if (obj_sl_boundary.end_l() > 0 &&
               obj_sl_boundary.start_l() < 
                 lane_width_left - task_config_.pass_obstacle_max_invade_to_nudge()) {
      ADEBUG << "Obstacle " << obstacle->id() << " is in the left, but invade too much.";
      continue;
    }
    ADEBUG << "Obstacle " << obstacle->id() << " is candidate.";
    block_obstacles.insert(std::pair<double, Obstacle>(obj_sl_boundary.start_s(), *obstacle));
  }

  if (block_obstacles.empty()) {
    *static_obstacle = Obstacle();
    return false;
  }

  if (block_obstacles.size() == 1) {
    *static_obstacle = block_obstacles.begin()->second;
    return true;
  } else {
    Obstacle first_obstacle = block_obstacles.begin()->second;
    auto itr = block_obstacles.begin();
    Obstacle second_obstacle = (++itr)->second;
    
    if (first_obstacle.sl_boundary().start_l() > pnc::kMathEpsilon &&
        second_obstacle.sl_boundary().start_l() > pnc::kMathEpsilon &&
        second_obstacle.sl_boundary().start_s() - first_obstacle.sl_boundary().start_s() < 
          task_config_.adjacent_obstacle_threshold()) {
      if (first_obstacle.sl_boundary().start_l() < second_obstacle.sl_boundary().start_l()) {
        *static_obstacle = first_obstacle;
      } else {
        *static_obstacle = second_obstacle;
      }
      return true;
    }

    if (first_obstacle.sl_boundary().end_l() < pnc::kMathEpsilon &&
        second_obstacle.sl_boundary().end_l() < pnc::kMathEpsilon &&
        second_obstacle.sl_boundary().start_s() - first_obstacle.sl_boundary().start_s() < 
          task_config_.adjacent_obstacle_threshold()) {
      if (first_obstacle.sl_boundary().end_l() > second_obstacle.sl_boundary().end_l()) {
        *static_obstacle = first_obstacle;
      } else {
        *static_obstacle = second_obstacle;
      }
      return true;
    }
    
    // if the first and second obstacle are on the both sides of the lane
    // Filter through the following security checks

    *static_obstacle = block_obstacles.begin()->second;
    return true;
  }
}

bool LaneBorrowDecider::IsSkipInFollowModel(
    const Obstacle& obstacle) {
  auto stage_type = internal_->planning_status().scenario_status().stage_type();
  if (stage_type == pnc::StageType::PLATOON_FOLLOW_STAGE) {
    if (LeadVehicle::Instance()->is_valided()) {
      auto* lv_ptr = LeadVehicle::Instance()->obstacle_ptr().get();
      double lv_x = lv_ptr->perception_obstacle().position().x();
      double obs_x = obstacle.perception_obstacle().position().x();
      if (obs_x + obstacle.perception_obstacle().length() / 2.0 > 
          lv_x - lv_ptr->perception_obstacle().length() / 2.0 - 0.5) {
        return true;
      }
    }
  } else if (stage_type == pnc::StageType::VEHICLE_FOLLOW_STAGE) {
    if (TargetVehicle::Instance()->has_target_vehicle()) {
      const Obstacle* lv_ptr = TargetVehicle::Instance()->target_vehicle_obstacle();
      double lv_x = lv_ptr->perception_obstacle().position().x();
      double obs_x = obstacle.perception_obstacle().position().x();
      if (obs_x  + obstacle.perception_obstacle().length() / 2.0 > 
          lv_x - lv_ptr->perception_obstacle().length() / 2.0 - 0.5) {
        return true;
      }
    }
  } 
  return false;
}

LaneBorrowStatus::LaneBorrowDirection
LaneBorrowDecider::LaneBorrowDirection(const Obstacle& obstacle) {
  if (obstacle.sl_boundary().start_l() > pnc::kMathEpsilon) {
    ADEBUG << "RIGHT_BORROW need.";
    return LaneBorrowStatus::RIGHT_BORROW;
  } else if (obstacle.sl_boundary().end_l() < pnc::kMathEpsilon) {
    ADEBUG << "LEFT_BORROW need.";
    return LaneBorrowStatus::LEFT_BORROW;
  } else {
    ADEBUG << "LANE_BORROW: NONE need.";
    return LaneBorrowStatus::NONE;
  }
}

bool LaneBorrowDecider::HasReferenceLineInTargetDirection(
    const Obstacle& obstacle,
    const LaneBorrowStatus::LaneBorrowDirection& direction) {
  if (direction == LaneBorrowStatus::LEFT_BORROW) {
    auto left_reference_line_info = frame_->GetLeftReferenceLineInfo();
    if (left_reference_line_info == nullptr) {
      ADEBUG << "Not has left lane.";
      return false;
    }

    std::string ego_lane_id = reference_line_info_->path_id();
    std::string left_lane_id = left_reference_line_info->path_id();
    if (!RoadTopologyHelper::Instance()->IsOverlap(ego_lane_id, left_lane_id)) {
      return true;
    } else {
      double s = (obstacle.sl_boundary().start_s() + obstacle.sl_boundary().end_s()) / 2.0;
      std::vector<std::string> overlap_lane_ids =
          RoadTopologyHelper::Instance()->GetOverlapLaneIds(ego_lane_id, s);
      for (const auto& lane_id : overlap_lane_ids) {
        if (lane_id == left_lane_id ||
            RoadTopologyHelper::Instance()->OverlapType(ego_lane_id, left_lane_id) 
                == OverlapInfo::Type::KMerge) {
          ADEBUG << "ego lane and left lane merge.";
          return false;
        }
      }
      return true;
    }
  }

  if (direction == LaneBorrowStatus::RIGHT_BORROW) {
    auto right_reference_line_info = frame_->GetRightReferenceLineInfo();
    if (right_reference_line_info == nullptr) {
      ADEBUG << "Not has right lane.";
      return false;
    }

    std::string ego_lane_id = reference_line_info_->path_id();
    std::string right_lane_id = right_reference_line_info->path_id();
    if (!RoadTopologyHelper::Instance()->IsOverlap(ego_lane_id, right_lane_id)) {
      return true;
    } else {
      double s = (obstacle.sl_boundary().start_s() + obstacle.sl_boundary().end_s()) / 2.0;
      std::vector<std::string> overlap_lane_ids =
          RoadTopologyHelper::Instance()->GetOverlapLaneIds(ego_lane_id, s);
      for (const auto& lane_id : overlap_lane_ids) {
        if (lane_id == right_lane_id ||
            RoadTopologyHelper::Instance()->OverlapType(ego_lane_id, right_lane_id) 
                == OverlapInfo::Type::KMerge) {
          ADEBUG << "ego lane and right lane merge.";
          return false;
        }
      }
      return true;
    }
  }

  return false;
}


bool LaneBorrowDecider::IsLaneMarkingAllow(
    const Obstacle& obstacle,
    const LaneBorrowStatus::LaneBorrowDirection& direction) {
  double s = (obstacle.sl_boundary().start_s() + 
              obstacle.sl_boundary().end_s()) / 2.0;
  pnc::LaneMarkingType left_lane_marker, right_lane_marker;
  if (!reference_line_info_->reference_line().GetLaneMarkingType(
        s, &left_lane_marker, &right_lane_marker)) {
    ADEBUG << "Can not get lane marking type.";
    return false;
  }

  if (direction == LaneBorrowStatus::LEFT_BORROW) {
    if (left_lane_marker == pnc::LaneMarkingType::LBR_MARKING_NONE ||
        left_lane_marker == pnc::LaneMarkingType::LBR_MARKING_SINGLE_DASHED_LINE ||
        left_lane_marker == pnc::LaneMarkingType::LBR_MARKING_LEFT_SOLID_LINE_RIGHT_DASHED_LINE ||
        left_lane_marker == pnc::LaneMarkingType::LBR_MARKING_DOUBLE_WHITE_DOUBLE_YELLOW_DASHED_LINE ||
        left_lane_marker == pnc::LaneMarkingType::LBR_MARKING_DOUBLE_DASHED_LINE) {
      return true;
    } else {
      ADEBUG << "left lane marker Solid.";
      return false;
    }
  }

  if (direction == LaneBorrowStatus::RIGHT_BORROW) {
    if (right_lane_marker == pnc::LaneMarkingType::LBR_MARKING_NONE ||
        right_lane_marker == pnc::LaneMarkingType::LBR_MARKING_SINGLE_DASHED_LINE ||
        right_lane_marker == pnc::LaneMarkingType::LBR_MARKING_RIGHT_SOLID_LINE_LEFT_DASHED_LINE ||
        right_lane_marker == pnc::LaneMarkingType::LBR_MARKING_DOUBLE_WHITE_DOUBLE_YELLOW_DASHED_LINE ||
        right_lane_marker == pnc::LaneMarkingType::LBR_MARKING_DOUBLE_DASHED_LINE) {
      return true;
    } else {
      ADEBUG << "right lane marker Solid.";
      return false;
    }
  }

  return false;
}

bool LaneBorrowDecider::IsBlockInEgoLane(const Obstacle& obstacle) {
  double obstacle_s = (obstacle.sl_boundary().start_s() + 
                       obstacle.sl_boundary().end_s()) / 2.0;
  double front_check_distance = obstacle_s + 
       task_config_.ego_lane_check_distance_front_nudge_obstacle();

  for (const auto* itr : reference_line_info_->path_decision()->obstacles().Items()) {
    if (itr->id() == obstacle.id()) {
      continue;
    }

    if (!IsStaticObstacle(*itr)) {
      continue;
    }

    const auto& obj_sl_boundary = itr->sl_boundary();

    if (obj_sl_boundary.end_s() < adc_frenet_s_) {
      ADEBUG << "Obstacle " << itr->id() << " is back of ADC.";
      continue;
    } else if (obj_sl_boundary.start_s() > front_check_distance) {
      ADEBUG << "Obstacle " << itr->id() << " is out of front check range.";
      continue;
    }

    if (obj_sl_boundary.start_l() * obj_sl_boundary.end_l() < pnc::kMathEpsilon) {
      ADEBUG << "There is block obstalce " << itr->id() << " cross ego lane in front";
      return true;
    } else {
      double lane_width_left = task_config_.default_lane_width() / 2.0;
      double lane_width_right = task_config_.default_lane_width() / 2.0;
      double mid_s = (obj_sl_boundary.start_s() + obj_sl_boundary.end_s()) / 2.0;
      if (!reference_line_info_->reference_line().GetLaneWidth(
            mid_s, &lane_width_left, &lane_width_right)) {
        AWARN << "Failed to get ego lane width at s (" 
              << mid_s << "). Use default lane width.";
        lane_width_left = task_config_.default_lane_width() / 2.0;
        lane_width_right = task_config_.default_lane_width() / 2.0;
      }
      constexpr double kLBuffer = 0.2;
      if (obj_sl_boundary.start_l() < 0.0 &&
          obj_sl_boundary.end_l() > 
            -lane_width_right + task_config_.pass_obstacle_max_invade_to_nudge() + kLBuffer) {
        ADEBUG << "Obstacle " << itr->id() 
               << " is in the right, but invade too much. Block ego lane.";
        return true;
      } else if (obj_sl_boundary.end_l() > 0.0 &&
                 obj_sl_boundary.start_l() < 
                   lane_width_left - task_config_.pass_obstacle_max_invade_to_nudge() - kLBuffer) {
        ADEBUG << "Obstacle " << itr->id() 
               << " is in the left, but invade too much. Block ego lane.";
        return true;
      }
    }

  }
  return false;
}

bool LaneBorrowDecider::IsLaneBorrowSafety(
    const Obstacle& obstacle,
    const LaneBorrowStatus::LaneBorrowDirection& direction) {
  std::shared_ptr<ReferenceLineInfo> target_ref_line_info;
  if (direction == LaneBorrowStatus::LEFT_BORROW) {
    target_ref_line_info = frame_->GetLeftReferenceLineInfo();
  } else if (direction == LaneBorrowStatus::RIGHT_BORROW) {
    target_ref_line_info = frame_->GetRightReferenceLineInfo();
  } else {
    return false;
  }

  if (target_ref_line_info == nullptr) {
    ADEBUG << "LaneBorrow Direction has no Lane.";
    return false;
  }

  if (!IsBackSpaceSafety(target_ref_line_info)) {
    ADEBUG << "Back of Lane Borrow direction is not safe.";
    return false;
  }

  if (IsLaneBorrowDirectionBlock(obstacle, target_ref_line_info, direction)) {
    ADEBUG << "Front of Lane Borrow direction is block.";
    return false;
  }
  return true;
}

bool LaneBorrowDecider::IsBackSpaceSafety(
    const std::shared_ptr<ReferenceLineInfo>& reference_line_info) {

  pnc::Vec2d truck_xy{frame_->planning_start_point().path_point().x(),
                      frame_->planning_start_point().path_point().y()};
  pnc::SLPoint truck_sl;
  reference_line_info->reference_line().XYToSL(truck_xy, &truck_sl);
  
  double min_distance = std::numeric_limits<double>::max();
  Obstacle* closet_obstacle_ptr = nullptr;
  for (const auto* iter : frame_->obstacles()) { 
    Obstacle* obstacle_ptr =
        reference_line_info->path_decision()->Find(iter->id());
    if (obstacle_ptr) {
      const auto& obj_sl_boundary = obstacle_ptr->sl_boundary();
      if (reference_line_info->reference_line().IsOnLane(obj_sl_boundary, 0.3)) {
        pnc::SLPoint obstacle_sl;
        pnc::Vec2d obstacle_xy{iter->perception_obstacle().position().x(),
                               iter->perception_obstacle().position().y()};
        reference_line_info->reference_line().XYToSL(obstacle_xy, &obstacle_sl);

        if (obstacle_sl.s() < truck_sl.s()) {
          double distance = truck_sl.s() - obstacle_sl.s();
          if (min_distance > distance) {
            min_distance = distance;
            closet_obstacle_ptr = obstacle_ptr;
          }
        }
      }
    }
  }

  if (closet_obstacle_ptr == nullptr) {
    return true;
  }

  if (closet_obstacle_ptr->is_static()) {
    return true;
  }

  double ego_speed =
      frame_->truck_state().tractor_state().linear_velocity();
  double judge_speed =
      std::max(0.0, std::min(ego_speed, closet_obstacle_ptr->speed()));
  double speed_diff = ego_speed - closet_obstacle_ptr->speed();
  double time_headway = task_config_.space_time_headway();
  double min_safe_dist = task_config_.space_min_safe_dist();
  double predicted_time = task_config_.space_predicted_time();
  double distance_threshold =
      judge_speed * time_headway + min_safe_dist - speed_diff * predicted_time;
  distance_threshold = std::max(distance_threshold, min_safe_dist);
  if (min_distance < min_safe_dist || min_distance < distance_threshold) {
    return false;
  } else {
    return true;
  }
}

bool LaneBorrowDecider::IsLaneBorrowDirectionBlock(
    const Obstacle& obstacle,
    const std::shared_ptr<ReferenceLineInfo>& reference_line_info,
    const LaneBorrowStatus::LaneBorrowDirection& direction) {
  double obstacle_s = -100;
  for (const auto* iter : frame_->obstacles()) {
    if (iter->id() == obstacle.id()) {
      Obstacle* obstacle_ptr = reference_line_info->path_decision()->Find(iter->id());
      if (obstacle_ptr == nullptr) {
        return false;
      }
      obstacle_s = (obstacle_ptr->sl_boundary().start_s() + 
          obstacle_ptr->sl_boundary().end_s()) / 2.0;
      break;
    }
  }
  
  double front_check_distance = obstacle_s + 
      task_config_.front_check_distance_lane_borrow_direction();
  double back_check_distance = obstacle_s - 
      task_config_.back_check_distance_lane_borrow_direction();

  for (const auto* iter : reference_line_info->path_decision()->obstacles().Items()) {
    if (iter->id() == obstacle.id()) {
      continue;
    }

    if (!IsStaticObstacle(*iter)) {
      continue;
    }

    const auto& obj_sl_boundary = iter->sl_boundary();

    if (obj_sl_boundary.end_s() < back_check_distance) {
      ADEBUG << "Obstacle " << iter->id() 
             << " in LaneBorrow Lane is back of Nudge Obstacle.";
      continue;
    } else if (obj_sl_boundary.start_s() > front_check_distance) {
      ADEBUG << "Obstacle " << iter->id() 
             << " in LaneBorrow Lane is not in front check range.";
      continue;
    }

    if (obj_sl_boundary.start_l() * obj_sl_boundary.end_l() < pnc::kMathEpsilon) {
      ADEBUG << "There is block obstalce " << iter->id() 
             << " cross LaneBorrow lane in front of Lane Borrow Direction.";
      return true;
    } 
    
    double lane_width_left = task_config_.default_lane_width() / 2.0;
    double lane_width_right = task_config_.default_lane_width() / 2.0;
    double mid_s = (obj_sl_boundary.start_s() + obj_sl_boundary.end_s()) / 2.0;
    if (!reference_line_info->reference_line().GetLaneWidth(
            mid_s, &lane_width_left, &lane_width_right)) {
      AWARN << "Failed to get lane width at s (" 
            << mid_s << "). Use default lane width.";
      lane_width_left = task_config_.default_lane_width() / 2.0;
      lane_width_right = task_config_.default_lane_width() / 2.0;
    }

    if (direction == LaneBorrowStatus::LEFT_BORROW &&
        ((0.2 > obj_sl_boundary.start_l() && obj_sl_boundary.start_l() > -lane_width_right - 1.0) ||
        (0.2 > obj_sl_boundary.end_l()) && obj_sl_boundary.end_l() > -lane_width_right - 1.0)) {
      ADEBUG << "There is block obstalce " << iter->id() 
             << " in LaneBorrow lane near cerrent lane.";
      return true;
    } 

    if (direction == LaneBorrowStatus::RIGHT_BORROW &&
        ((-0.2 < obj_sl_boundary.start_l() && obj_sl_boundary.start_l() < lane_width_left + 1.0) ||
        (-0.2 < obj_sl_boundary.end_l()) && obj_sl_boundary.end_l() < lane_width_left + 1.0)) {
      ADEBUG << "There is block obstalce " << iter->id() 
             << " in LaneBorrow lane near cerrent lane.";
      return true;
    } 
  }
  return false;
}

bool LaneBorrowDecider::IsLaneBorrowTimeOut() {
  bool res = frame_->planning_start_time() - 
                 internal_->planning_status().lane_borrow_status().
                    lane_borrow_start_time() > 
                     task_config_.max_lane_borrow_time();
  ADEBUG << (res ? "Lane Borrow TimeOut!" : "Lane Borrow Not Timeout.");
  return res;
}

void LaneBorrowDecider::UpdateLaneBorrowStatus(
    const bool is_lane_borrow,
    const std::string& nudge_obstacle_id,
    const LaneBorrowStatus::LaneBorrowDirection& direction,
    const double lane_borrow_start_time,
    const std::string& path_id) {
  internal_->mutable_planning_status()
      ->mutable_lane_borrow_status()->set_is_in_lane_borrow_scenario(is_lane_borrow);
  internal_->mutable_planning_status()
      ->mutable_lane_borrow_status()->set_front_static_obstacle_id(nudge_obstacle_id);
  internal_->mutable_planning_status()
      ->mutable_lane_borrow_status()->set_side_pass_direction(direction);
  internal_->mutable_planning_status()
      ->mutable_lane_borrow_status()->set_lane_borrow_start_time(
          lane_borrow_start_time);
  internal_->mutable_planning_status()
      ->mutable_lane_borrow_status()->set_path_id(path_id);
}

void LaneBorrowDecider::Arbitration(
    bool* const is_lane_borrow,
    std::string* const nudge_obstacle_id,
    LaneBorrowStatus::LaneBorrowDirection* const direction,
    double* const lane_borrow_start_time,
    std::string* const path_id) {

  bool is_lane_borrow_last = internal_->planning_status().
      lane_borrow_status().is_in_lane_borrow_scenario();
  std::string nudge_obstacle_id_last = internal_->planning_status().
      lane_borrow_status().front_static_obstacle_id();
  LaneBorrowStatus::LaneBorrowDirection direction_last = 
      internal_->planning_status().lane_borrow_status().side_pass_direction();
  double lane_borrow_start_time_last = 
      internal_->planning_status().lane_borrow_status().lane_borrow_start_time();
  
  ADEBUG << "Last Frame, is in lane borrow: " 
         << (is_lane_borrow_last ? "TRUE; " : "FALSE; ")
         << "LaneBorrow Direction: " << LaneBorrowDirection(direction_last)
         << ", Nudge Obstacle: " << nudge_obstacle_id_last
         << "; Start time: " << pnc::Time::NowInDateWithSec(lane_borrow_start_time_last);

  if (is_lane_borrow_last == false && *is_lane_borrow == true) {
    ++hold_on_nudge_count_;
    hold_on_cancle_count_ = 0;
    hold_on_nudge_obstacle_count_ = 0;
    ADEBUG << "++hold_on_nudge_count_: " << hold_on_nudge_count_;
    if (hold_on_nudge_count_ < task_config_.hold_on_nudge_count()) {
      ADEBUG << "Still Not Lane Borrow";
      *is_lane_borrow = false;
      *nudge_obstacle_id = "";
      *direction = LaneBorrowStatus::NONE;
      *lane_borrow_start_time = frame_->planning_start_time();
      *path_id = "";
      return;
    }
    ADEBUG << "Come In Lane Borrow";
    hold_on_nudge_count_ = 0;
    *lane_borrow_start_time = frame_->planning_start_time();
    *path_id = reference_line_info_->path_id();
    return;
  }

  if (is_lane_borrow_last == true && *is_lane_borrow == true) {
    hold_on_nudge_count_ = 0;
    hold_on_cancle_count_ = 0;

    if (nudge_obstacle_id_last != *nudge_obstacle_id) {
      ADEBUG << "Nudge Obstcle ID change.";
      ++hold_on_nudge_obstacle_count_;
      ADEBUG << "++hold_on_nudge_obstacle_count_: " << hold_on_nudge_obstacle_count_;
      if (hold_on_nudge_obstacle_count_ < task_config_.hold_on_nudge_obstacle_count()) {
        ADEBUG << "Still Nudge of Last Obstalce.";
        *is_lane_borrow = true;
        if (ObstacleLive(nudge_obstacle_id_last)) {
          *nudge_obstacle_id = nudge_obstacle_id_last;
        }
        *direction = direction_last;
        *lane_borrow_start_time = internal_->planning_status().
            lane_borrow_status().lane_borrow_start_time();
        *path_id = internal_->planning_status().lane_borrow_status().path_id();
        return;
      }

      *is_lane_borrow = true;
      *lane_borrow_start_time = frame_->planning_start_time();
      *path_id = reference_line_info_->path_id();
      return;
    } else {
      ADEBUG << "Nudge Obstacle is the same.";
      hold_on_nudge_obstacle_count_ = 0;
      *lane_borrow_start_time = lane_borrow_start_time_last;
      *path_id = internal_->planning_status().lane_borrow_status().path_id();
      return;
    }
  }

  if (is_lane_borrow_last == true && *is_lane_borrow == false) {
    ++hold_on_cancle_count_;
    hold_on_nudge_count_ = 0;
    hold_on_nudge_obstacle_count_ = 0;
    ADEBUG << "++hold_on_cancle_count_: " << hold_on_cancle_count_;

    if (hold_on_cancle_count_ < task_config_.hold_on_cancle_count()) {
      ADEBUG << "Still in LaneBorrow.";
      *is_lane_borrow = true;
      *nudge_obstacle_id = nudge_obstacle_id_last;
      *direction = direction_last;
      *lane_borrow_start_time = internal_->planning_status().
          lane_borrow_status().lane_borrow_start_time();
      *path_id = internal_->planning_status().lane_borrow_status().path_id();
      return;
    }
    ADEBUG << "Cancle LaneBorrow";
    hold_on_cancle_count_ = 0;
    *is_lane_borrow = false;
    *lane_borrow_start_time = frame_->planning_start_time();
    *path_id = "";
    return;
  }  
}

bool LaneBorrowDecider::ObstacleLive(const std::string& id) {
  for (const auto* iter : reference_line_info_->path_decision()->obstacles().Items()) {
    if (iter->id() == id) {
      return true;
    }
  }
  return false;
}

void LaneBorrowDecider::ResetLateralShiftStatus(
    const bool is_lane_borrow,
    const LaneBorrowStatus::LaneBorrowDirection& direction) {
  if (is_lane_borrow &&
      direction != LaneBorrowStatus::NONE &&
      internal_->planning_status().lateral_shift_status().type() 
        != LateralShiftStatus::NONE) {
    if (direction == LaneBorrowStatus::LEFT_BORROW &&
        internal_->planning_status().lateral_shift_status().type() 
          != LateralShiftStatus::LEFT) {
      internal_->mutable_planning_status()
          ->mutable_lateral_shift_status()
              ->set_obstacle_id("");
      internal_->mutable_planning_status()
          ->mutable_lateral_shift_status()
              ->set_type(LateralShiftStatus::NONE);
      internal_->mutable_planning_status()
          ->mutable_lateral_shift_status()
              ->set_distance_m(0.0);
    }

    if (direction == LaneBorrowStatus::RIGHT_BORROW &&
        internal_->planning_status().lateral_shift_status().type() 
          != LateralShiftStatus::RIGHT) {
      internal_->mutable_planning_status()
          ->mutable_lateral_shift_status()
              ->set_obstacle_id("");
      internal_->mutable_planning_status()
          ->mutable_lateral_shift_status()
              ->set_type(LateralShiftStatus::NONE);
      internal_->mutable_planning_status()
          ->mutable_lateral_shift_status()
              ->set_distance_m(0.0);
    }
  }
}

std::string LaneBorrowDecider::LaneBorrowDirection(
    const LaneBorrowStatus::LaneBorrowDirection& direction) {
  if (direction == LaneBorrowStatus::RIGHT_BORROW) {
    return "RIGHT_BORROW";
  } else if (direction == LaneBorrowStatus::LEFT_BORROW) {
    return "LEFT_BORROW";
  } else {
    return "NONE";
  }
}

bool LaneBorrowDecider::IsLaneChangeStatus() {
  bool res = internal_->planning_status().lane_change_status().status() == 
      LaneChangeStatus::LANE_CHANGE;
  ADEBUG << (res ? "Is in LaneChange." : "Is Not in LaneChange.");
  return res;
}

bool LaneBorrowDecider::IsLaneBorrowPathIDChange() {
  bool res = internal_->planning_status().lane_borrow_status().path_id() != 
      reference_line_info_->path_id();
  ADEBUG << (res ? "LaneBorrow path id changes." : "LaneBorrow path id not changes.");
  // return res;
  //TODO(mpt): Ego lane id changes.
  return false;
}

}  // namespace planning
}  // namespace deepway