/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/deciders/lateral_shift_decider/lateral_shift_decider.h"

#include "common/logger/logger.h"
#include "common/math/math_utils.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/truck_state/truck_state_provider.h"
#include "planning_task_config.pb.h"

namespace deepway {
namespace planning {

LateralShiftDecider::LateralShiftDecider(
    const pnc::TaskConfig& config,
    const std::shared_ptr<PlanningInternal>& internal)
    : Task(config, internal) {
  task_config_ = config_.lateral_shift_decider_config();
}

void LateralShiftDecider::Init(const pnc::TaskConfig& config) {
  config_ = config;
  task_config_ = config_.lateral_shift_decider_config();
}

void LateralShiftDecider::Reset() {}

bool LateralShiftDecider::Process(
    std::shared_ptr<ReferenceLineInfo> const reference_line_info,
    Frame* const frame) {
  if (!task_config_.enabled()) {
    ADEBUG << "Lateral Shift is Disabled.";
    UpdateLateralShiftStatus("", LateralShiftStatus::NONE, 0.0);
    return true;
  }

  if (frame == nullptr) {
    ADEBUG << "frame is null.";
    UpdateLateralShiftStatus("", LateralShiftStatus::NONE, 0.0);
    return false;
  }

  if (reference_line_info == nullptr) {
    ADEBUG << "reference_line_info is null.";
    UpdateLateralShiftStatus("", LateralShiftStatus::NONE, 0.0);
    return false;
  }

  Task::Process(reference_line_info, frame);

  // 1. Status checks
  if (!internal_->planning_status().has_lateral_shift_status()) {
    ADEBUG << "First run. There is no lateral_shift_status.";
    UpdateLateralShiftStatus("", LateralShiftStatus::NONE, 0.0);
  }
  auto lane_change_status = internal_->planning_status().lane_change_status();

  if (lane_change_status.status() == LaneChangeStatus::LANE_CHANGE) {
    AINFO << "Lane Changing. Can not Shift.";
    UpdateLateralShiftStatus("", LateralShiftStatus::NONE, 0.0);
    return true;
  }

  if (reference_line_info->is_change_lane()) {
    AINFO << "Reference lane is not current lane.";
    UpdateLateralShiftStatus("", LateralShiftStatus::NONE, 0.0);
    return true;
  }

  // 2. Update Adc state
  if (!UpdateADCState(*reference_line_info, *frame)) {
    AERROR << "Failed to update ADC state.";
    UpdateLateralShiftStatus("", LateralShiftStatus::NONE, 0.0);
    return true;
  }

  // if (IsADCInRightTurn()) {
  //   AINFO << "In Right turn. Not Lateral Shift.";
  //   UpdateLateralShiftStatus("", LateralShiftStatus::NONE, 0.0);
  //   return true;
  // }
  
  //TODO(mpt): The ego car is out of current lane, the car should shift.
  // if (IsOutOfLane(*reference_line_info)) {
  //   AINFO << "Ego Box is out of current lane.";
  //   UpdateLateralShiftStatus("", LateralShiftStatus::NONE, 0.0);
  //   return true;    
  // }

  // 3. Go through every obstacle and preprocess it.
  double left_distance_to_boundary = std::numeric_limits<double>::max();
  double right_distance_to_boundary = std::numeric_limits<double>::max();
  GetDistanceBetweenObstacleToBoundary(*reference_line_info,
                                       &left_distance_to_boundary,
                                       &right_distance_to_boundary);

  // 4. Calculate left and right shift distances
  double left_candidate_shift_distance = CalculateShiftDistances(
      LateralShiftStatus::RIGHT, left_distance_to_boundary);
  double right_candidate_shift_distance = CalculateShiftDistances(
      LateralShiftStatus::LEFT, right_distance_to_boundary);
  ADEBUG << "left_candidate_shift_distance = " 
         << left_candidate_shift_distance
         << ", right_candidate_shift_distance = "
         << right_candidate_shift_distance;

  // 5. Select shift direction
  LateralShiftStatus::Type candidate_type = LateralShiftStatus::NONE;
  double candidate_shift_distance = 0.0;

  SelectShiftDirection(left_candidate_shift_distance,
                       right_candidate_shift_distance, 
                       &candidate_type,
                       &candidate_shift_distance);

  ADEBUG << " Current Frame shift direction: " << LateralShiftDirection(candidate_type)
         << ", shift distance: " << candidate_shift_distance;
  ADEBUG << "Before ShiftArbitration (Last Frame) shift direction: "
         << LateralShiftDirection(internal_->planning_status().lateral_shift_status().type())
         << ", shift distance: "
         << internal_->planning_status().lateral_shift_status().distance_m();
  // 7.Update status
  ShiftArbitration(candidate_type, candidate_shift_distance);
  AINFO << "After ShiftArbitration shift direction: "
        << LateralShiftDirection(internal_->planning_status().lateral_shift_status().type())
        << ", shift distance: "
        << internal_->planning_status().lateral_shift_status().distance_m();
  return true;
}

void LateralShiftDecider::ShiftArbitration(
    const LateralShiftStatus::Type& candidate_type,
    const double candidate_shift_distance) {
  auto lateral_shift_status =
      internal_->planning_status().lateral_shift_status();
  if (lateral_shift_status.type() == LateralShiftStatus::NONE &&
      candidate_type == LateralShiftStatus::NONE) {
    ADEBUG << "Current Shift Direction and Last are None";
    safe_count_ = 0;
    hold_on_direction_count_ = 0;
    hold_on_distance_count_ = 0;
    warnning_count_ = 0;
    UpdateLateralShiftStatus("", LateralShiftStatus::NONE, 0.0);
    return;
  } else if (lateral_shift_status.type() == LateralShiftStatus::NONE &&
             candidate_type != LateralShiftStatus::NONE) {
    safe_count_ = 0;
    hold_on_direction_count_ = 0;
    hold_on_distance_count_ = 0;
    ++warnning_count_;
    ADEBUG << "Last Shift Direction is None, but Current is "
           << LateralShiftDirection(candidate_type) 
           << ", warnning_count_ : " << warnning_count_;
    if (warnning_count_ > task_config_.warnning_count()) {
      UpdateLateralShiftStatus(target_id_, candidate_type, candidate_shift_distance);
      ADEBUG << "New target obstacle appers, shift distance("
             << candidate_shift_distance << "), shift direction("
             << LateralShiftDirection(candidate_type) << ")";
      warnning_count_ = 0;
    } else {
      // reset target id
      target_id_ = "";
    }
    return;
  } else if (lateral_shift_status.type() != LateralShiftStatus::NONE &&
             candidate_type == LateralShiftStatus::NONE) {
    hold_on_direction_count_ = 0;
    hold_on_distance_count_ = 0;
    warnning_count_ = 0;
    ++safe_count_;
    ADEBUG << "Last Shift Direction is "
           << LateralShiftDirection(lateral_shift_status.type())
           << ", but current is None. safe_count_ : " << safe_count_;
    ADEBUG << "target_obstacle disappers, safe_count " << safe_count_;
    if (safe_count_ > task_config_.safe_count()) {
      UpdateLateralShiftStatus("", LateralShiftStatus::NONE, 0.0);
      ADEBUG << "Disable lateral shift.";
      safe_count_ = 0;
    }
    return;
  } else {
    ADEBUG << "Last Shift Direction is " 
           << LateralShiftDirection(lateral_shift_status.type())
           << ", Current Shift Direction is " 
           << LateralShiftDirection(candidate_type);
    safe_count_ = 0;
    warnning_count_ = 0;
    if (candidate_type != lateral_shift_status.type()) {
      hold_on_distance_count_ = 0;
      ++hold_on_direction_count_;
      ADEBUG << "Shift direction changed, counting ... "
             << hold_on_direction_count_;
      if (hold_on_direction_count_ > task_config_.hold_on_direction_count()) {
        ADEBUG << "Change shift direction.";
        UpdateLateralShiftStatus(target_id_, candidate_type, candidate_shift_distance);
        hold_on_direction_count_ = 0;
      }
      return;
    }

    if (candidate_shift_distance > lateral_shift_status.distance_m()) {
      hold_on_direction_count_ = 0;
      ++hold_on_distance_count_;
      ADEBUG << "Shift distance changes from "
             << lateral_shift_status.distance_m() << " to "
             << candidate_shift_distance << ", counting ... "
             << hold_on_distance_count_;
      if (hold_on_distance_count_ > task_config_.hold_on_distance_count()) {
        ADEBUG << "Change shift distance(" << candidate_shift_distance << ")";
        UpdateLateralShiftStatus(target_id_, lateral_shift_status.type(),
                                 candidate_shift_distance);
        hold_on_distance_count_ = 0;
      }
      return;
    }
    ADEBUG << "Maintain the result of the previous frame.";
  }
}

void LateralShiftDecider::UpdateLateralShiftStatus(
    const std::string& id,
    const LateralShiftStatus::Type& type, 
    const double shift_distance) {
  ADEBUG << "Update LateralShiftStatus (id, direction, distance): " << id << ", " 
         << LateralShiftDirection(type) << ", " << shift_distance;

  internal_->mutable_planning_status()
      ->mutable_lateral_shift_status()
      ->set_obstacle_id(id);
  internal_->mutable_planning_status()
      ->mutable_lateral_shift_status()
      ->set_type(type);
  internal_->mutable_planning_status()
      ->mutable_lateral_shift_status()
      ->set_distance_m(shift_distance);
}

void LateralShiftDecider::GetDistanceBetweenObstacleToBoundary(
    const ReferenceLineInfo& reference_line_info,
    double* left_distance_to_boundary, 
    double* right_distance_to_boundary) {
  std::multimap<double, std::string> left_candidate_obstacles;
  std::multimap<double, std::string> right_candidate_obstacles;
  left_candidate_obstacles.insert(std::pair<double, std::string>(
      std::numeric_limits<double>::max(), ""));
  right_candidate_obstacles.insert(std::pair<double, std::string>(
      std::numeric_limits<double>::max(), ""));

  // bool is_right_trun_before_adc = IsRightTurnBeforeADC();
  // ADEBUG << (is_right_trun_before_adc ? "Right Turn Before ADC." 
  //                                     : "No Right Turn Before ADC.");

  double lane_width_left = task_config_.default_lane_width() / 2.0;
  double lane_width_right = task_config_.default_lane_width() / 2.0;
  for (const auto* obstacle :
       reference_line_info.path_decision().obstacles().Items()) {
    const auto& obj_sl_boundary = obstacle->sl_boundary();

    if (obstacle->id() == target_id_ && 
        adc_frenet_start_s_ - obj_sl_boundary.end_s() < task_config_.keep_shift_distance()) {
      if (adc_frenet_start_s_ - obj_sl_boundary.end_s() < pnc::kMathEpsilon) {
        keep_lateral_shift_count_ = 0;
      } else {
        keep_lateral_shift_count_++;
      }

      if (keep_lateral_shift_count_ > task_config_.keep_shift_count()) {
        ADEBUG << "Too long time near to other vehicle, return to lane center.";
        continue;
      }
      ADEBUG << "Keep Lateral Shift";
    } else if (obj_sl_boundary.end_s() < adc_frenet_s_) {
      ADEBUG << "Back obstacle (id:" << obstacle->id()
             << ", end_s:" << obj_sl_boundary.end_s() << ") is far from ADC.";
      continue;
    } else if (obj_sl_boundary.start_s() >
               adc_frenet_s_ + task_config_.forward_check_distance()) {  // 150
      ADEBUG << "Front obstacle (id:" << obstacle->id()
             << ", start_s:" << obj_sl_boundary.start_s()
             << ") is far from ADC.";
      continue;
    }

    // if ((obstacle->is_static() || obstacle->speed() < pnc::kMathEpsilon) &&
    //     internal_->planning_status().scenario_status().scenario_type() ==
    //         pnc::ScenarioType::PLATOON) {
    //   ADEBUG << "Skip static obstacle in platooning scenario";
    //   continue;
    // }

    // bool is_obstacle_after_right_turn = IsObstacleAfterRightTurn(obj_sl_boundary);
    // ADEBUG << (is_obstacle_after_right_turn ? "Obstacle In or After Right Turn." 
    //                                         : "Obstacle Not In or After Right Turn.");
    
    // if (is_right_trun_before_adc && is_obstacle_after_right_turn) {
    //   continue;
    // }

    double mid_s = (obj_sl_boundary.start_s() + obj_sl_boundary.end_s()) / 2.0;
    if (!reference_line_info.reference_line().GetLaneWidth(
            mid_s, &lane_width_left, &lane_width_right)) {
      AWARN << "Failed to get lane width at s (" << mid_s << "). Use default lane width.";
      lane_width_left = task_config_.default_lane_width() / 2.0;
      lane_width_right = task_config_.default_lane_width() / 2.0;
    }
    
    double invade_ego_lane_buffer = obstacle->is_static() ? 0.0 : 0.3;
    ADEBUG << "obstacle start_l: " << obj_sl_boundary.start_l()
           << ", end_l: " << obj_sl_boundary.end_l()
           << ", right_width: " << lane_width_right
           << ", left_width: " << lane_width_left;
    if (obj_sl_boundary.start_l() * obj_sl_boundary.end_l() < pnc::kMathEpsilon) {
      ADEBUG << "Obstacle is cross reference line.";
      continue;
    } else if (obj_sl_boundary.start_l() >
                 lane_width_left + task_config_.lat_safe_buff() ||
               obj_sl_boundary.end_l() <
                 -lane_width_right - task_config_.lat_safe_buff()) {  // 0.5
      ADEBUG << "Lateral obstacle (id:" << obstacle->id()
             << ", l:" << obj_sl_boundary.start_l() << "~"
             << obj_sl_boundary.end_l() << ") is far from ADC.";
      continue;
    } else if ((obj_sl_boundary.start_l() > -lane_width_right &&
                obj_sl_boundary.start_l() <
                    lane_width_left - invade_ego_lane_buffer) ||
               (obj_sl_boundary.end_l() >
                    -lane_width_right + invade_ego_lane_buffer &&
                obj_sl_boundary.end_l() < lane_width_left)) {
      ADEBUG << "Lateral obstacle (id:" << obstacle->id()
             << ", l:" << obj_sl_boundary.start_l() << "~"
             << obj_sl_boundary.end_l() << ") is in current lane.";
      if (target_id_ != obstacle->id()) {
        continue;
      }
      ADEBUG << "Continue lateral shift for the same obstacle.";
    }

    ADEBUG << "obstacle (id: " << obstacle->id() 
           << ", l: " << obj_sl_boundary.start_l() 
           << "~" << obj_sl_boundary.end_l() << ") is in Lateral attention range. "
           << "Next judge whether in Longitudinal range.";

    double distance_to_bound = std::numeric_limits<double>::max();
    if (IsNeedPayAttention(*obstacle, reference_line_info)) {
      ADEBUG << "Need pay attention to obstacle (id: " << obstacle->id() << ").";
      if (obj_sl_boundary.start_l() + obj_sl_boundary.end_l() > 0) {
        distance_to_bound = obj_sl_boundary.start_l() - lane_width_left;
        left_candidate_obstacles.insert(
            std::pair<double, std::string>(distance_to_bound, obstacle->id()));
        ADEBUG << "Distacne to left lane bound is " << distance_to_bound
               << " less than " << task_config_.lat_safe_buff();
      } else {
        distance_to_bound = -obj_sl_boundary.end_l() - lane_width_right;
        right_candidate_obstacles.insert(
            std::pair<double, std::string>(distance_to_bound, obstacle->id()));
        ADEBUG << "Distacne to right lane bound is " << distance_to_bound
               << " less than " << task_config_.lat_safe_buff();
      }
    } else {
      ADEBUG << "No need pay attention to obstacle (id: " << obstacle->id() << ").";
    }
  }
  *left_distance_to_boundary = std::get<0>(*left_candidate_obstacles.begin());
  *right_distance_to_boundary = std::get<0>(*right_candidate_obstacles.begin());
  left_target_id_ = std::get<1>(*left_candidate_obstacles.begin());
  right_target_id_ = std::get<1>(*right_candidate_obstacles.begin());
  ADEBUG << "Left target id: " << left_target_id_
         << ", distance to left boundary: " << *left_distance_to_boundary;
  ADEBUG << " Right target id: " << right_target_id_
         << ", distance to right boundary: " << *right_distance_to_boundary;
}

bool LateralShiftDecider::IsNeedPayAttention(
    const Obstacle& obstacle,
    const ReferenceLineInfo& reference_line_info) const {
  const auto& obj_sl_boundary = obstacle.sl_boundary();
  double detection_distance = task_config_.forward_detection_zone_min() +
      task_config_.forward_detection_time_length() * adc_speed_;

  if (obstacle.is_static()) {
    bool is_in_detection_zone =
        (obj_sl_boundary.start_s() - adc_frenet_s_ < detection_distance) &&
        (adc_frenet_s_ - obj_sl_boundary.end_s() < 0.0);
    ADEBUG << "Detection longitudinal zone is ("
           << adc_frenet_s_ << " ~ " 
           << adc_frenet_s_ + detection_distance
           << ")";
    ADEBUG << "obstacle (id: " << obstacle.id()
           << ") is static, is in detection zone ? "
           << (is_in_detection_zone ? "YES." : "NO.");
    return is_in_detection_zone;
  }
  
  bool same_direction = true;
  
  double obstacle_moving_direction = obstacle.perception_obstacle().heading();
  const auto vehicle_state = reference_line_info.truck_state().tractor_state();
  double vehicle_moving_direction = vehicle_state.heading();
  double heading_difference = std::fabs(pnc::NormalizeAngle(
      obstacle_moving_direction - vehicle_moving_direction));
  ADEBUG << "obstacle_moving_direction: " << obstacle_moving_direction
         << ", vehicle_moving_direction: " << vehicle_moving_direction
         << ", heading_difference: " << heading_difference;
  same_direction = heading_difference < (M_PI / 2.0);

  const double ego_v = adc_speed_;
  const double obj_v = obstacle.speed();

  ADEBUG << "ego speed: " << ego_v << ", obj speed: " << obj_v;
  ADEBUG << "Obstacle is same direction with ego ? " 
         << (same_direction ? "YES." : "NO.");
  ADEBUG << "obj_sl_boundary.start_s(): " << obj_sl_boundary.start_s()
         << ", obj_sl_boundary.end_s(): " << obj_sl_boundary.end_s()
         << ", adc_frenet_s_ " << adc_frenet_s_;
  ADEBUG << "task_config_.check_time_on_same_direction: "
         << task_config_.check_time_on_same_direction(); //5s
  ADEBUG << "task_config_.check_time_on_opposite_direction: "
         << task_config_.check_time_on_opposite_direction();

  if (same_direction && obj_sl_boundary.end_s() > adc_frenet_s_ && obj_v < ego_v) {
    // obj is ahead of ego, same direction
    double attention_distance = task_config_.forward_detection_zone_min() +
        (ego_v - obj_v) * task_config_.check_time_on_same_direction();
    if (obj_sl_boundary.end_s() - adc_frenet_s_ < attention_distance) {
      ADEBUG << "ego caught up with obj in pay attention distance with same direction.";
      return true;
    }
    ADEBUG << "Obstalce is out of attention range: " << attention_distance 
           << " m, with same direction.";
  } else if (!same_direction && obj_sl_boundary.start_s() > adc_frenet_s_) {
    // obj is ahead of ego, different direction
    double attention_distance = task_config_.forward_detection_zone_min() +
        (ego_v + obj_v) * task_config_.check_time_on_opposite_direction();
    if (obj_sl_boundary.start_s() - adc_frenet_s_ < attention_distance) {
      ADEBUG << "ego caught up with obj in pay attention distance with difference direction";
      return true;
    }
    ADEBUG << "Obstalce is out of attention range: " << attention_distance 
           << "s, with difference direction.";
  } else if (obstacle.id() == target_id_ && 
             ((ego_v > obj_v && adc_frenet_start_s_ - obj_sl_boundary.end_s() <
                                    task_config_.keep_shift_distance()) ||
              (ego_v <= obj_v &&
               adc_frenet_end_s_ > obj_sl_boundary.start_s() -
                                       task_config_.keep_shift_distance()))) {
    return true;
  }
  return false;
}

double LateralShiftDecider::CalculateShiftDistances(
    const LateralShiftStatus::Type& type,
    const double distance_to_bound) const {
  double shift_distance = task_config_.lat_safe_buff() - distance_to_bound;
  shift_distance =
      std::min(shift_distance,
               task_config_.lateral_shift_distance_max()); 
  shift_distance = std::max(shift_distance, 0.0);
  
  const double lane_width = reference_line_info_->reference_line().lane_width() / 2.0;
  double adc_width = pnc::TruckConfigProvider::GetConfig().tractor_config().width() / 2.0;

  // TODO: need to check road boundary type
  double buffer = 0.0;
  auto stage_type = internal_->planning_status().scenario_status().stage_type();
  if (stage_type != pnc::StageType::PLATOON_FOLLOW_STAGE &&
      stage_type != pnc::StageType::VEHICLE_FOLLOW_STAGE) {
    buffer = ((type == LateralShiftStatus::RIGHT && IsADCInRightMostLane()) ||
              (type == LateralShiftStatus::LEFT && IsADCInLeftMostLane()))
                 ? (lane_width - adc_width - 0.1)
                 : 0.05;
  } else {
    buffer = ((type == LateralShiftStatus::RIGHT && IsADCInRightMostLane()) ||
              (type == LateralShiftStatus::LEFT && IsADCInLeftMostLane()))
                 ? (lane_width - adc_width - 0.2)
                 : 0.05;
  }
  shift_distance = std::fmin(shift_distance, lane_width - adc_width - buffer);

  return shift_distance;
}

void LateralShiftDecider::SelectShiftDirection(
    const double lateral_shift_distance_left,
    const double lateral_shift_distance_right,
    LateralShiftStatus::Type* const candidate_type,
    double* const candidate_shift_distance) {
  constexpr double kMyEpsilon = 0.01;
  target_id_ = "";
  if (lateral_shift_distance_left > kMyEpsilon &&
      lateral_shift_distance_right > kMyEpsilon) {
    ADEBUG << "left and right are both dangerous, can't shift.";
    *candidate_type = LateralShiftStatus::NONE;
    *candidate_shift_distance = 0.0;
  } else if (lateral_shift_distance_left > kMyEpsilon) {
    ADEBUG << "Left is unsafe, and shift to right.";
    *candidate_type = LateralShiftStatus::RIGHT;
    *candidate_shift_distance = lateral_shift_distance_left;
    target_id_ = left_target_id_;
  } else if (lateral_shift_distance_right > kMyEpsilon) {
    ADEBUG << "Right is unsafe, and shift to left.";
    *candidate_type = LateralShiftStatus::LEFT;
    *candidate_shift_distance = lateral_shift_distance_right;
    target_id_ = right_target_id_;
  } else {
    ADEBUG << "Shift distance of both sides is 0. No need Select shift direction.";
  }
}

bool LateralShiftDecider::UpdateADCState(
    const ReferenceLineInfo& reference_line_info, const Frame& frame) {
  const ReferenceLine& reference_line =
      reference_line_info.reference_line();
  const pnc::TrajectoryPoint& planning_start_point =
      frame.planning_start_point();
  pnc::FrenetFramePoint adc_sl_info =
      reference_line.GetFrenetPoint(planning_start_point.path_point());
  adc_frenet_s_ = adc_sl_info.s();
  adc_frenet_l_ = adc_sl_info.l();
  adc_speed_ = planning_start_point.v();
      // reference_line_info.truck_state().tractor_state().linear_velocity();
  ADEBUG << "adc_frenet_s: " << adc_frenet_s_ 
         << ", adc_frenet_l: " << adc_frenet_l_ 
         << ", adc_speed: " << adc_speed_;
  // AERROR << "speed error: "
  //        << adc_speed_ - reference_line_info.truck_state()
  //                            .tractor_state()
  //                            .linear_velocity();
  adc_frenet_start_s_ = adc_frenet_s_ - pnc::TruckConfigProvider::GetConfig().tractor_config().back_overhang_length();
  adc_frenet_end_s_ = adc_frenet_s_ + pnc::TruckConfigProvider::GetConfig().tractor_config().front_edge_to_center();
  if (reference_line_info.truck_state().trailer_state_valid()) {
    ADEBUG << "Trailer state is valid.";
    double tractor_heading =
        reference_line_info.truck_state().tractor_state().heading();
    double trailer_heading =
        reference_line_info.truck_state().trailer_state().heading();
    ADEBUG << "Trailer heading is " << trailer_heading << ", Tractor_heading is "
           << tractor_heading;
    adc_frenet_start_s_ = adc_frenet_start_s_ - 
        pnc::TruckConfigProvider::GetConfig().tractor_config().length() + 
        pnc::TruckConfigProvider::GetConfig().tractor_config().front_overhang_length();
    // if (std::fabs(trailer_heading - tractor_heading) > M_PI / 6.0) {
    //   AERROR << "Trailer and tractor heading error is too large.";
    //   return false;
    // }
  } else {
    ADEBUG << "Trailer state is invalid.";
  }
  return true;
}

bool LateralShiftDecider::IsOutOfLane(
    const ReferenceLineInfo& reference_line_info) const {
  double adc_bound_left = reference_line_info.tractor_sl_boundary().end_l();
  double adc_bound_right = reference_line_info.tractor_sl_boundary().start_l();

  double curr_lane_left_width = 0.0;
  double curr_lane_right_width = 0.0;

  reference_line_info.reference_line().GetLaneWidth(
      adc_frenet_s_, &curr_lane_left_width, &curr_lane_right_width);
  if (adc_bound_left > curr_lane_left_width || 
      adc_bound_right < - curr_lane_right_width) {
    return true;
  }
  return false;
}

std::string LateralShiftDecider::LateralShiftDirection(
    const LateralShiftStatus::Type& type) {
  switch (type) {
  case LateralShiftStatus::NONE:
    return "NONE";

  case LateralShiftStatus::LEFT:
    return "LEFT";

  case LateralShiftStatus::RIGHT:
    return "RIGHT";
  
  default:
    return "NONE";
  }
}

bool LateralShiftDecider::IsADCInRightTurn() {
  double distance = 0.0;
  reference_line_info_->reference_line().DistanceToTurn(adc_frenet_s_, &distance);
  if (distance > -pnc::kMathEpsilon &&
      distance < 10.0 + pnc::kMathEpsilon) {
    return true;
  }
  return false;
}

bool LateralShiftDecider::IsRightTurnBeforeADC() {
  double distance = 0.0;
  reference_line_info_->reference_line().DistanceToTurn(adc_frenet_s_, &distance);
  if (distance > -pnc::kMathEpsilon &&
      distance < 300.0) {
    return true;
  }
  return false;
}

bool LateralShiftDecider::IsObstacleAfterRightTurn(
    const SLBoundary& sl_boundary) {
  double distance = 0.0;
  reference_line_info_->reference_line().DistanceToTurn(
      sl_boundary.start_s(), &distance);
  if (distance < -pnc::kMathEpsilon ||
      distance < 5.0 + pnc::kMathEpsilon) {
    return true;
  }

  reference_line_info_->reference_line().DistanceToTurn(
      sl_boundary.end_s(), &distance);
  if (distance < -pnc::kMathEpsilon ||
      distance < 5.0 + pnc::kMathEpsilon) {
    return true;
  }

  return false;
}

bool LateralShiftDecider::IsADCInRightMostLane() const {
  if (frame_->GetRightReferenceLineInfo() == nullptr) {
    return true;
  }
  return false;
}

bool LateralShiftDecider::IsADCInLeftMostLane() const {
  if (frame_->GetLeftReferenceLineInfo() == nullptr) {
    return true;
  }
  return false;
}

}  // namespace planning
}  // namespace deepway
