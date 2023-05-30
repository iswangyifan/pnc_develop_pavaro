/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "planning/tasks/deciders/lateral_shift_decider/lateral_shift_decider.h"

#include "common/truck_config/truck_config_provider.h"
#include "common/truck_state/truck_state_provider.h"
#include "common/math/math_utils.h"
#include "common/logger/logger.h"
#include "planning_task_config.pb.h"
namespace deepway {
namespace planning {

LateralShiftDecider::LateralShiftDecider(
    const pnc::TaskConfig& config, const std::shared_ptr<PlanningInternal>& internal)
    : Task(config, internal) {}

void LateralShiftDecider::Init(const pnc::TaskConfig& config) {
  config_ = config;
}

void LateralShiftDecider::Reset() {

}

bool LateralShiftDecider::Process(
    ReferenceLineInfo* const reference_line_info, Frame* const frame) {
  // 1. Status checks
  auto lateral_shift_status = internal_->planning_status().lateral_shift_status();
  auto lane_change_status = internal_->planning_status().lane_change_status();

#ifdef UNIT_TEST_DEBUG
  AINFO << "start status-------------";
  AINFO << "lateral_shift_status.type() : " << lateral_shift_status.type();
  AINFO << "lateral_shift_status.distance_m() : " << lateral_shift_status.distance_m();
  AINFO << "reference_line_info->is_change_lane() : " << reference_line_info->is_change_lane();
  AINFO << "lane_change_status.status() : " << lane_change_status.status();
  AINFO << "obstacle size() : " << reference_line_info->path_decision()->obstacles().Items().size();
  target_obstacle_ = reference_line_info->path_decision()->Find("2_0");
  
#endif //UNIT_TEST_DEBUG

  if (lane_change_status.status() == LaneChangeStatus::LANE_CHANGE) {
    AINFO << "Lane Changing. Cannot Shift.";
    lateral_shift_status.set_type(LateralShiftStatus::NONE);
    lateral_shift_status.set_distance_m(0.0);
    return true;
  }
// #ifdef UNIT_TEST_DEBUG
//   if (reference_line_info->is_change_lane() && 0) {
//     AINFO << "Reference lane is not current lane.";
//     lateral_shift_status.set_type(LateralShiftStatus::NONE);
//     lateral_shift_status.set_distance_m(0.0);
//     return true;
//   }
// #elif
//   if (reference_line_info->is_change_lane()) {
//     AINFO << "Reference lane is not current lane.";
//     lateral_shift_status.set_type(LateralShiftStatus::NONE);
//     lateral_shift_status.set_distance_m(0.0);
//     return true;
//   }
// #endif //UNIT_TEST_DEBUG
  //不能覆蓋障礙物突然消失的情況，需要刪掉
  // if (reference_line_info->path_decision()->obstacles().Items().empty()) {
  //   AINFO << " Obstacle is empty, and there is no need to shift.";
  //   lateral_shift_status.set_type(LateralShiftStatus::NONE);
  //   lateral_shift_status.set_distance_m(0.0);
  //   return true;
  // }

  const auto& decider_config = config_.lateral_shift_decider_config();
  // 2. Update Adc state and target_obstacle state
  if (!UpdateState(*reference_line_info, *frame)) {
    AERROR << " UpdateState failed.";
    return false;
  }
  double lane_width_left = decider_config.default_lane_width() / 2.0;
  double lane_width_right = decider_config.default_lane_width() / 2.0;

  // 3. Go through every obstacle and preprocess it.
  std::multimap<double, std::string> left_candidate_obstacles;
  std::multimap<double, std::string> right_candidate_obstacles;

  left_candidate_obstacles.insert(std::pair<double, std::string>
    (std::numeric_limits<double>::max(), "none"));
  right_candidate_obstacles.insert(std::pair<double, std::string>
    (std::numeric_limits<double>::max(), "none"));

  for (const auto* obstacle : reference_line_info->path_decision()->obstacles().Items()) {
    if (target_obstacle_ != NULL && obstacle->id() == target_obstacle_->id()) {
      continue;
    }
    const auto& obj_sl_boundary = obstacle->sl_boundary();
    double mid_s = (obj_sl_boundary.start_s() + obj_sl_boundary.end_s()) / 2.0;
    if (!reference_line_info->reference_line().GetLaneWidth(mid_s, 
      lane_width_left, lane_width_right)) {
      AERROR << "Failed to get lane width at s (" << mid_s << ")";
      continue;
    }
#ifdef UNIT_TEST_DEBUG
    // AINFO << "lane_width_left: " << lane_width_left << " ,lane_width_right : " << lane_width_right;

    AINFO << "No." << obstacle->id() << " obstacle info : ";
    AINFO << "  s(" << obj_sl_boundary.start_s() << "," << obj_sl_boundary.end_s() << ")";
    AINFO << "  l(" << obj_sl_boundary.start_l() << "," << obj_sl_boundary.end_l() << ")";
#endif // UNIT_TEST_DEBUG
    if (obj_sl_boundary.end_s() < adc_frenet_s_ - 
      decider_config.backward_check_distance()) {
      AINFO << " Back obstacle (id:" << obstacle->id() << ", end_s:" 
            << obj_sl_boundary.end_s() << ") is far from adc."; 
      continue;
    } else if (obj_sl_boundary.start_s() > adc_frenet_s_ + 
      decider_config.forward_check_distance()) {
      AINFO << " Front obstacle (id:" << obstacle->id() << ", start_s:" 
            << obj_sl_boundary.start_s() << ") is far from adc."; 
      continue;
    } else if (obj_sl_boundary.start_l() > lane_width_left + 
      decider_config.lat_check_threshold() || 
      obj_sl_boundary.end_l() < -lane_width_right 
        - decider_config.lat_check_threshold()) {
      AINFO << " Lateral obstacle (id:" << obstacle->id() << ", l:" 
            << obj_sl_boundary.start_l() << "~" 
            << obj_sl_boundary.end_l()<< ") is far from adc."; 
      continue;
    } 

    double distance_to_bound = 0.0;

    if (NeedPayAttention(*obstacle, *reference_line_info)) {
      AINFO << "This obstacle is need pay attention to.";
      if (obj_sl_boundary.start_l() + obj_sl_boundary.end_l() > 0) {
        distance_to_bound = obj_sl_boundary.start_l() - lane_width_left;
        if (distance_to_bound < decider_config.lat_safe_buff()) {
          left_candidate_obstacles.insert(
            std::pair<double, std::string>(distance_to_bound, obstacle->id()));
          AINFO << "Pay attention to obstacle (" << obstacle->id() 
                << "), distacne to left bound is " << distance_to_bound 
                << " less than " << decider_config.lat_safe_buff();
        } 
      } else {
        distance_to_bound = -obj_sl_boundary.end_l() - lane_width_right;
        if (distance_to_bound < decider_config.lat_safe_buff()) {
          right_candidate_obstacles.insert(
            std::pair<double, std::string>(distance_to_bound, obstacle->id()));
          AINFO << "Pay attention to obstacle (" << obstacle->id() 
                << "), distacne to right bound is " << distance_to_bound
                << " less than " << decider_config.lat_safe_buff();
        }
      }
    }
  }
  // 4. Calculate left and right shift distances,
  const auto& last_lateral_shift_status = 
    internal_->planning_status().lateral_shift_status();

  auto left_candidate_obstacle = left_candidate_obstacles.begin();
  auto right_candidate_obstacle = right_candidate_obstacles.begin();
  
  const Obstacle* target_obstacle_left = 
    reference_line_info->path_decision()->Find(std::get<1>(*left_candidate_obstacle));
  const Obstacle* target_obstacle_right = 
    reference_line_info->path_decision()->Find(std::get<1>(*right_candidate_obstacle));

  double lateral_shift_distance_left = decider_config.lat_safe_buff() 
                              - std::get<0>(*left_candidate_obstacle);
  lateral_shift_distance_left = 
    std::min(lateral_shift_distance_left, 
             decider_config.lateral_shift_distance_max());

  double lateral_shift_distance_right = decider_config.lat_safe_buff()
                               - std::get<0>(*right_candidate_obstacle);

  lateral_shift_distance_right = 
    std::min(lateral_shift_distance_right,
             decider_config.lateral_shift_distance_max()); // 0.3
 
  AINFO << "Left candidate obstacle (" << std::get<1>(*left_candidate_obstacle) 
        << "), lateral_shift_distance_left is " << lateral_shift_distance_left;
  AINFO << "Right candidate obstacle (" << std::get<1>(*right_candidate_obstacle)
        << "), lateral_shift_distance_right is " << lateral_shift_distance_right;
  // 5. Compare with last status, and update the result
  if (target_obstacle_ != NULL && 
      last_lateral_shift_status.type() == LateralShiftStatus::LEFT) {
    if (lateral_shift_distance_left < last_lateral_shift_status.distance_m()) {
      lateral_shift_distance_left = last_lateral_shift_status.distance_m();
      target_obstacle_left = target_obstacle_;
      AINFO << "Use target_obstacle(" << target_obstacle_->id() 
            << ") to update left data. Updated lateral_shift_distance_left is " 
            << lateral_shift_distance_left;
    }
  }

  if (target_obstacle_ != NULL && 
      last_lateral_shift_status.type() == LateralShiftStatus::RIGHT) {
    if (lateral_shift_distance_right < last_lateral_shift_status.distance_m()) {
      lateral_shift_distance_right = last_lateral_shift_status.distance_m();
      target_obstacle_right = target_obstacle_;
      AINFO << "Use target_obstacle(" << target_obstacle_->id() 
            << ") to update right data. Updated lateral_shift_distance_right is " 
            << lateral_shift_distance_right;
    }
  }
  
  // 6. Select shift direction
  LateralShiftStatus::Type type_tp = LateralShiftStatus::NONE;
  double shift_distance_tp = 0.0;
  const Obstacle* target_obstacle_tp = NULL;
  if (lateral_shift_distance_left > 0.0 && lateral_shift_distance_right > 0.0) {
    AINFO << "left and right are both dangerous, can't shift.";
  } else if (lateral_shift_distance_left > 0.0) {
    AINFO << "shift to left.";
    type_tp = LateralShiftStatus::LEFT;
    shift_distance_tp = lateral_shift_distance_left;
    target_obstacle_tp = target_obstacle_left;
  } else if (lateral_shift_distance_right > 0.0) {
    AINFO << "shift to right.";
    type_tp = LateralShiftStatus::RIGHT;
    shift_distance_tp = lateral_shift_distance_right;
    target_obstacle_tp = target_obstacle_right;    
  }
#ifdef UNIT_TEST_DEBUG
  AINFO << "shift direction is " << type_tp;
  AINFO << "shift distance is " << shift_distance_tp;
  
#endif // UNIT_TEST_DEBUG

  // 7.Update status
#ifdef UNIT_TEST_DEBUG
  safe_count_ = 5;
#endif // UNIT_TEST_DEBUG
  auto* planning_status = internal_->mutable_planning_status()
               ->mutable_lateral_shift_status();
  if (last_lateral_shift_status.type() != LateralShiftStatus::NONE 
      && target_obstacle_tp == NULL) {
    ++safe_count_;
    AINFO << "target_obstacle disappers, safe_count " << safe_count_;
    if (safe_count_ > decider_config.safe_count()) {
      planning_status->set_type(LateralShiftStatus::NONE);
      planning_status->set_distance_m(0.0); 
      target_obstacle_ = NULL;
      safe_count_ = 0;
      AINFO << "Disable lateral shift.";
    }
    return true;
  }
  safe_count_ = 0;

  if (last_lateral_shift_status.type() == LateralShiftStatus::NONE
      && target_obstacle_tp != NULL) {
    planning_status->set_type(type_tp);
    planning_status->set_distance_m(shift_distance_tp); 
    target_obstacle_ = target_obstacle_tp;
    AINFO << "New target obstacle(" << target_obstacle_->id() 
          << ") appers, shift distance(" << shift_distance_tp 
          << "), shift direction(" << type_tp << ")";
    return true;
  }

  if (target_obstacle_tp != target_obstacle_) {
    planning_status->set_type(type_tp);
    planning_status->set_distance_m(shift_distance_tp); 
    target_obstacle_ = target_obstacle_tp;
    hold_on_count_ = 0;
    return true;
  } else {
    if (type_tp != last_lateral_shift_status.type()) {
    planning_status->set_type(type_tp);
    planning_status->set_distance_m(shift_distance_tp); 
    target_obstacle_ = target_obstacle_tp;
    hold_on_count_ = 0;   
    } else if (shift_distance_tp > last_lateral_shift_status.distance_m()) {
      planning_status->set_distance_m(shift_distance_tp);  
      hold_on_count_ = 0;      
    } else {
      if (hold_on_count_ >= decider_config.hold_on_count()) {
          hold_on_count_ = 0;
          planning_status->set_distance_m(shift_distance_tp); 
      } else {
          hold_on_count_++;
      }
    }
  }
  return true;
}

bool LateralShiftDecider::NeedPayAttention(const Obstacle& obstacle,
    const ReferenceLineInfo& reference_line_info) const {
  const auto& decider_config = config_.lateral_shift_decider_config();
  const auto& obj_sl_boundary = obstacle.sl_boundary();
  if (obstacle.is_static()) {

    bool is_in_detection_zone = obj_sl_boundary.start_s() - adc_frenet_s_ < 
      decider_config.forward_detection_zone_min() &&
      adc_frenet_s_ - obj_sl_boundary.end_s() <
      decider_config.backward_detection_zone_min();
#ifdef UNIT_TEST_DEBUG
    AINFO << "obstacle is static, is in detection zone? " << is_in_detection_zone;
    AINFO <<  "Detection zone is (" << adc_frenet_s_ - decider_config.backward_detection_zone_min()
          << " ~ " << adc_frenet_s_ + decider_config.forward_detection_zone_min() << ")";
#endif //UNIT_TEST_DEBUG
    return is_in_detection_zone;
  }
  bool same_direction = true;
  if (obstacle.HasTrajectory()) {
    double obstacle_moving_direction =
        obstacle.trajectory().trajectory_point(0).path_point().theta();
    const auto vehicle_state = reference_line_info.truck_state().tractor_state();
    double vehicle_moving_direction = vehicle_state.heading();
    double heading_difference = std::abs(pnc::NormalizeAngle(
        obstacle_moving_direction - vehicle_moving_direction));
    same_direction = heading_difference < (M_PI / 2.0);
  }
  
  double ego_v = reference_line_info.truck_state().tractor_state().linear_velocity();
  double obj_v = obstacle.speed();

#ifdef UNIT_TEST_DEBUG
  AINFO << "ego speed is " << ego_v << " , obj speed is " << obj_v;
  AINFO << "Obstacle is same direction with ego ? " << same_direction;
  AINFO << "obj_sl_boundary.start_s() " << obj_sl_boundary.start_s() << ", adc_frenet_s_ " 
    << adc_frenet_s_;
  AINFO << "decider_config.check_time_on_same_direction() " 
        << decider_config.check_time_on_same_direction(); 
  AINFO << "decider_config.check_time_on_opposite_direction() " 
        << decider_config.check_time_on_opposite_direction(); 
#endif //UNIT_TEST_DEBUG

  if (same_direction && obj_sl_boundary.start_s() > adc_frenet_s_) {
    // obj is ahead of ego, same direction
    if (obj_sl_boundary.start_s() - adc_frenet_s_ < (ego_v - obj_v) * 
        decider_config.check_time_on_same_direction()) {
      AINFO << "eog caught up with obj in " << 
        decider_config.check_time_on_same_direction() << " s.";
      return true;
    } else if (obj_sl_boundary.start_s() - adc_frenet_s_ < 
        decider_config.forward_detection_zone_min()) {
      AINFO << "obj is ahead of ego within" << 
        decider_config.forward_detection_zone_min() << " m.";
      return true;
    }
  } else if (!same_direction && obj_sl_boundary.start_s() > adc_frenet_s_) {
    // obj is ahead of ego, different direction
    if (obj_sl_boundary.start_s() - adc_frenet_s_ < (ego_v + obj_v) * 
        decider_config.check_time_on_opposite_direction()) {
      AINFO << "eog caught up with obj in " << 
        decider_config.check_time_on_opposite_direction() << " s.";
      return true;
    } else if (obj_sl_boundary.start_s() - adc_frenet_s_ < 
        decider_config.backward_detection_zone_min()) {
      AINFO << "obj is ahead of ego within" << 
        decider_config.backward_detection_zone_min() << " m.";
      return true;
    }
  }
  return false;
} 

bool LateralShiftDecider::UpdateState(
  const ReferenceLineInfo& reference_line_info, const Frame& frame) {
  const pnc_map::ReferenceLine& reference_line = 
    reference_line_info.reference_line();
  const pnc::TrajectoryPoint& planning_start_point = 
    frame.planning_start_point();
  auto adc_sl_info = reference_line.GetFrenetPoint(planning_start_point.
    path_point());
  adc_frenet_s_ = adc_sl_info.s();
  adc_frenet_l_ = adc_sl_info.l();
#ifdef UNIT_TEST_DEBUG
  AINFO << "adc_frenet_s is " << adc_frenet_s_ << ", adc_frenet_l is " 
    << adc_frenet_l_;
#endif // UNIT_TEST_DEBUG
  adc_speed_ = reference_line_info.truck_state().tractor_state().
    linear_velocity();
  tractor_heading_ = reference_line_info.truck_state().tractor_state().
    heading();
  trailer_heading_ = reference_line_info.truck_state().trailer_state().
    heading();
  
  if (fabs(trailer_heading_ - tractor_heading_) > M_PI / 6.0) {
    AERROR << "Trailer and tractor heading error is too large.";
    AERROR << "trailer heading is " << trailer_heading_ << " , "
           << "tractor_heading is " << tractor_heading_;
    return false;
  }

  if (target_obstacle_ != NULL) {
    const SLBoundary ob_sl_boundary = target_obstacle_->sl_boundary();
#ifdef UNIT_TEST_DEBUG
    AINFO << "target obstacle exists";
    AINFO << "target obstacle id is " << target_obstacle_->id();
    AINFO << "obstacle sl boundary is: s(" << ob_sl_boundary.start_s() 
      << ", " << ob_sl_boundary.end_s() << ") | " << " l(" 
      << ob_sl_boundary.start_l() << ", " << ob_sl_boundary.end_l()
      << ")";
#endif // UNIT_TEST_DEBUG
    if (adc_frenet_s_ - ob_sl_boundary.end_s() > 
        pnc::TruckConfigProvider::GetConfig().trailer_config().length() + 
        config_.lateral_shift_decider_config().backward_safe_buff()) {
      AINFO << " target obstacle is back away from ego ";
#ifdef UNIT_TEST_DEBUG
      AINFO << "ego s is " << adc_frenet_s_ << " , obstacle end s is " 
        << ob_sl_boundary.end_s(); 
#endif // UNIT_TEST_DEBUG
      target_obstacle_ = NULL;
    }
  } else {
#ifdef UNIT_TEST_DEBUG
    AINFO << "target obstacle is null";
#endif // UNIT_TEST_DEBUG
  }
  return true;
}

} // namespace planning
} // namespace deepway
