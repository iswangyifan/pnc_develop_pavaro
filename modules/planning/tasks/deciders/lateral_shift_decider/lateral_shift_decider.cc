/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/deciders/lateral_shift_decider/lateral_shift_decider.h"

#include "common/logger/logger.h"
#include "common/math/math_utils.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/truck_state/truck_state_provider.h"
#include "planning_task_config.pb.h"
#include "platoon/target_vehicle.h"

namespace deepway {
namespace planning {

LateralShiftDecider::LateralShiftDecider(
    const pnc::TaskConfig& config,
    const std::shared_ptr<PlanningInternal>& internal)
    : Task(config, internal) {
  task_config_ = config_.lateral_shift_decider_config();
  left_candidate_obstacle_id_set_.clear();
  right_candidate_obstacle_id_set_.clear();
  is_need_road_boundary_ = false;
}

void LateralShiftDecider::Init(const pnc::TaskConfig& config) {
  config_ = config;
  task_config_ = config_.lateral_shift_decider_config();
  left_candidate_obstacle_id_set_.clear();
  right_candidate_obstacle_id_set_.clear();
  is_need_road_boundary_ = false;
}

void LateralShiftDecider::Reset() {
  left_candidate_obstacle_id_set_.clear();
  right_candidate_obstacle_id_set_.clear();
  is_need_road_boundary_ = false;
}

bool LateralShiftDecider::Process(
    std::shared_ptr<ReferenceLineInfo> const reference_line_info,
    Frame* const frame) {
  left_candidate_obstacle_id_set_.clear();
  right_candidate_obstacle_id_set_.clear();
  is_need_road_boundary_ = false;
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

  if (internal_->planning_status().scenario_status().scenario_type() ==
      pnc::ScenarioType::PLATOON_TOLL_GATE) {
    AINFO << "In PLATOON_TOLL_GATE scenario, skip lateral shift.";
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

  lateral_safe_buff_ = CalculateLateralSafeBuffer(*frame);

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
  ADEBUG << "left_candidate_shift_distance = " << left_candidate_shift_distance
         << ", right_candidate_shift_distance = "
         << right_candidate_shift_distance;

  // 5. Select shift direction
  LateralShiftStatus::Type candidate_type = LateralShiftStatus::NONE;
  double candidate_shift_distance = 0.0;

  SelectShiftDirection(*reference_line_info, left_candidate_shift_distance,
                       right_candidate_shift_distance, &candidate_type,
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
  internal_->mutable_planning_status()
      ->mutable_lateral_shift_status()
      ->set_emergency_shift(is_emergency_shift_);

  ResetLastFrameInfo();
}

void LateralShiftDecider::ResetLastFrameInfo() {
  if (reference_line_info_ == nullptr) {
    last_reference_line_id_ = "";
  } else {
    last_reference_line_id_ = 
        reference_line_info_->reference_line().id();
  }
  last_lane_shift_direction_ = 
      internal_->planning_status().lateral_shift_status().type();
  last_lane_shift_distance_ = 
      internal_->planning_status().lateral_shift_status().distance_m();
}

bool LateralShiftDecider::UpdateADCState(
    const ReferenceLineInfo& reference_line_info, const Frame& frame) {
  // is_emergency_shift_ = false;
  const ReferenceLine& reference_line =
      reference_line_info.reference_line();
  const pnc::TrajectoryPoint& planning_start_point =
      frame.planning_start_point();
  pnc::FrenetFramePoint adc_sl_info =
      reference_line.GetFrenetPoint(planning_start_point.path_point());
  adc_frenet_s_ = adc_sl_info.s();
  adc_frenet_l_ = adc_sl_info.l();
  adc_speed_ = planning_start_point.v();
  ego_speed_ = pnc::TruckStateProvider::speed();
      // reference_line_info.truck_state().tractor_state().linear_velocity();
  ADEBUG << "adc_frenet_s: " << adc_frenet_s_ 
         << ", adc_frenet_l: " << adc_frenet_l_ 
         << ", adc_speed: " << adc_speed_;
  // AERROR << "speed error: "
  //        << adc_speed_ - reference_line_info.truck_state()
  //                            .tractor_state()
  //                            .linear_velocity();
  adc_frenet_start_s_ = adc_frenet_s_ - pnc::TruckConfigProvider::GetConfig().tractor_config().back_overhang_length();
  adc_frenet_end_s_ = adc_frenet_s_ + pnc::TruckConfigProvider::GetConfig().tractor_config().rear_axle_to_center()
      + pnc::TruckConfigProvider::GetConfig().tractor_config().front_edge_to_center();
  if (reference_line_info.truck_state().trailer_state_valid()) {
    ADEBUG << "Trailer state is valid.";
    double tractor_heading =
        reference_line_info.truck_state().tractor_state().heading();
    double trailer_heading =
        reference_line_info.truck_state().trailer_state().heading();
    ADEBUG << "Trailer heading is " << trailer_heading << ", Tractor_heading is "
           << tractor_heading;
    adc_frenet_start_s_ = adc_frenet_s_ -
        pnc::TruckConfigProvider::GetConfig().trailer_config().length() -
        pnc::TruckConfigProvider::GetConfig().tractor_config().back_overhang_length();
    // if (std::fabs(trailer_heading - tractor_heading) > M_PI / 6.0) {
    //   AERROR << "Trailer and tractor heading error is too large.";
    //   return false;
    // }
  } else {
    ADEBUG << "Trailer state is invalid.";
  }

  PlatoonInNarrowLane();
  return true;
}

void LateralShiftDecider::PlatoonInNarrowLane() {
  if (internal_->planning_status().scenario_status().stage_type() != 
          pnc::StageType::PLATOON_FOLLOW_STAGE) {
    is_platoon_in_narrow_lane_ = false;
    return;
  }

  // constexpr double kStartX = -1032.64;
  // constexpr double kStartY = -224.01;
  // constexpr double kEndX = -1114.63;
  // constexpr double kEndY = -223.84;

  // double ego_x = pnc::TruckStateProvider::global_localize_pose().x;
  // double ego_y = pnc::TruckStateProvider::global_localize_pose().y;
  
  // longitude: 119.94517234312919, latitude: 31.020100639108133
  constexpr double kStartX = 781163.4859978464;  
  constexpr double kStartY = 3435555.640773805;
  // longitude: 119.94422503131754, latitude: 31.020107879286748
  constexpr double kEndX = 781072.9911636142;    
  constexpr double kEndY = 3435554.0452820426;

  double ego_x = pnc::TruckStateProvider::utm_localize_pose().x;
  double ego_y = pnc::TruckStateProvider::utm_localize_pose().y;

  double dot1 = (ego_x - kStartX) * (kEndX - kStartX) + (ego_y - kStartY) * (kEndY - kStartY);
  double dot2 = (ego_x - kEndX) * (kStartX - kEndX) + (ego_y - kEndY) * (kStartY - kEndY);
  if (dot1 < 1e-5 || dot2 < 1e-5) {
    is_platoon_in_narrow_lane_ = false;
    return;
  }
  
  double dis = std::numeric_limits<double>::max();
  double dx = kEndX - kStartX;
  double dy = kEndY - kStartY;
  double len2 = dx * dx + dy * dy;
  if (len2 < 0.1) {
    dis = std::hypot(ego_x - kStartX, ego_y - kStartY);
  } else {
    double t = ((ego_x - kStartX) * dx + (ego_y - kStartY) * dy) / len2;
    if (t < 1e-5) {
      dis = std::hypot(ego_x - kStartX, ego_y - kStartY);
    } else if (t > 1.0 - 1e-5) {
      dis = std::hypot(ego_x - kEndX, ego_y - kEndY);
    } else {
      double proj_x = kStartX + t * dx;
      double proj_y = kStartY + t * dy;
      dis = std::hypot(ego_x - proj_x, ego_y - proj_y);
    }
  }

  if (dis > 1.0 + 1e-5) {
    is_platoon_in_narrow_lane_ = false;
  } else {
    is_platoon_in_narrow_lane_ = true;
  }
}

double LateralShiftDecider::CalculateLateralSafeBuffer(const Frame& frame) {
  double lat_safe_buff = task_config_.lat_safe_buff();
  (void)frame;
  // auto stage_type = internal_->planning_status().scenario_status().stage_type();
  // if (stage_type == pnc::StageType::PLATOON_FOLLOW_STAGE ||
  //     stage_type == pnc::StageType::VEHICLE_FOLLOW_STAGE) {
  //   if (internal_->planning_status().lane_change_status().status() !=
  //       LaneChangeStatus::LANE_CHANGE) {
  //     auto chassis_info = frame.GetChassisInfo();
  //     if (chassis_info != nullptr && chassis_info->has_vehicle_body_info() &&
  //         (chassis_info->vehicle_body_info().left_turn_signal() ||
  //          chassis_info->vehicle_body_info().right_turn_signal())) {
  //       lat_safe_buff += 0.5;
  //       lat_safe_buff = std::min(lat_safe_buff, 1.0);
  //     }
  //   }
  // }
  
  constexpr double kLowSpeed = 5.0; // m/s (~18 km/h)
  constexpr double kHighSpeed = 10.0; // m/s (~36 km/h)
  constexpr double kLowSpeedRatio = 0.8; // 80% of the original buffer at low speed

  double ratio = 1.0;
  if (ego_speed_ <= kLowSpeed) {
    ratio = kLowSpeedRatio;
  } else if (ego_speed_ >= kHighSpeed) {
    ratio = 1.0;
  } else {
    ratio = kLowSpeedRatio + (ego_speed_ - kLowSpeed) / (kHighSpeed - kLowSpeed) * (1.0 - kLowSpeedRatio);
  }
  lat_safe_buff = lat_safe_buff * ratio;
  ADEBUG << "ego_speed: " << ego_speed_ << ", ratio: " << ratio 
          << ", lat_safe_buff: " << lat_safe_buff;

  if (is_platoon_in_narrow_lane_) {
    lat_safe_buff = 0.3;
    ADEBUG << "platoon_in_narrow_lane, lat_safe_buff: " << lat_safe_buff;
  } 

  if (!frame_->IsCurrentLaneMarkingValid()) {
    lat_safe_buff = 0.4;
    ADEBUG << "Map invalid (lane marking invalid), lat_safe_buff: " << lat_safe_buff;
  } else {
    auto cur_lane_info_ptr = frame_->GetCurrentReferenceLineInfo();
    if (cur_lane_info_ptr != nullptr &&
        (cur_lane_info_ptr->reference_line().is_right_turn_lane() ||
         IsRightTurnBeforeADC() || IsADCInRightTurn())) {
      lat_safe_buff = 0.4;
      ADEBUG << "Right turn scenario, lat_safe_buff: " << lat_safe_buff;
    }
  }

  return lat_safe_buff;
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
    if (IsSkipInFollowModel(*obstacle)) {
      continue;
    }

    if (obstacle->is_occ()) {
      continue;
    }

    const auto& obj_sl_boundary = obstacle->sl_boundary();
    ADEBUG << "obst: " << obstacle->id()
          << ", l: " << obj_sl_boundary.start_l() << " ~ " << obj_sl_boundary.end_l()
          << ", s: " << obj_sl_boundary.start_s() << " ~ " << obj_sl_boundary.end_s();

    SLBoundary obj_predicted_sl_boundary;
    GetPredictedObstacleSlBoundary(reference_line_info, *obstacle, &obj_predicted_sl_boundary);
    ADEBUG << "obstacle predict l: " << obj_predicted_sl_boundary.start_l()
           << " ~ " << obj_predicted_sl_boundary.end_l(); 

    if (IsBackVehicleInvade(*obstacle, obj_predicted_sl_boundary)) {
      ADEBUG << "obstacle " << obstacle->id() << " is back of Ego, Invade ignore.";
      continue;
    }

    if (obstacle->id() == target_id_ && ego_speed_ > obstacle->speed() + 2.0 &&
        (std::fabs(adc_frenet_start_s_ - obj_sl_boundary.end_s()) < task_config_.keep_shift_distance() ||
         std::fabs(adc_frenet_end_s_ - obj_sl_boundary.start_s()) < task_config_.keep_shift_distance())) {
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
    } else if (obj_sl_boundary.end_s() < 
               adc_frenet_start_s_ - task_config_.backward_detection_zone_min()) {
      ADEBUG << "Back obstacle (id:" << obstacle->id()
             << ", end_s:" << obj_sl_boundary.end_s()
             << ", ego_start_s: " << adc_frenet_start_s_;
      continue;
    } else if (obj_sl_boundary.start_s() >
               adc_frenet_s_ + task_config_.forward_check_distance()) {  // 150
      ADEBUG << "Front obstacle (id:" << obstacle->id()
             << ", start_s:" << obj_sl_boundary.start_s()
             << ") is far from ADC.";
      continue;
    } else if (obj_sl_boundary.end_s() < adc_frenet_s_ &&
               obstacle->perception_obstacle().type() == pnc::PerceptionObstacle::VEHICLE &&
               obstacle->perception_obstacle().width() < 0.2 &&
               obstacle->perception_obstacle().length() < 0.2) {
      ADEBUG << "Fake vehicle obstacle at the back, skip it. obstacle id: "
             << obstacle->id();
      continue;
    // } else if (obj_sl_boundary.end_s() < adc_frenet_start_s_) {
    //   ADEBUG << "Back obstacle id:" << obstacle->id();
    //   continue;
    } else if (obj_sl_boundary.end_s() > adc_frenet_start_s_ &&
               obj_sl_boundary.start_s() < adc_frenet_end_s_ &&
               obstacle->speed() > adc_speed_ + 20.0 / 3.6) {
      ADEBUG << "obstacle (id: " << obstacle->id() << ") is overlap with Ego, but speed is greater than ego 20kph.";
      // If this is the current target, keep the shift status instead of ignoring
      if (obstacle->id() == target_id_) {
        ADEBUG << "Keep lateral shift for current target obstacle (id: " << obstacle->id() << ").";
      } else {
        continue;
      }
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
    AmendLaneWidth(&lane_width_left, &lane_width_right);
    
    double invade_ego_lane_buffer = obstacle->is_static() ? 0.0 : 0.3;
    ADEBUG << ", right_lane_width: " << lane_width_right << ", left_lane_width: " << lane_width_left
           << ", invade_ego_lane_buffer: " << invade_ego_lane_buffer 
           << ", lateral_safe_buff: " << lateral_safe_buff_;
    
    if (obj_predicted_sl_boundary.start_l() * obj_predicted_sl_boundary.end_l() < pnc::kMathEpsilon) {
      ADEBUG << "Obstacle is cross reference line.";
      continue;
    } else if (obj_predicted_sl_boundary.start_l() > lane_width_left + lateral_safe_buff_ + 0.2 || // -msj
               obj_predicted_sl_boundary.end_l() < -lane_width_right - lateral_safe_buff_ - 0.2) { // -msj
      ADEBUG << "Lateral obstacle (id:" << obstacle->id()
             << ", predict l:" << obj_predicted_sl_boundary.start_l() << "~"
             << obj_predicted_sl_boundary.end_l() << ") is far from ADC.";
      continue;
    } else if ((obj_predicted_sl_boundary.start_l() > -lane_width_right &&
                obj_predicted_sl_boundary.start_l() < lane_width_left - invade_ego_lane_buffer) ||
               (obj_predicted_sl_boundary.end_l() > -lane_width_right + invade_ego_lane_buffer &&
                obj_predicted_sl_boundary.end_l() < lane_width_left)) {
      ADEBUG << "Lateral obstacle (id:" << obstacle->id()
             << ", predict l:" << obj_predicted_sl_boundary.start_l() << "~"
             << obj_predicted_sl_boundary.end_l() << ") is in current lane.";
      if (target_id_ != obstacle->id()) {
        continue;
      }
      ADEBUG << "Continue lateral shift for the same obstacle.";
    } 

    if (obj_sl_boundary.start_s() > adc_frenet_end_s_ + 20.0 &&
        obstacle->speed() > ego_speed_ + 2.0) {
      constexpr double kTTC = 1.0; //s
      double safe_dis = (obstacle->speed() - ego_speed_) * kTTC;
      if (obj_sl_boundary.start_s() > adc_frenet_end_s_ + 20.0 + safe_dis &&
          (obj_predicted_sl_boundary.start_l() > lane_width_left + lateral_safe_buff_ || // -msj
           obj_predicted_sl_boundary.end_l() < -lane_width_right - lateral_safe_buff_ || // -msj 
           obj_sl_boundary.start_l() > lane_width_left + lateral_safe_buff_ || // -msj
           obj_sl_boundary.end_l() < -lane_width_right - lateral_safe_buff_)) { // -msj
        ADEBUG << "Obstacle is faster than ego, may invade little, ignore.";
        continue;
      }
    }

    if (obj_sl_boundary.end_s() > adc_frenet_end_s_ + 10.0 && 
        obstacle->speed() > ego_speed_ + 2.0) {
      if (obj_sl_boundary.start_l() > lane_width_left + lateral_safe_buff_ || // -msj
          obj_sl_boundary.end_l() < -lane_width_right - lateral_safe_buff_) { // -msj
        ADEBUG << "Obstacle is faster than ego, may invade little, ignore.";
        continue;
      }
    }

    ADEBUG << "obstacle (id: " << obstacle->id() 
           << ", l: " << obj_predicted_sl_boundary.start_l() 
           << "~" << obj_predicted_sl_boundary.end_l() << ") is in Lateral attention range. "
           << "Next judge whether in Longitudinal range.";

    double distance_to_bound = std::numeric_limits<double>::max();
    if (IsNeedPayAttention(*obstacle, reference_line_info)) {
      ADEBUG << "Need pay attention to obstacle (id: " << obstacle->id() << ").";
      if (obj_predicted_sl_boundary.start_l() + obj_predicted_sl_boundary.end_l() > 0) {
        distance_to_bound = obj_predicted_sl_boundary.start_l() - lane_width_left;
        left_candidate_obstacles.insert(
            std::pair<double, std::string>(distance_to_bound, obstacle->id()));
        ADEBUG << "Distacne to left lane bound is " << distance_to_bound
               << " less than " << lateral_safe_buff_ + 0.2; // -msj
        left_candidate_obstacle_id_set_.insert(obstacle->id());
      } else {
        distance_to_bound = -obj_predicted_sl_boundary.end_l() - lane_width_right;
        right_candidate_obstacles.insert(
            std::pair<double, std::string>(distance_to_bound, obstacle->id()));
        ADEBUG << "Distacne to right lane bound is " << distance_to_bound
               << " less than " << lateral_safe_buff_ + 0.2; // -msj
        right_candidate_obstacle_id_set_.insert(obstacle->id());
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

bool LateralShiftDecider::IsSkipInFollowModel(const Obstacle& obstacle) {
  auto stage_type = internal_->planning_status().scenario_status().stage_type();
  const Obstacle* lv_ptr = nullptr;
  if (stage_type == pnc::StageType::PLATOON_FOLLOW_STAGE) {
    if (LeadVehicle::Instance()->is_valided()) {
      lv_ptr = LeadVehicle::Instance()->obstacle_ptr().get();
    }
  } else if (stage_type == pnc::StageType::VEHICLE_FOLLOW_STAGE) {
    if (TargetVehicle::Instance()->has_target_vehicle()) {
      lv_ptr = TargetVehicle::Instance()->target_vehicle_obstacle();
    }
  }

  if (lv_ptr == nullptr) {
    return false;
  }

  double lv_x = lv_ptr->perception_obstacle().position().x();
  if (lv_x <= 5.0) {
    return false;
  }

  double lv_length = lv_ptr->perception_obstacle().length();
  double obs_x = obstacle.perception_obstacle().position().x();
  double obs_length = obstacle.perception_obstacle().length();

  if (IsSameDirection(obstacle)) {
    return obs_x + obs_length / 2.0 > lv_x - lv_length / 2.0 - 0.5;
  } else {
    return obs_x - obs_length / 2.0 > lv_x + lv_length / 2.0;
  }
}

bool LateralShiftDecider::GetPredictedObstacleSlBoundary(
    const ReferenceLineInfo& reference_line_info, 
    const Obstacle& obstacle,
    SLBoundary* const predicted_sl_boundary,
    const double max_encounter_time) {
  if (obstacle.is_static() || !obstacle.HasTrajectory()) {
    *predicted_sl_boundary = obstacle.sl_boundary();
    return true;
  }

  double front_dist_to_obst = obstacle.sl_boundary().start_s() - adc_frenet_end_s_;
  double back_dist_to_obst = adc_frenet_start_s_ - obstacle.sl_boundary().end_s();
  double encounter_time = std::numeric_limits<double>::max();

  if (IsSameDirection(obstacle)) {
    if (front_dist_to_obst > 0.0) {
      if (adc_speed_ > std::fabs(obstacle.speed())) {
        encounter_time = front_dist_to_obst / (adc_speed_ - std::fabs(obstacle.speed()));
      } else {
        encounter_time = 0.0;
      }
    } else if (back_dist_to_obst > 0.0) {
      if (adc_speed_ < std::fabs(obstacle.speed())) {
        encounter_time = back_dist_to_obst / (std::fabs(obstacle.speed() - adc_speed_));
      } else {
        encounter_time = std::numeric_limits<double>::max();
      }
    } else {
      encounter_time = 0.0;
    }
  } else {
    if (front_dist_to_obst > 0.0) {
      encounter_time =
          front_dist_to_obst / (adc_speed_ + std::fabs(obstacle.speed()));
    } else if (back_dist_to_obst > 0.0) {
      encounter_time = std::numeric_limits<double>::max();
    } else {
      encounter_time = 0.0;
    }
  }

  ADEBUG << "obst: " << obstacle.id() << ", encounter_time: " << encounter_time;
  encounter_time = std::min(encounter_time, max_encounter_time);

  const pnc::Box2d bounding_box = obstacle.GetBoundingBoxAtTime(encounter_time);
  // ADEBUG << "obst: " << obstacle.id() 
  //        << ", box info: " << bounding_box.DebugString();
  if (!reference_line_info.reference_line().GetSLBoundary(
          bounding_box, predicted_sl_boundary)) {
    *predicted_sl_boundary = obstacle.sl_boundary();
  }
  return true;
}

bool LateralShiftDecider::IsBackVehicleInvade(
    const Obstacle& obstacle,
    const SLBoundary& pre_ls_boundary) {
  (void)pre_ls_boundary;
  const auto& current_sl_boundary = obstacle.sl_boundary();
  if (current_sl_boundary.end_s() > adc_frenet_end_s_ + 3.0) {
    return false;
  }
  
  bool is_same_direction = IsSameDirection(obstacle);
  if (current_sl_boundary.end_s() < adc_frenet_start_s_ - 10.0 && 
      (!is_same_direction ||
       (is_same_direction && ego_speed_ > obstacle.speed()))) {
    return true;
  }
  
  double lane_width_left = task_config_.default_lane_width() / 2.0;
  double lane_width_right = task_config_.default_lane_width() / 2.0;
  if (!reference_line_info_->reference_line().GetLaneWidth(
           adc_frenet_start_s_, &lane_width_left, &lane_width_right)) {
    lane_width_left = task_config_.default_lane_width() / 2.0;
    lane_width_right = task_config_.default_lane_width() / 2.0;
  }
  AmendLaneWidth(&lane_width_left, &lane_width_right);

  if (current_sl_boundary.start_l() > lane_width_left + lateral_safe_buff_ + 0.2 || // -msj
      current_sl_boundary.end_l() < -lane_width_right - lateral_safe_buff_ - 0.2) { // -msj
    return true;
  }

  if ((current_sl_boundary.start_l() > lane_width_left + lateral_safe_buff_ || // -msj
       current_sl_boundary.end_l() < -lane_width_right - lateral_safe_buff_) && // -msj
       (!is_same_direction || (is_same_direction && ego_speed_ > obstacle.speed() + 2.0))) {
    return true;
  }

  return false;
}

bool LateralShiftDecider::IsNeedPayAttention(
    const Obstacle& obstacle,
    const ReferenceLineInfo& reference_line_info) const {
  const auto& obj_sl_boundary = obstacle.sl_boundary();
  double detection_distance = task_config_.forward_detection_zone_min() +
      task_config_.forward_detection_time_length() * adc_speed_;

  if (obstacle.is_static() && obstacle.speed() < 0.5) {
    bool is_in_detection_zone =
        (obj_sl_boundary.start_s() - adc_frenet_end_s_ < detection_distance) &&
        (adc_frenet_start_s_ - obj_sl_boundary.end_s() < 0.0);
    ADEBUG << "Detection longitudinal zone is ("
           << adc_frenet_start_s_ << " ~ " 
           << adc_frenet_end_s_ + detection_distance
           << ")";
    ADEBUG << "obstacle (id: " << obstacle.id()
           << ") is static, is in detection zone ? "
           << (is_in_detection_zone ? "YES." : "NO.");
    return is_in_detection_zone;
  }
  
  if (IsJaywalkingPedestrian(obstacle, reference_line_info)) {
    return false;
  }

  bool is_same_direction = IsSameDirection(obstacle);
  double heading_difference = std::fabs(pnc::NormalizeAngle(
      obstacle.perception_obstacle().heading() -
      reference_line_info.truck_state().tractor_state().heading()));
  ADEBUG << "obstacle_moving_direction: " << obstacle.perception_obstacle().heading()
         << ", vehicle_moving_direction: " << reference_line_info.truck_state().tractor_state().heading()
         << ", heading_difference: " << heading_difference;

  const double ego_v = adc_speed_;
  const double obj_v = std::fabs(obstacle.speed());

  ADEBUG << "ego speed: " << ego_v << ", obj speed: " << obj_v;
  ADEBUG << "Obstacle is same direction with ego ? " 
         << (is_same_direction ? "YES." : "NO.");
  ADEBUG << "obj_sl_boundary.start_s(): " << obj_sl_boundary.start_s()
         << ", obj_sl_boundary.end_s(): " << obj_sl_boundary.end_s()
         << ", adc_frenet_s_ " << adc_frenet_s_ << ", adc_frenet_start_s_: " << 
         adc_frenet_start_s_ << ", adc_frenet_end_s_: " << adc_frenet_end_s_; 
  ADEBUG << "task_config_.check_time_on_same_direction: "
         << task_config_.check_time_on_same_direction(); //5s
  ADEBUG << "task_config_.check_time_on_opposite_direction: "
         << task_config_.check_time_on_opposite_direction();

  if (is_same_direction && obj_sl_boundary.end_s() > adc_frenet_start_s_ && obj_v < ego_v + 3.0) {
    // obj is ahead of ego, same direction
    double attention_distance = task_config_.forward_detection_zone_min() +
        (ego_v - obj_v) * task_config_.check_time_on_same_direction();
    attention_distance =
        std::max(attention_distance, task_config_.forward_detection_zone_min());
    if (obj_v < ego_v) {
      if (obj_sl_boundary.start_s() - adc_frenet_end_s_ < attention_distance) {
        ADEBUG << "ego caught up with a slower obj in pay attention distance with same "
                  "direction.";
        return true;
      }
    } else {
      if (obj_sl_boundary.start_s() < adc_frenet_end_s_) {
        ADEBUG << "ego caught up with a faster obj in pay attention distance with same direction.";
        return true;
      }
    }
    ADEBUG << "Obstalce is out of attention range: " << attention_distance 
           << " m, with same direction.";
  } else if (!is_same_direction && obj_sl_boundary.start_s() > adc_frenet_s_) {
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
             ((is_same_direction && ego_v > obj_v &&
               adc_frenet_start_s_ - obj_sl_boundary.end_s() < task_config_.keep_shift_distance()) ||
              (is_same_direction && ego_v <= obj_v &&
               adc_frenet_end_s_ > obj_sl_boundary.start_s() - task_config_.keep_shift_distance()) ||
              (!is_same_direction && obj_sl_boundary.end_s() > adc_frenet_start_s_))) {
    ADEBUG << "Obstalce " << obstacle.id() << " is need pay attention.";
    return true;
  } else if (is_same_direction &&
             (obj_sl_boundary.end_s() > adc_frenet_start_s_ &&
              obj_sl_boundary.start_s() < adc_frenet_end_s_)) {
    ADEBUG << "Same direction, parral with ego.";
    return true;
  }
  return false;
}

bool LateralShiftDecider::IsJaywalkingPedestrian(
    const Obstacle& obstacle,
    const ReferenceLineInfo& reference_line_info) const {
  constexpr double regular_speed_threshold = 0.5;
  if (obstacle.perception_obstacle().type() ==
      pnc::PerceptionObstacle::PEDESTRIAN) {
    auto ref_point = reference_line_info.reference_line().GetReferencePoint(
        obstacle.perception_obstacle().position().x(),
        obstacle.perception_obstacle().position().y());
    pnc::Vec2d obst_velocity_vec(obstacle.perception_obstacle().velocity().x(),
                                 obstacle.perception_obstacle().velocity().y());
    pnc::Vec2d ref_line_direction =
        pnc::Vec2d::CreateUnitVec2d(ref_point.theta());
    ADEBUG << "obst heading: " << obstacle.perception_obstacle().heading()
           << ", ref_point.theta(): " << ref_point.theta()
           << ", v_x: " << obstacle.perception_obstacle().velocity().x()
           << ", v_y: " << obstacle.perception_obstacle().velocity().y();
    ref_line_direction.Normalize();
    double velocity_regular = ref_line_direction.CrossProd(obst_velocity_vec);
    ADEBUG << "pedestrian's speed: " << obstacle.speed()
           << ", regular speed: " << velocity_regular;
    if (std::fabs(velocity_regular) > regular_speed_threshold) {
      ADEBUG << "encounter a jaywalking pedestrian";
      return true;
    }
  }
  return false;
}

double LateralShiftDecider::CalculateShiftDistances(
    const LateralShiftStatus::Type& type,
    const double distance_to_bound) {
  auto stage_type = internal_->planning_status().scenario_status().stage_type();
  double lateral_shift_distance_max = task_config_.lateral_shift_distance_max();
  if (distance_to_bound < -1e-5) {
    lateral_shift_distance_max = 1.0;
  }

  double origin_shift_distance = lateral_safe_buff_ - distance_to_bound;
  origin_shift_distance = std::min(origin_shift_distance, lateral_shift_distance_max); 
  origin_shift_distance = std::max(origin_shift_distance, 0.0);

  const double lane_width = std::fmin(reference_line_info_->reference_line().lane_width() / 2.0, 2.5);
  double adc_width = pnc::TruckConfigProvider::GetConfig().tractor_config().width() / 2.0;

  // TODO: need to check road boundary type
  double buffer = 0.0;
  if (stage_type != pnc::StageType::PLATOON_FOLLOW_STAGE &&
      stage_type != pnc::StageType::VEHICLE_FOLLOW_STAGE) {
    buffer = ((type == LateralShiftStatus::RIGHT && IsADCInRightMostLane()) ||
              (type == LateralShiftStatus::LEFT && IsADCInLeftMostLane())) ? 0.1 : 0.05;
  } else {
    buffer = ((type == LateralShiftStatus::RIGHT && IsADCInRightMostLane()) ||
              (type == LateralShiftStatus::LEFT && IsADCInLeftMostLane())) ? 0.1 : 0.05;
  }
  double shift_distance = std::fmin(origin_shift_distance, lane_width - adc_width - buffer);
  shift_distance = std::max(shift_distance, 0.0);
  ADEBUG << "origin_shift_distance: " << lateral_safe_buff_ << " - " 
         << distance_to_bound << " = " << origin_shift_distance
         << ", shift_distance: " << shift_distance;
  ConstraintShiftWithLanes(type, &shift_distance, origin_shift_distance, distance_to_bound);

  return shift_distance;
}

void LateralShiftDecider::ConstraintShiftWithLanes(
    const LateralShiftStatus::Type& type,
    double* const shift_distance,
    const double origin_shift_distance,
    const double distance_to_bound) {
  if (LeadVehicle::Instance()->is_valided() &&
      LeadVehicle::Instance()->lane_change_direction() != pnc::TurnSignal::TURN_NONE) {
    return;
  }
  if (type == LateralShiftStatus::NONE) {
    return;
  }
  if (!frame_->IsCurrentLaneMarkingValid()) {
    *shift_distance = std::fmin(*shift_distance, 0.3);
    ADEBUG << "Map invalid (lane marking invalid), max shift distance is 0.3 m.";
    return;
  } 
  auto cur_lane_info_ptr = frame_->GetCurrentReferenceLineInfo();
  if (cur_lane_info_ptr == nullptr) {
    return;
  } 

  constexpr double kLookForward = 10.0;
  double look_forward_s = adc_frenet_end_s_ + kLookForward;
  auto look_forward_pt = reference_line_info_->reference_line().GetReferencePoint(look_forward_s);
  pnc::Vec2d look_forward_vec(look_forward_pt.x(), look_forward_pt.y());
  pnc::SLPoint look_forward_sl_pt;
  if (!cur_lane_info_ptr->reference_line().XYToSL(look_forward_vec, &look_forward_sl_pt)) {
    return;
  }
  ADEBUG << "look_forward_sl_pt.s()=" << look_forward_sl_pt.s() 
         << ", look_forward_sl_pt.l()=" << look_forward_sl_pt.l();

  pnc::FrenetFramePoint adc_sl_info = cur_lane_info_ptr->reference_line().
      GetFrenetPoint(frame_->planning_start_point().path_point()); 
  ADEBUG << "adc_sl_info.l: " << adc_sl_info.l() << ", adc_sl_info.s: " << adc_sl_info.s();

  if (std::fabs(look_forward_sl_pt.l()) > 2.0) {
    ADEBUG << "Lead Vehicle Far from Lane.";
    if (cur_lane_info_ptr->reference_line().is_right_turn_lane() ||
              IsRightTurnBeforeADC() || IsADCInRightTurn()) {
      *shift_distance = std::fmin(*shift_distance, 0.3);
      ADEBUG << "Right turn scenario, max shift distance is 0.3 m.";
    }    
    return;
  }

  // Compensate for lead vehicle lateral offset when shifting away from LV
  if (distance_to_bound < std::numeric_limits<double>::max() / 2.0 &&
      origin_shift_distance - *shift_distance > 0.1) {
    double lv_offset_comp = std::fmin(std::fabs(look_forward_sl_pt.l()) * 0.8, 0.5);
    if (type == LateralShiftStatus::LEFT && look_forward_sl_pt.l() < -0.1) {
      *shift_distance = std::fmin(origin_shift_distance, *shift_distance + lv_offset_comp);
      ADEBUG << "LV offset right by " << std::fabs(look_forward_sl_pt.l()) << " m, boost left shift: "
             << origin_shift_distance << " -> " << *shift_distance;
    } else if (type == LateralShiftStatus::RIGHT && look_forward_sl_pt.l() > 0.1) {
      *shift_distance = std::fmin(origin_shift_distance, *shift_distance + lv_offset_comp);
      ADEBUG << "LV offset left by " << look_forward_sl_pt.l() << " m, boost right shift: " 
             << origin_shift_distance << " -> " << *shift_distance;
    }
  }
  double shift_distance_comp = *shift_distance;

  // lane constraint
  double adc_width = pnc::TruckConfigProvider::GetConfig().tractor_config().width() / 2.0;
  const double lane_width = std::fmin(cur_lane_info_ptr->reference_line().lane_width() / 2.0, 2.5); 

  if (type == LateralShiftStatus::RIGHT && IsADCInRightMostLane()) {
    ADEBUG << "ADC in Right Most Lane. Shift Right. Origin Shift distance: " << (*shift_distance);
    *shift_distance = std::fmin(*shift_distance, lane_width + look_forward_sl_pt.l() - adc_width - 0.2);
    // *shift_distance = std::fmin(*shift_distance, lane_width + adc_sl_info.l() - adc_width - 0.2);
    *shift_distance = std::fmax(*shift_distance, 0.0);
    ADEBUG << "current lane width: " << lane_width << 
    ", after lane constraint, final shift distance: " << (*shift_distance);
  }

  if (type == LateralShiftStatus::LEFT && IsADCInLeftMostLane()) {
    ADEBUG << "ADC in Left Most Lane. Shift Left. Origin Shift distance: " << (*shift_distance);
    *shift_distance = std::fmin(*shift_distance, lane_width - look_forward_sl_pt.l() - adc_width - 0.2);
    // *shift_distance = std::fmin(*shift_distance, lane_width - adc_sl_info.l() - adc_width - 0.2);
    *shift_distance = std::fmax(*shift_distance, 0.0);
    ADEBUG << "current lane width: " << lane_width 
           << ", after lane constraint, final shift distance: " << (*shift_distance);
  }

  // road constraint
  if (shift_distance_comp - *shift_distance > 0.1) {
    double left_road_width = 0.0;
    double right_road_width = 0.0;
    if (!cur_lane_info_ptr->reference_line().GetRoadWidth(
             look_forward_sl_pt.s(), &left_road_width, &right_road_width)) {
      ADEBUG << "Failed get road width.";
      return;
    }
    ADEBUG << "left_road_width=" << left_road_width << ", right_road_width=" << right_road_width;

    is_need_road_boundary_ = true;

    if (type == LateralShiftStatus::RIGHT && IsADCInRightMostLane()) {
      // *shift_distance = std::fmin(shift_distance_comp, right_road_width + look_forward_sl_pt.l() - adc_width - 0.5);
      *shift_distance = std::fmin(*shift_distance, right_road_width + look_forward_sl_pt.l() - adc_width - 0.5);
      // *shift_distance = std::fmin(*shift_distance, right_road_width + adc_sl_info.l() - adc_width - 0.5);
      *shift_distance = std::fmax(*shift_distance, 0.0);
      ADEBUG << "after road constraint, final shift distance: " << (*shift_distance);
    }

    if (type == LateralShiftStatus::LEFT && IsADCInLeftMostLane()) {
      // *shift_distance = std::fmin(shift_distance_comp, left_road_width - look_forward_sl_pt.l() - adc_width - 0.5);
      *shift_distance = std::fmin(*shift_distance, left_road_width - look_forward_sl_pt.l() - adc_width - 0.5);
      // *shift_distance = std::fmin(*shift_distance, left_road_width - adc_sl_info.l() - adc_width - 0.5);
      *shift_distance = std::fmax(*shift_distance, 0.0);
      ADEBUG << "after road constraint, final shift distance: " << (*shift_distance);
    }
  }

  if (cur_lane_info_ptr->reference_line().is_right_turn_lane() ||
               IsRightTurnBeforeADC() || IsADCInRightTurn()) {
    *shift_distance = std::fmin(*shift_distance, 0.3);
    ADEBUG << "Right turn scenario, max shift distance is 0.3 m.";
  }
}

void LateralShiftDecider::SelectShiftDirection(
    const ReferenceLineInfo& reference_line_info,
    const double lateral_shift_distance_left,
    const double lateral_shift_distance_right,
    LateralShiftStatus::Type* const candidate_type,
    double* const candidate_shift_distance) {
  constexpr double kMyEpsilon = 0.01;
  target_id_ = "";
  if (lateral_shift_distance_left > kMyEpsilon &&
      lateral_shift_distance_right > kMyEpsilon) {
    const Obstacle* left_obstacle =
        reference_line_info.path_decision().Find(left_target_id_);
    const Obstacle* right_obstacle =
        reference_line_info.path_decision().Find(right_target_id_);
      // ADEBUG << "adc_speed_: " << adc_speed_
      //        << ", left speed: " << left_obstacle->speed()
      //        << ", right speed: " << right_obstacle->speed();
    if (left_obstacle && right_obstacle) {
      auto left_obst_sl_boundary = left_obstacle->sl_boundary();
      auto right_obst_sl_boundary = right_obstacle->sl_boundary();
      // ADEBUG << "left, start_s: " << left_obst_sl_boundary.start_s()
      //        << ", end_s : " << left_obst_sl_boundary.end_s();
      // ADEBUG << "right, start_s: " << right_obst_sl_boundary.start_s()
      //        << ", end_s: " << right_obst_sl_boundary.end_s();
      double dist_to_left_obst = left_obst_sl_boundary.start_s() - adc_frenet_end_s_;
      double dist_to_right_obst = right_obst_sl_boundary.start_s() - adc_frenet_end_s_;
      // ADEBUG << "dist_to_left_obst: " << dist_to_left_obst
      //        << ", dist_to_right_obst: " << dist_to_right_obst;      
      bool is_same_direction_left = IsSameDirection(*left_obstacle);
      bool is_same_direction_right = IsSameDirection(*right_obstacle);
      // ADEBUG << "is_same_direction_left: " << is_same_direction_left
      //        << ", is_same_direction_right: " << is_same_direction_right;
      // ADEBUG << "left_heading_difference: " << left_heading_difference
      //        << ", right_heading_difference: " << right_heading_difference;

      double encounter_time_left = std::numeric_limits<double>::max();
      double encounter_time_right = std::numeric_limits<double>::max();
      if (is_same_direction_left) {
        if (dist_to_left_obst > 0.0) {
          if (adc_speed_ > std::fabs(left_obstacle->speed())) {
            encounter_time_left =
                dist_to_left_obst / (adc_speed_ - std::fabs(left_obstacle->speed()));
          }
        } else {
          encounter_time_left = 0.0;
        }
      } else {
        encounter_time_left =
            dist_to_left_obst / (adc_speed_ + std::fabs(left_obstacle->speed()));
      }
      if (is_same_direction_right) {
        if (dist_to_right_obst > 0.0) {
          if (adc_speed_ > std::fabs(right_obstacle->speed())) {
            encounter_time_right =
                dist_to_right_obst / (adc_speed_ - std::fabs(right_obstacle->speed()));
          }
        } else {
          encounter_time_right = 0.0;
        }
      } else {
        encounter_time_right =
            dist_to_right_obst / (adc_speed_ + std::fabs(right_obstacle->speed()));
      }
      ADEBUG << "encounter_time_left: " << encounter_time_left
             << ", encounter_time_right: " << encounter_time_right;

      double time_diff = std::fabs(encounter_time_left - encounter_time_right);
      constexpr double time_thres = 2.0;
      if (time_diff < time_thres) {
        *candidate_type = LateralShiftStatus::NONE;
        *candidate_shift_distance = 0.0;
      } else if (encounter_time_left < encounter_time_right &&
                 dist_to_right_obst > 5.0) {
        *candidate_type = LateralShiftStatus::RIGHT;
        *candidate_shift_distance = lateral_shift_distance_left;
        target_id_ = left_target_id_;
      } else if (encounter_time_left > encounter_time_right &&
                 dist_to_left_obst > 5.0) {
        *candidate_type = LateralShiftStatus::LEFT;
        *candidate_shift_distance = lateral_shift_distance_right;
        target_id_ = right_target_id_;
      } else {
        *candidate_type = LateralShiftStatus::NONE;
        *candidate_shift_distance = 0.0;
      }
    } else if (left_obstacle) {
      *candidate_type = LateralShiftStatus::RIGHT;
      *candidate_shift_distance = lateral_shift_distance_left;
      target_id_ = left_target_id_;
    } else if (right_obstacle) {
      *candidate_type = LateralShiftStatus::LEFT;
      *candidate_shift_distance = lateral_shift_distance_right;
      target_id_ = right_target_id_;
    } else {
      *candidate_type = LateralShiftStatus::NONE;
      *candidate_shift_distance = 0.0;
    }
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

  is_unsafe_on_shift_direction_ = false;
  if (*candidate_type != LateralShiftStatus::NONE) {
    if (!IsSafeOnShiftDirection(
             reference_line_info,
             *candidate_type,
             target_id_,
             *candidate_shift_distance)) {
      *candidate_type = LateralShiftStatus::NONE;
      *candidate_shift_distance = 0.0;
      is_unsafe_on_shift_direction_ = true;
      ADEBUG << "Want to Shift, but Shift direction is not safe, Cancle Shift.";
    }
  }
}

bool LateralShiftDecider::IsSafeOnShiftDirection(
    const ReferenceLineInfo& reference_line_info,
    const LateralShiftStatus::Type& shift_type,
    const std::string& shift_obstacle_id,
    const double shift_distance) {
  if (shift_type == LateralShiftStatus::NONE) {
    return true;
  }

  if (IsParralVehiles(shift_type, shift_obstacle_id)) {
    ADEBUG << "ParralVehileBlockShift";
    return false;
  }

  const Obstacle* shift_obstacle =
      reference_line_info.path_decision().Find(shift_obstacle_id);

  double lane_width_left = task_config_.default_lane_width() / 2.0;
  double lane_width_right = task_config_.default_lane_width() / 2.0;

  for (const auto* obstacle : reference_line_info.path_decision().obstacles().Items()) {
    if (obstacle->id() == shift_obstacle_id) {
      continue;
    }

    // if (!unsafe_obstacle_id_.empty() && obstacle->id() == unsafe_obstacle_id_) {
    // occ 障碍物的 id 每帧随机分配，不使用 unsafe_obstacle_id_ 滞回机制
    if (!unsafe_obstacle_id_.empty() && obstacle->id() == unsafe_obstacle_id_ && !obstacle->is_occ()) {
      if (StillUnsafe(reference_line_info, *shift_obstacle, *obstacle, shift_type, shift_distance)) {
        return false;
      } else {
        continue;
      }
    }
    
    bool is_same_direction = IsSameDirection(*obstacle);
    const auto& obj_sl_boundary = obstacle->sl_boundary();
    if (obj_sl_boundary.end_s() < adc_frenet_start_s_ - 10.0 && 
        (!is_same_direction ||
         (is_same_direction && ego_speed_ - obstacle->speed() > 10.0 / 3.6))) {
      continue;
    }

    double mid_s = (obj_sl_boundary.start_s() + obj_sl_boundary.end_s()) / 2.0;
    if (!reference_line_info.reference_line().GetLaneWidth(
            mid_s, &lane_width_left, &lane_width_right)) {
      AWARN << "Failed to get lane width at s (" << mid_s << "). Use default lane width.";
      lane_width_left = task_config_.default_lane_width() / 2.0;
      lane_width_right = task_config_.default_lane_width() / 2.0;
    }
    AmendLaneWidth(&lane_width_left, &lane_width_right);
    
    // static obstalce
    if (obstacle->speed() < 1.5) {
      if (obj_sl_boundary.end_l() < -lane_width_right - lateral_safe_buff_) {
        continue;
      } else if (obj_sl_boundary.start_l() > lane_width_left + lateral_safe_buff_) {
        continue;
      } else if (obj_sl_boundary.start_l() * obj_sl_boundary.end_l() < -pnc::kMathEpsilon) {
        continue;
      }

      if ((shift_type == LateralShiftStatus::LEFT && right_candidate_obstacle_id_set_.count(obstacle->id())) ||
          (shift_type == LateralShiftStatus::RIGHT && left_candidate_obstacle_id_set_.count(obstacle->id()))) {
        continue;
      }
      
      if ((shift_type == LateralShiftStatus::LEFT && 
           obj_sl_boundary.start_l() > 0.0 &&
           obj_sl_boundary.start_l() < lane_width_left + 0.2 - pnc::kMathEpsilon) ||
          (shift_type == LateralShiftStatus::RIGHT && 
           obj_sl_boundary.end_l() < 0.0 &&
           obj_sl_boundary.end_l() > -lane_width_right - 0.2 - pnc::kMathEpsilon)) {
        if (!IsSafe(reference_line_info, *shift_obstacle, *obstacle, shift_distance)) {
          unsafe_obstacle_id_ = obstacle->id();
          ADEBUG << "Unsafe obstacle: " << obstacle->id();
          return false;
        } else {
          continue;
        }
      }
    } else {
      if ((shift_type == LateralShiftStatus::LEFT && right_candidate_obstacle_id_set_.count(obstacle->id())) ||
          (shift_type == LateralShiftStatus::RIGHT && left_candidate_obstacle_id_set_.count(obstacle->id()))) {
        continue;
      }
      if (!obstacle->is_occ() && !is_emergency_shift_ &&
          NeedShiftReturnInFuture(*obstacle, shift_type, shift_distance)) {
        ADEBUG << "NeedShiftReturnInFuture, obstacle id: " << obstacle->id();
        return false;
      }
    }
  }
  return true;
}

bool LateralShiftDecider::IsParralVehiles(
    const LateralShiftStatus::Type& shift_type,
    const std::string& shift_obstacle_id) {
  const Obstacle* shift_target_obs_ptr = nullptr;
  for (const auto* obstacle : reference_line_info_->path_decision()->obstacles().Items()) {
    if (obstacle->id() == shift_obstacle_id) {
      shift_target_obs_ptr = obstacle;
    }
  }
  if (!shift_target_obs_ptr) {
    return true;
  }
  const auto& target_sl_boundary = shift_target_obs_ptr->sl_boundary();
  double adc_half_width = pnc::TruckConfigProvider::GetConfig().tractor_config().width() / 2.0;

  if (shift_type == LateralShiftStatus::LEFT && !left_candidate_obstacle_id_set_.empty()) {
    for (const auto& id : left_candidate_obstacle_id_set_) {
      for (const auto* obstacle : reference_line_info_->path_decision()->obstacles().Items()) {
        if (obstacle->id() == id) {
          if (IsOverlap(target_sl_boundary, obstacle->sl_boundary())) {
            return true;
          }
          if (!IsSafeWithEgo(obstacle)) {
            return true;
          }
        }
      }
    }
  } else if (shift_type == LateralShiftStatus::RIGHT && !right_candidate_obstacle_id_set_.empty()) {
    for (const auto& id : right_candidate_obstacle_id_set_) {
      for (const auto* obstacle : reference_line_info_->path_decision()->obstacles().Items()) {
        if (obstacle->id() == id) {
          if (IsOverlap(target_sl_boundary, obstacle->sl_boundary())) {
            return true;
          }
          if (!IsSafeWithEgo(obstacle)) {
            return true;
          }
        }
      }
    }
  }

  for (const auto* obstacle : reference_line_info_->path_decision()->obstacles().Items()) {
    if (left_candidate_obstacle_id_set_.count(obstacle->id()) ||
        right_candidate_obstacle_id_set_.count(obstacle->id())) {
      continue;
    }

    if (IsOverlap(target_sl_boundary, obstacle->sl_boundary()) &&
        std::fabs(shift_target_obs_ptr->speed() - obstacle->speed()) < 10.0 / 3.6) {
      if (shift_type == LateralShiftStatus::RIGHT && obstacle->sl_boundary().end_l() < 0.0) {
        // double ego_right_edge = adc_frenet_l_ - adc_half_width;
        // double obstacle_left_edge = obstacle->sl_boundary().end_l();
        // if (ego_right_edge - obstacle_left_edge < 1.75) {
        if (target_sl_boundary.start_l() - obstacle->sl_boundary().end_l() < 3.75 + 1.0) {
          ADEBUG << "parral vehile in shift direction, obstacle id : " << obstacle->id();
          if (obstacle->is_occ() && obstacle->sl_boundary().end_l() < -3.75 / 2.0 - 0.1) {
            // do nothing
          } else {
            return true;
          } 
        }
      }
      
      if (shift_type == LateralShiftStatus::LEFT && obstacle->sl_boundary().start_l() > 0.0) {
        // double ego_left_edge = adc_frenet_l_ + adc_half_width;
        // double obstacle_right_edge = obstacle->sl_boundary().start_l();
        // if (obstacle_right_edge - ego_left_edge < 1.75) {
        if (obstacle->sl_boundary().start_l() - target_sl_boundary.end_l() < 3.75 + 1.0) {
          ADEBUG << "parral vehile in shift direction, obstacle id : " << obstacle->id();
          if (obstacle->is_occ() && obstacle->sl_boundary().start_l() > 3.75 / 2.0 + 0.1) {
            // do nothing
          } else {
            return true;
          } 
        }
      }
    }
  }
  return false;
}

bool LateralShiftDecider::IsSafeWithEgo(const Obstacle* const obstacle_ptr) {
  constexpr double kMinSafeDistance = 20.0;  //m
  constexpr double kTTC = 1.0;               //s
  double ttc_distance = (obstacle_ptr->speed() - adc_speed_) * kTTC;

  if (adc_frenet_start_s_ - obstacle_ptr->sl_boundary().end_s() - ttc_distance > kMinSafeDistance ||
      obstacle_ptr->sl_boundary().start_s() - adc_frenet_end_s_ + ttc_distance > kMinSafeDistance) {
    return true;
  }
  return false;
}

bool LateralShiftDecider::StillUnsafe(
    const ReferenceLineInfo& reference_line_info,
    const Obstacle& shift_obstacle,
    const Obstacle& unsafe_obstacle,
    const LateralShiftStatus::Type& shift_type,
    const double shift_distance) {

  (void)shift_distance;
  double shift_obstacle_start_s = shift_obstacle.sl_boundary().start_s();
  double shift_obstacle_end_s = shift_obstacle.sl_boundary().end_s();

  const auto& obj_sl_boundary = unsafe_obstacle.sl_boundary();

  double mid_s = (obj_sl_boundary.start_s() + obj_sl_boundary.end_s()) / 2.0;
  double lane_width_left = task_config_.default_lane_width() / 2.0;
  double lane_width_right = task_config_.default_lane_width() / 2.0;
  if (!reference_line_info.reference_line().GetLaneWidth(
            mid_s, &lane_width_left, &lane_width_right)) {
    AWARN << "Failed to get lane width at s (" << mid_s << "). Use default lane width.";
    lane_width_left = task_config_.default_lane_width() / 2.0;
    lane_width_right = task_config_.default_lane_width() / 2.0;
  }
  AmendLaneWidth(&lane_width_left, &lane_width_right);

  bool is_lateral_dis_safe = false;
  if (shift_type == LateralShiftStatus::RIGHT) {
    is_lateral_dis_safe = -lane_width_right - lateral_safe_buff_ - obj_sl_boundary.end_l() > 0.4;
  } else if (shift_type == LateralShiftStatus::LEFT) {
    is_lateral_dis_safe = obj_sl_boundary.start_l() - lane_width_left - lateral_safe_buff_ > 0.4;
  }
  
  if (!is_lateral_dis_safe &&
      shift_obstacle_start_s > adc_frenet_start_s_ &&
      shift_obstacle_start_s < shift_obstacle_end_s) {
    return true;
  }

  double encounter_time = std::numeric_limits<double>::max();
  double encounter_s = unsafe_obstacle.sl_boundary().start_s() - adc_frenet_end_s_;

  bool is_encounter_time_safe = false;
  if (encounter_s < 0.0) {
    is_encounter_time_safe = true;
  }

  if (IsSameDirection(unsafe_obstacle)) {
    if (adc_speed_ > std::fabs(unsafe_obstacle.speed())) {
      encounter_time = encounter_s / (adc_speed_ - std::fabs(unsafe_obstacle.speed()));
    }
  } else {
    encounter_time = encounter_s / (adc_speed_ + std::fabs(unsafe_obstacle.speed()));
  }

  is_encounter_time_safe = encounter_time > 6.0;

  if (is_lateral_dis_safe == false && 
      is_encounter_time_safe == false) {
    return true;
  }

  unsafe_obstacle_id_ = "";
  return false;
}

bool LateralShiftDecider::IsSafe(
    const ReferenceLineInfo& reference_line_info,
    const Obstacle& shift_obstacle,
    const Obstacle& unsafe_obstacle,
    const double shift_distance) {
  (void)shift_distance;
  double unsafe_obstacle_mid_s = 
      (unsafe_obstacle.sl_boundary().start_s() + unsafe_obstacle.sl_boundary().end_s()) / 2.0;
  double shift_obstacle_start_s = shift_obstacle.sl_boundary().start_s();
  if (unsafe_obstacle_mid_s > adc_frenet_end_s_ &&
      unsafe_obstacle_mid_s < shift_obstacle_start_s) {
    return false;
  }

  double encounter_time = std::numeric_limits<double>::max();

  double encounter_s = unsafe_obstacle.sl_boundary().start_s() - adc_frenet_end_s_;
  if (encounter_s < 0.0) {
    return true;
  }

  if (IsSameDirection(unsafe_obstacle)) {
    if (adc_speed_ > std::fabs(unsafe_obstacle.speed())) {
      encounter_time = encounter_s / (adc_speed_ - std::fabs(unsafe_obstacle.speed()));
    }   
  } else {
    encounter_time = encounter_s / (adc_speed_ + std::fabs(unsafe_obstacle.speed()));
  }
  return encounter_time > 5.0;
}

bool LateralShiftDecider::NeedShiftReturnInFuture(
    const Obstacle& obstacle,
    const LateralShiftStatus::Type& shift_type,
    const double shift_distance) {
  constexpr double kTTC = 3.0; //s

  double front_dist = obstacle.sl_boundary().start_s() - adc_frenet_end_s_;
  double back_dist = adc_frenet_start_s_ - obstacle.sl_boundary().end_s();
  
  if (IsSameDirection(obstacle)) {
    if (front_dist > 20.0 || (front_dist > 10.0 && obstacle.speed() > ego_speed_ + 2.0) || 
        back_dist > 20.0 || (back_dist > 10.0 && obstacle.speed() < ego_speed_ - 2.0)) {
      return false;
    }
  } else {
    if ((obstacle.speed() < 1.0 && front_dist > 30.0) || back_dist > 10.0) {
      return false;
    }
  }

  SLBoundary obj_predicted_sl_boundary;
  GetPredictedObstacleSlBoundary(
      *(reference_line_info_.get()), obstacle, &obj_predicted_sl_boundary, kTTC);

  if (obj_predicted_sl_boundary.start_l() * obj_predicted_sl_boundary.end_l() < pnc::kMathEpsilon) {
    return false;
  } 

  constexpr double kLongitudinalSafeDistance = 20.0;
  double ego_predicted_end_s = adc_frenet_end_s_ + adc_speed_ * kTTC;
  double ego_predicted_start_s = adc_frenet_start_s_ + adc_speed_ * kTTC;
  double longitudinal_gap_ahead = obj_predicted_sl_boundary.start_s() - ego_predicted_end_s;
  double longitudinal_gap_behind = ego_predicted_start_s - obj_predicted_sl_boundary.end_s();
  
  if (longitudinal_gap_ahead > kLongitudinalSafeDistance) {
    ADEBUG << "Obstacle is far ahead after " << kTTC << "s, skip lateral check.";
    return false;
  }
  if (longitudinal_gap_behind > kLongitudinalSafeDistance) {
    ADEBUG << "Obstacle is far behind after " << kTTC << "s, skip lateral check.";
    return false;
  }

  double lane_width_left = task_config_.default_lane_width() / 2.0;
  double lane_width_right = task_config_.default_lane_width() / 2.0;
  double mid_s = (obj_predicted_sl_boundary.start_s() + obj_predicted_sl_boundary.end_s()) / 2.0;
  if (!reference_line_info_->reference_line().GetLaneWidth(
           mid_s, &lane_width_left, &lane_width_right)) {
    lane_width_left = task_config_.default_lane_width() / 2.0;
    lane_width_right = task_config_.default_lane_width() / 2.0;
  }
  AmendLaneWidth(&lane_width_left, &lane_width_right);

  if (shift_type == LateralShiftStatus::LEFT && 
      obj_predicted_sl_boundary.start_l() > 0.0 &&
      obj_predicted_sl_boundary.start_l() - lane_width_left - shift_distance < lateral_safe_buff_) {
    return true;
  }

  if (shift_type == LateralShiftStatus::RIGHT && 
      obj_predicted_sl_boundary.end_l() < 0.0 &&
      -obj_predicted_sl_boundary.end_l() - lane_width_right - shift_distance < lateral_safe_buff_) {
    return true;
  }

  return false;
}

void LateralShiftDecider::ShiftArbitration(
    const LateralShiftStatus::Type& candidate_type,
    double& candidate_shift_distance) {
  int hold_on_distance_count_thr = CalHoldOnDistanceCount(candidate_type);
  int warnning_count_thr = CalWarnningCount(candidate_shift_distance);

  if (last_lane_shift_direction_ == LateralShiftStatus::NONE &&
      candidate_type == LateralShiftStatus::NONE) {
    ADEBUG << "Current Shift Direction and Last are None";
    hold_on_direction_count_ = 0;
    hold_on_distance_count_ = 0;
    warnning_count_ = 0;
    UpdateLateralShiftStatus("", LateralShiftStatus::NONE, 0.0);
    return;
  } else if (last_lane_shift_direction_ == LateralShiftStatus::NONE &&
             candidate_type != LateralShiftStatus::NONE) {
    hold_on_direction_count_ = 0;
    hold_on_distance_count_ = 0;
    ++warnning_count_;
    ADEBUG << "Last Shift Direction is None, but Current is "
           << LateralShiftDirection(candidate_type) 
           << ", warnning_count_ : " << warnning_count_;
    if (warnning_count_ >= warnning_count_thr) {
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
  } else if (last_lane_shift_direction_ != LateralShiftStatus::NONE &&
             candidate_type == LateralShiftStatus::NONE) {
    hold_on_distance_count_ = 0;
    ++hold_on_direction_count_;
    warnning_count_ = 0;
    ADEBUG << "Last Shift Direction is "
           << LateralShiftDirection(last_lane_shift_direction_)
           << ", but current is None. hold_on_direction_count_ : " << hold_on_direction_count_;
    ADEBUG << "target_obstacle disappers, safe_count " << hold_on_direction_count_;
    
    // Reduce cancel wait time when:
    // 1. A new target obstacle appears on the same side as the current shift direction
    // 2. IsSafeOnShiftDirection judged unsafe (the unsafe obstacle may not be the target)
    int cancel_threshold = task_config_.hold_on_direction_count();
    if (last_lane_shift_direction_ == LateralShiftStatus::RIGHT && !right_target_id_.empty()) {
      cancel_threshold = 5;
      ADEBUG << "Right target obstacle appeared during right shift, reduce cancel threshold to " << cancel_threshold;
    }
    if (last_lane_shift_direction_ == LateralShiftStatus::LEFT && !left_target_id_.empty()) {
      cancel_threshold = 5;
      ADEBUG << "Left target obstacle appeared during left shift, reduce cancel threshold to " << cancel_threshold;
    }
    if (is_unsafe_on_shift_direction_) {
      cancel_threshold = 5;
      ADEBUG << "IsSafeOnShiftDirection judged unsafe, reduce cancel threshold to " << cancel_threshold;
    }
    
    int gradual_cancel_threshold = std::max(5, cancel_threshold * 2 / 3);
    if (hold_on_direction_count_ + 1 > cancel_threshold) {
      UpdateLateralShiftStatus("", LateralShiftStatus::NONE, 0.0);
      ADEBUG << "Disable lateral shift.";
      hold_on_direction_count_ = 0;
    } else if (cancel_threshold > gradual_cancel_threshold && hold_on_direction_count_ > gradual_cancel_threshold) {
      // Gradual cancel: reduce shift distance by at most 0.05m per frame
      double gradual_distance = std::max(0.0, last_lane_shift_distance_ - 0.05);
      UpdateLateralShiftStatus(target_id_, last_lane_shift_direction_, gradual_distance);
    }
    return;
  } else {
    ADEBUG << "Last Shift Direction is " 
           << LateralShiftDirection(last_lane_shift_direction_)
           << ", Current Shift Direction is " 
           << LateralShiftDirection(candidate_type);
    warnning_count_ = 0;
    if (candidate_type != last_lane_shift_direction_) {
      hold_on_distance_count_ = 0;
      ++hold_on_direction_count_;
      ADEBUG << "Shift direction changed, counting ... "
             << hold_on_direction_count_;
      // int shift_threshold = task_config_.hold_on_direction_count();
      int shift_threshold = 5;       
      if (hold_on_direction_count_ > shift_threshold) {
        ADEBUG << "Change shift direction.";
        UpdateLateralShiftStatus(target_id_, candidate_type, candidate_shift_distance);
        hold_on_direction_count_ = 0;
      }
      return;
    }

    double delta = candidate_shift_distance - last_lane_shift_distance_;
    if (std::fabs(delta) > 0.02) {
      hold_on_direction_count_ = 0;
      ++hold_on_distance_count_;
      ADEBUG << "Shift distance changes from "
             << last_lane_shift_distance_ << " to "
             << candidate_shift_distance << ", counting ... "
             << hold_on_distance_count_ << ", count threshold: " 
             << hold_on_distance_count_thr;

      if (is_emergency_shift_ && candidate_shift_distance > last_lane_shift_distance_ - 1e-5) {
        hold_on_distance_count_thr = 1;
        ADEBUG << "Emergency Shift Immediately, Reset count thr to 1.";
      }

      if (is_need_road_boundary_ && candidate_shift_distance > last_lane_shift_distance_ + 0.1) {
        hold_on_distance_count_thr = 1;
        ADEBUG << "Need Road Boundary, Emergency Shift Immediately, Reset count thr to 1.";
      }

      int gradual_shift_threshold = std::max(5, hold_on_distance_count_thr / 2);     
      if (hold_on_distance_count_ > gradual_shift_threshold ||
                 hold_on_distance_count_ > hold_on_distance_count_thr) {
        double step = std::clamp(delta, -0.05, 0.05);
        double gradual_distance = last_lane_shift_distance_ + step;
        UpdateLateralShiftStatus(target_id_, last_lane_shift_direction_,
                                 gradual_distance);
      } 
      // if (hold_on_distance_count_ >= hold_on_distance_count_thr) {
      //   ADEBUG << "Change shift distance(" << candidate_shift_distance << ")";
      //   UpdateLateralShiftStatus(target_id_, last_lane_shift_direction_,
      //                            candidate_shift_distance);
      //   hold_on_distance_count_ = 0;
      // }      
      return;
    } else {
      ADEBUG << "Keep current shift distance(" << last_lane_shift_distance_ << "), delta=" << delta;
      hold_on_distance_count_ = 0;
    }
    // ADEBUG << "Maintain the result of the previous frame.";
  }
}

int LateralShiftDecider::CalHoldOnDistanceCount(
    const LateralShiftStatus::Type& candidate_type) {
  int hold_on_distance_count = task_config_.hold_on_distance_count();
  if (candidate_type == LateralShiftStatus::NONE) {
    // do nothing
  } else if (candidate_type == LateralShiftStatus::LEFT) {
    if (right_candidate_obstacle_id_set_.size() > 5) {
      hold_on_distance_count = hold_on_distance_count * 3;
    } else if (right_candidate_obstacle_id_set_.size() > 3) {
      hold_on_distance_count = hold_on_distance_count * 2;
    }
  } else if (candidate_type == LateralShiftStatus::RIGHT) {
    if (left_candidate_obstacle_id_set_.size() > 5) {
      hold_on_distance_count = hold_on_distance_count * 3;
    } else if (left_candidate_obstacle_id_set_.size() > 3) {
      hold_on_distance_count = hold_on_distance_count * 2;
    }
  } 
  return hold_on_distance_count;
}

int LateralShiftDecider::CalWarnningCount(
    double& candidate_shift_distance) {
  (void)candidate_shift_distance;
  int warnning_count_thr = task_config_.warnning_count();
  is_emergency_shift_ = IsEmergencyShift();
  if (is_emergency_shift_) {
    ADEBUG << "Emergency Shift Target, Reset shift count thr to 3, namely 0.3s.";
    warnning_count_thr = 3;
    // candidate_shift_distance += 0.1;
  }
  return warnning_count_thr;
}

bool LateralShiftDecider::IsEmergencyShift() {
  if (target_id_ == "" || target_id_.empty()) {
    return false;
  }
  
  auto stage_type = internal_->planning_status().scenario_status().stage_type();
  if (stage_type != pnc::StageType::PLATOON_FOLLOW_STAGE &&
      stage_type != pnc::StageType::VEHICLE_FOLLOW_STAGE) {
    return false;
  }
  
  const Obstacle* shift_obstacle =
      reference_line_info_->path_decision()->Find(target_id_);
  
  if (shift_obstacle == nullptr) {
    return false;
  }
  
  constexpr double kTTC = 1.0;           // s
  constexpr double kReactionTime = 0.5;  // s
  constexpr double kMinFrontDis = 10.0;  // m
  double ttc_distance = std::fmax(0.0, (adc_speed_ - shift_obstacle->speed()) * kTTC);
  double reaction_distance = std::fmax(0.0, shift_obstacle->speed() * kReactionTime);
  double ahead_distance = kMinFrontDis + ttc_distance + reaction_distance;

  ADEBUG << "ttc_distance: " << ttc_distance;
  ADEBUG << "reaction_distance: " << reaction_distance;
  ADEBUG << "ahead_distance: " << ahead_distance;
  
  double parallel_back_dis = 5;
  if (reference_line_info_->truck_state().trailer_state_valid()) {
    parallel_back_dis = 10;
  }

  auto& obj_sl_boundary = shift_obstacle->sl_boundary();
  bool parallel = (obj_sl_boundary.end_s() > adc_frenet_start_s_ + parallel_back_dis - 0.5) &&
                  (obj_sl_boundary.end_s() < adc_frenet_end_s_ + 0.5);
  
  bool front_close_distance = (obj_sl_boundary.start_s() > adc_frenet_end_s_ - 0.5) &&
                              (obj_sl_boundary.start_s() < adc_frenet_end_s_ + ahead_distance);

  bool parallel_back = (obj_sl_boundary.end_s() > adc_frenet_start_s_ - 0.5) &&
                       (obj_sl_boundary.end_s() < adc_frenet_start_s_ + parallel_back_dis + 0.5);

  ADEBUG << "is shift target parallel back: " << parallel_back;
  ADEBUG << "is shift target parallel: " << parallel;
  ADEBUG << "is shift target front_close_distance: " << front_close_distance;
  
  if (parallel_back) {
    return false;
  }
  return parallel || front_close_distance;
}

void LateralShiftDecider::AmendLaneWidth(
    double* const lane_width_left, 
    double* const lane_width_right) {
  if (is_platoon_in_narrow_lane_) {
    *lane_width_left = 1.5;
    *lane_width_right = 1.5;
  }
  *lane_width_left = std::fmin(*lane_width_left, 2.5);
  *lane_width_right = std::fmin(*lane_width_right, 2.5);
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
  if (distance > -pnc::kMathEpsilon && distance < 10.0 + pnc::kMathEpsilon) {
    return true;
  }
  return false;
}

bool LateralShiftDecider::IsRightTurnBeforeADC() {
  double distance = 0.0;
  reference_line_info_->reference_line().DistanceToTurn(adc_frenet_s_, &distance);
  if (distance > -pnc::kMathEpsilon && distance < 300.0) {
    return true;
  }
  return false;
}

bool LateralShiftDecider::IsObstacleAfterRightTurn(
    const SLBoundary& sl_boundary) {
  double distance = 0.0;
  reference_line_info_->reference_line().DistanceToTurn(
      sl_boundary.start_s(), &distance);
  if (distance < -pnc::kMathEpsilon || distance < 5.0 + pnc::kMathEpsilon) {
    return true;
  }

  reference_line_info_->reference_line().DistanceToTurn(
      sl_boundary.end_s(), &distance);
  if (distance < -pnc::kMathEpsilon || distance < 5.0 + pnc::kMathEpsilon) {
    return true;
  }
  return false;
}

bool LateralShiftDecider::IsADCInRightMostLane() const {
  if (frame_->GetCurrentReferenceLineInfo() != nullptr &&
      frame_->GetRightReferenceLineInfo() == nullptr) {
    return true;
  }
  return false;
}

bool LateralShiftDecider::IsADCInLeftMostLane() const {
  if (frame_->GetCurrentReferenceLineInfo() != nullptr &&
      frame_->GetLeftReferenceLineInfo() == nullptr) {
    return true;
  }
  return false;
}

bool LateralShiftDecider::IsOverlap(
    const SLBoundary& ls_boundary_0,
    const SLBoundary& ls_boundary_1) {
  if (ls_boundary_0.start_s() - 10.0 > ls_boundary_1.end_s() ||
      ls_boundary_1.start_s() - 10.0 > ls_boundary_0.end_s()) {
    return false;      
  }
  return true;
}

bool LateralShiftDecider::IsSameDirection(const Obstacle& obstacle) const {
  double ego_heading = reference_line_info_->truck_state().tractor_state().heading();
  double obst_heading = obstacle.perception_obstacle().heading();
  double heading_difference = std::fabs(pnc::NormalizeAngle(obst_heading - ego_heading));
  return heading_difference < (M_PI / 2.0);
}

}  // namespace planning
}  // namespace deepway
