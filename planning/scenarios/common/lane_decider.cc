/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "planning/scenarios/common/lane_decider.h"

#include "common/file/file.h"
#include "common/logger/logger.h"
#include "planning/common/planning_gflags/planning_gflags.h"

namespace deepway {
namespace planning {

LaneDecider::LaneDecider(std::shared_ptr<PlanningInternal>& internal)
    : internal_(internal) {
  pnc::File::GetProtoConfig<LaneDeciderConfig>(
      FLAGS_lane_decider_default_config_file, &config_);
  load_default_config_ = true;
}

LaneDecider::LaneDecider(const LaneDeciderConfig& config,
                         std::shared_ptr<PlanningInternal>& internal)
    : internal_(internal) {
  if (!load_default_config_) {
    pnc::File::GetProtoConfig<LaneDeciderConfig>(
        FLAGS_lane_decider_default_config_file, &config_);
    load_default_config_ = true;
  }
  config_.MergeFrom(config);
}

void LaneDecider::Process(Frame* const frame) {
  ADEBUG << "LaneDecider In";
  auto* lane_change_status =
      internal_->mutable_planning_status()->mutable_lane_change_status();
  auto* reference_line_infos = frame->GetReferenceLineInfos();
  ADEBUG << "reference_line_infos.size() = " << (*reference_line_infos).size();
  auto* cur_refrence_line_info = frame->CurrentReferenceLineInfo();
  if (reference_line_infos->empty() || !cur_refrence_line_info) {
    AERROR
        << "Reference lines empty or cur_reference_line_info is not existed.";
    return;
  }

  double now = pnc::Time::NowInSeconds();
  static bool is_first_run = true;
  if (is_first_run) {
    if (!lane_change_status->has_status()) {
      ADEBUG << "lane_change_status has no status()";
      UpdateStatus(LaneChangeStatus::LANE_FOLLOW, now, frame->ego_lane_id());
    }

    if (IsOnNonRightRoad(*cur_refrence_line_info, frame)) {
      non_right_lane_time_ = pnc::Time::NowInSeconds();
    }
    is_first_run = false;
  }
  // unit_test,temperay code.
  //  lane_change_status->set_status(LaneChangeStatus::LANE_CHANGE);
  //  change_direction_ = LaneChangeDirection::LEFT;

  pnc::Vec2d truck_start_point_xy{
      frame->planning_start_point().path_point().x(),
      frame->planning_start_point().path_point().y()};
  pnc::SLPoint truck_start_point_sl;
  cur_refrence_line_info->reference_line().XYToSL(truck_start_point_xy,
                                                  &truck_start_point_sl);
  double left_width = 3.75 / 2, right_width = 3.75 / 2;
  cur_refrence_line_info->reference_line().GetLaneWidth(
      truck_start_point_sl.s(), left_width, right_width);
  ADEBUG << "truck_xy.x = " << cur_refrence_line_info->truck_state().tractor_state().x();
  ADEBUG << "truck_xy.y = " << cur_refrence_line_info->truck_state().tractor_state().y();   
  ADEBUG << "truck_start_point_sl.l = " << truck_start_point_sl.l();
  ADEBUG << "truck_start_point_sl.s = " << truck_start_point_sl.s(); 
  ADEBUG << "left_width = " << left_width;
  ADEBUG << "right_width = " << right_width;
  ADEBUG << "lane_change_status->status() = " << lane_change_status->status();
  if (lane_change_status->status() == LaneChangeStatus::LANE_FOLLOW) {
    ADEBUG << "lane follow status";
    if (truck_start_point_sl.l() > left_width ||
        truck_start_point_sl.l() < -right_width) {
      pnc::TrajectoryPoint trajectory_planning_start_point;
      trajectory_planning_start_point.mutable_path_point()->set_x(
          cur_refrence_line_info->truck_state().tractor_state().x());
      trajectory_planning_start_point.mutable_path_point()->set_y(
          cur_refrence_line_info->truck_state().tractor_state().y());
      trajectory_planning_start_point.mutable_path_point()->set_theta(
          cur_refrence_line_info->truck_state().tractor_state().heading());
      trajectory_planning_start_point.mutable_path_point()->set_kappa(
          cur_refrence_line_info->truck_state().tractor_state().kappa());
      trajectory_planning_start_point.set_v(
          cur_refrence_line_info->truck_state()
              .tractor_state()
              .linear_velocity());
      trajectory_planning_start_point.set_a(
          cur_refrence_line_info->truck_state()
              .tractor_state()
              .linear_acceleration());
      if (cur_refrence_line_info->truck_state().trailer_state_valid()) {
        trajectory_planning_start_point.mutable_path_point()->set_theta_sub(
            cur_refrence_line_info->truck_state().trailer_state().heading());
      }
      frame->AdjustPlanningStartPoint(trajectory_planning_start_point);
      ADEBUG << "planning_start_point runs into adjacent lane, need to adjust";
    }
     ADEBUG << "tra_point.x = " << frame->planning_start_point().path_point().x();
     ADEBUG << "tra_point.y = " << frame->planning_start_point().path_point().y();
     ADEBUG << "tra_point.theta = " << frame->planning_start_point().path_point().theta();
     ADEBUG << "tra_point.v = " << frame->planning_start_point().v();
    if (LaneChangeJudge(*cur_refrence_line_info, frame) &&
        (now - lane_change_status->timestamp() >
         config_.lane_follow_keep_time())) {
      UpdateStatus(LaneChangeStatus::LANE_CHANGE_PREPARE, now,
                   frame->ego_lane_id());
      ADEBUG << "update status lane_follow to lane_follow_prepare";
    }
  } else if (lane_change_status->status() ==
             LaneChangeStatus::LANE_CHANGE_PREPARE) {
    ADEBUG << "lane change prepare status";
    if (!CheckSpaceByDirection(*cur_refrence_line_info, change_direction_,
                               frame)) {
      UpdateStatus(LaneChangeStatus::LANE_FOLLOW, now, frame->ego_lane_id());
    } else if (now - lane_change_status->timestamp() >
               config_.lane_change_prepare_keep_time()) {
      ADEBUG << "update status lane_change_prepare to lane_change";
      UpdateStatus(LaneChangeStatus::LANE_CHANGE, now, frame->ego_lane_id());
    }
  } else if (lane_change_status->status() == LaneChangeStatus::LANE_CHANGE) {
    ADEBUG << "lane change status";
    if (cur_refrence_line_info->reference_line().id() !=
            lane_change_status->path_id() ||
        (!CheckSpaceByDirection(*cur_refrence_line_info, change_direction_,
                                frame) &&
         (truck_start_point_sl.l() > left_width ||
          truck_start_point_sl.l() < -right_width))) {
      ADEBUG << "update status lane_change to lane_follow";
      UpdateStatus(LaneChangeStatus::LANE_FOLLOW, now, frame->ego_lane_id());
      if (IsOnNonRightRoad(*cur_refrence_line_info, frame)) {
        non_right_lane_time_ = pnc::Time::NowInSeconds();
      }
    }
  }
  if (lane_change_status->status() == LaneChangeStatus::LANE_CHANGE) {
    SetPrioritizedReferenceLineInfos(change_direction_, frame);
  } else {
    SetPrioritizedReferenceLineInfos(LaneChangeDirection::FORWARD, frame);
  }
}

void LaneDecider::GetNearObstaclesInfo(
    const ReferenceLineInfo& cur_reference_line_info, Frame* const frame) {
  ADEBUG << "GetNearObstaclesInfo in";
  current_lane_front_obs_index_ = -1;
  current_lane_back_obs_index_ = -1;
  left_lane_front_obs_index_ = -1;
  left_lane_back_obs_index_ = -1;
  right_lane_front_obs_index_ = -1;
  right_lane_back_obs_index_ = -1;

  // Init distance between obstacle and ego.
  current_lane_closest_obs_dist_front_ = std::numeric_limits<float>::max();
  current_lane_closest_obs_dist_back_ = std::numeric_limits<float>::lowest();
  left_lane_closest_obs_dist_front_ = std::numeric_limits<float>::max();
  left_lane_closest_obs_dist_back_ = std::numeric_limits<float>::lowest();
  right_lane_closest_obs_dist_front_ = std::numeric_limits<float>::max();
  right_lane_closest_obs_dist_back_ = std::numeric_limits<float>::lowest();
  if (cur_reference_line_info.path_decision().obstacles().Items().empty()) {
    return;
  }
  ADEBUG << "obstacles size ="
         << cur_reference_line_info.path_decision().obstacles().Items().size();
  float ego_start_s =
      cur_reference_line_info.trailer_sl_boundary_vailed()
          ? cur_reference_line_info.trailer_sl_boundary().start_s()
          : cur_reference_line_info.tractor_sl_boundary().start_s();
  float ego_end_s = cur_reference_line_info.tractor_sl_boundary().end_s();
  pnc::Vec2d truck_xy{
      cur_reference_line_info.planning_start_point().path_point().x(),
      cur_reference_line_info.planning_start_point().path_point().y()};
  pnc::SLPoint truck_sl, obstacle_sl;
  cur_reference_line_info.reference_line().XYToSL(truck_xy, &truck_sl);
  int i = 0;
  const PathDecision& path_decision = cur_reference_line_info.path_decision();

  for (const auto* iter : path_decision.obstacles().Items()) {
    i++;
    // judge if obstacle is in current lane
    SLBoundary obstacle_sl_boundary_left, obstacle_sl_boundary_right;
    ADEBUG << "CurrentReferenceLineInfo.id() = "
           << cur_reference_line_info.reference_line().id();

    if (frame->LeftReferenceLineInfo()) {
      obstacle_sl_boundary_left = frame->LeftReferenceLineInfo()
                                      ->path_decision()
                                      ->Find(iter->id())
                                      ->sl_boundary();
      ADEBUG << "LeftReferenceLineInfo.id() = "
             << frame->LeftReferenceLineInfo()->reference_line().id();
    }

    if (frame->RightReferenceLineInfo()) {
      obstacle_sl_boundary_right = frame->RightReferenceLineInfo()
                                       ->path_decision()
                                       ->Find(iter->id())
                                       ->sl_boundary();
      ADEBUG << "RightReferenceLineInfo.id() = "
             << frame->RightReferenceLineInfo()->reference_line().id();
    }

    pnc::Vec2d obstacle_xy{iter->perception_obstacle().position().x(),
                           iter->perception_obstacle().position().y()};
    cur_reference_line_info.reference_line().XYToSL(obstacle_xy, &obstacle_sl);
    const SLBoundary& obstacle_sl_boundary = iter->sl_boundary();
    ADEBUG << "obstacle IsOnLane ? = "
           << cur_reference_line_info.reference_line().IsOnLane(
                  obstacle_sl_boundary);
    ADEBUG << "obstacle_sl_boundary_start_s" << obstacle_sl_boundary.start_s();

    if (cur_reference_line_info.reference_line().IsOnLane(
            obstacle_sl_boundary)) {
      UpdateDecisionObsIndex(
          i, truck_sl, obstacle_sl, ego_start_s, ego_end_s,
          obstacle_sl_boundary, &current_lane_closest_obs_dist_front_,
          &current_lane_closest_obs_dist_back_, &current_lane_front_obs_index_,
          &current_lane_back_obs_index_);
    }

    if (frame->LeftReferenceLineInfo() &&
        frame->LeftReferenceLineInfo()->reference_line().IsOnLane(
            obstacle_sl_boundary_left)) {
      UpdateDecisionObsIndex(
          i, truck_sl, obstacle_sl, ego_start_s, ego_end_s,
          obstacle_sl_boundary, &left_lane_closest_obs_dist_front_,
          &left_lane_closest_obs_dist_back_, &left_lane_front_obs_index_,
          &left_lane_back_obs_index_);
    } else if (frame->RightReferenceLineInfo() &&
               frame->RightReferenceLineInfo()->reference_line().IsOnLane(
                   obstacle_sl_boundary_right)) {
      UpdateDecisionObsIndex(
          i, truck_sl, obstacle_sl, ego_start_s, ego_end_s,
          obstacle_sl_boundary, &right_lane_closest_obs_dist_front_,
          &right_lane_closest_obs_dist_back_, &right_lane_front_obs_index_,
          &right_lane_back_obs_index_);
    }
  }
  ADEBUG << "current_lane_closest_obs_dist_front_ = "
         << current_lane_closest_obs_dist_front_;
  ADEBUG << "current_lane_closest_obs_dist_back_ = "
         << current_lane_closest_obs_dist_back_;
  ADEBUG << "current_lane_front_obs_index_ = " << current_lane_front_obs_index_;
  ADEBUG << "current_lane_back_obs_index_ = " << current_lane_back_obs_index_;

  ADEBUG << "left_lane_closest_obs_dist_front_ = "
         << left_lane_closest_obs_dist_front_;
  ADEBUG << "left_lane_closest_obs_dist_back_ = "
         << left_lane_closest_obs_dist_back_;
  ADEBUG << "left_lane_front_obs_index_ = " << left_lane_front_obs_index_;
  ADEBUG << "left_lane_back_obs_index_ = " << left_lane_back_obs_index_;

  ADEBUG << "right_lane_closest_obs_dist_front_ = "
         << right_lane_closest_obs_dist_front_;
  ADEBUG << "right_lane_closest_obs_dist_back_ = "
         << right_lane_closest_obs_dist_back_;
  ADEBUG << "right_lane_front_obs_index_ = " << right_lane_front_obs_index_;
  ADEBUG << "right_lane_back_obs_index_ = " << right_lane_back_obs_index_;
}

bool LaneDecider::UpdateDecisionObsIndex(
    const int index, const pnc::SLPoint& ego_sl_point,
    const pnc::SLPoint& obstacle_sl_point, const double ego_start_s,
    const double ego_end_s, const SLBoundary& obstacle_slboundary,
    float* const closest_obs_dist_front, float* const closest_obs_dist_back,
    int* const closest_obs_front_index, int* const closest_obs_back_index) {
  bool is_obstacle_front =
      (obstacle_sl_point.s() > ego_sl_point.s()) ? true : false;
  double distance = 0;
  ADEBUG << "ego_end_s = " << ego_end_s;
  ADEBUG << "obstacle_slboundary.start_s() = " << obstacle_slboundary.start_s();

  if (is_obstacle_front) {
    distance = obstacle_slboundary.start_s() - ego_end_s;
    if (distance < *closest_obs_dist_front) {
      *closest_obs_dist_front = distance;
      *closest_obs_front_index = index - 1;
    }
  } else {
    distance = ego_start_s - obstacle_slboundary.end_s();
    if (distance > *closest_obs_dist_back) {
      *closest_obs_dist_back = distance;
      *closest_obs_back_index = index - 1;
    }
  }
  return true;
}

// If static obstacle exists in self lane, it is possible for lanechange
bool LaneDecider::CheckAheadObsIsStatic(
    const ReferenceLineInfo& cur_reference_line_info,
    LaneChangeDirection* direction) const {
  static uint64_t counter = 0;
  *direction = LaneChangeDirection::BOTH;
  if (current_lane_front_obs_index_ > 0) {
    auto* obst_ptr = cur_reference_line_info.path_decision()
                         .obstacles()
                         .Items()[current_lane_front_obs_index_];

    ADEBUG << "obst_ptr->speed() = " << obst_ptr->speed();
    if (obst_ptr) {
      if (obst_ptr->speed() < config_.static_obstacle_speed_threshold()) {
        counter++;
      } else {
        counter = 0;
      }
      if (counter > config_.obs_speed_counter_thr()) {
        counter = config_.obs_speed_counter_thr();
        return true;
      } else {
        return false;
      }
    } else {
      AWARN << "front obstacle is null in CheckAheadObsIsStaticFun";
      counter = 0;
      return false;
    }
  } else {
    ADEBUG << "front obstacle is not existed in CheckAheadObsIsStaticFun";
    counter = 0;
    return false;
  }
}

bool LaneDecider::CheckAheadObsSpeedIsLow(
    const ReferenceLineInfo& cur_reference_line_info, Frame* const frame,
    LaneChangeDirection* const direction) const {
  static uint64_t counter = 0;
  double obstacle_v = 0;
  if (current_lane_front_obs_index_ >= 0) {
    double current_speed =
        cur_reference_line_info.truck_state().tractor_state().linear_velocity();
    double target_cruise_speed =
        cur_reference_line_info.reference_line().max_speed_limit();
    double judge_speed = std::fmax(current_speed, target_cruise_speed);
    auto* obst_ptr = cur_reference_line_info.path_decision()
                         .obstacles()
                         .Items()[current_lane_front_obs_index_];
    // unit_test,temperay code.
    //  counter = 5;
    if (obst_ptr) {
      ADEBUG << "obst_ptr->speed(): = " << obst_ptr->speed()
             << " target_cruise_speed: = " << target_cruise_speed
             << " current_speed: = " << current_speed
             << "  counter: = " << counter
             << " current_lane_closest_obs_dist_front_: = "
             << current_lane_closest_obs_dist_front_;
      ADEBUG << "obs_speed_ratio = " << config_.obs_speed_ratio();
      ADEBUG << "obs_distance_thr = " << config_.obs_distance_thr();
      ADEBUG << "obstacle_v = " << obst_ptr->speed();
      ADEBUG << "judge_speed = " << judge_speed;
      if ((obst_ptr->speed() * config_.obs_speed_ratio() < judge_speed) &&
          (current_lane_closest_obs_dist_front_ < config_.obs_distance_thr())) {
        counter++;
      }
    } else {
      AWARN << "front static obstacle is null CheckAheadObsSpeedIsLowFun";
    }
  } else {
    counter = 0;
  }
  if (counter >= config_.obs_speed_counter_thr()) {
    ADEBUG << "low speed obstacle exists in CheckAheadObsSpeedIsLowFun";
    counter = config_.obs_speed_counter_thr();
    JudgeTrafficEfficiency(cur_reference_line_info, obstacle_v, frame,
                           direction);
    if (LaneChangeDirection::FORWARD != *direction) {
      return true;
    } else {
      return false;
    }
  }
  return false;
}

// Judge if it has enough speace for lanechange in adjacent lane.
bool LaneDecider::CheckNearLaneFrontAndBackSpace(
    const Frame& frame, const ReferenceLineInfo& cur_reference_line_info,
    const int closest_obs_front_index, const int closest_obs_back_index,
    const double closest_obs_dist_front, const double closest_obs_dist_back) {
  ADEBUG << "obst front: = " << closest_obs_dist_front
         << ", obst back: = " << closest_obs_dist_back;
  if (closest_obs_front_index >= 0) {
    double current_speed =
        frame.truck_state().tractor_state().linear_velocity();
    const Obstacle* front_obstacle_ptr = cur_reference_line_info.path_decision()
                                             .obstacles()
                                             .Items()[closest_obs_front_index];
    ADEBUG << "current speed:" << current_speed;
    double th_max_dist_front =
        current_speed * config_.max_safe_distance_front_time() +
        config_.min_obst_dist_front();
    double th_min_dist_front =
        current_speed * config_.min_safe_distance_front_time() +
        config_.min_obst_dist_front();
    ADEBUG << "th_min_dist_front = " << th_min_dist_front;
    ADEBUG << "closest_obs_dist_front = " << closest_obs_dist_front;
    if (closest_obs_dist_front < th_min_dist_front) {
      AERROR << "Obstacle too near!";
      return false;
    }

    // front obs dist is not far(middle far), check speed is satisfied
    if (closest_obs_dist_front < th_max_dist_front) {
      double satisfy_speed_min =
          current_speed * config_.in_safe_speed_front_ratio();  // 1.1
      ADEBUG << "front_obstacle_v = " << front_obstacle_ptr->speed();
      ADEBUG << "satisfy_speed_min = " << satisfy_speed_min;
      if (front_obstacle_ptr->speed() < satisfy_speed_min) {
        AERROR << "front obstacle speed is too low, satisfy_min_v:"
               << satisfy_speed_min
               << ", obs_v:" << front_obstacle_ptr->speed();
        return false;
      } else {
        return true;
      }
    }
  }

  if (closest_obs_back_index >= 0) {
    const Obstacle* back_obstacle_ptr = cur_reference_line_info.path_decision()
                                            .obstacles()
                                            .Items()[closest_obs_front_index];
    double current_speed =
        frame.truck_state().tractor_state().linear_velocity();
    double th_max_dist_back =
        -1.0 * (current_speed * config_.max_safe_distance_back_time() +
                config_.min_obst_dist_back());
    double th_min_dist_back =
        -1.0 * (current_speed * config_.min_safe_distance_back_time() +
                config_.min_obst_dist_back());
    if (closest_obs_dist_back > th_min_dist_back) {
      AERROR << "Back obstacle too near!";
      return false;
    }

    // back obs is not far(middle far), check speed is satisfied
    if (closest_obs_dist_back > th_max_dist_back) {
      double satisfy_speed_max =
          current_speed * config_.max_safe_speed_back_ratio();  // 0.9
      if (back_obstacle_ptr->speed() > satisfy_speed_max) {
        AERROR << "back obstacle speed too fast, satisfy_v_max:"
               << satisfy_speed_max << ", obs_v:" << back_obstacle_ptr->speed();
        return false;
      }
    }
  }
  return true;
}

bool LaneDecider::IsNeedChangeLane(
    const ReferenceLineInfo& cur_reference_line_info, Frame* const frame,
    LaneChangeDirection* const direction) {
  if (!CheckEgoSpeedSatisfied(*frame, cur_reference_line_info)) {
    return false;
  }

  GetNearObstaclesInfo(cur_reference_line_info, frame);

  if (CheckLongTimeOnNonRightRoad(cur_reference_line_info, frame, direction)) {
    ADEBUG << "On non-right road, need to change lane";
    return true;
  }

  if ((CheckAheadObsIsStatic(cur_reference_line_info, direction))) {
    ADEBUG << "Static obstacle is front, need to change lane";
    return true;
  }

  if (CheckAheadObsSpeedIsLow(cur_reference_line_info, frame, direction)) {
    ADEBUG << "Ahead low_speed osbtacle, need to change lane, direction is = "
           << static_cast<int>(*direction);
    return true;
  }
  return false;
}

bool LaneDecider::CheckLaneTypeSatisfied(
    const ReferenceLineInfo& cur_reference_line_info,
    const LaneChangeDirection& direction, Frame* const frame) const {
  ReferenceLineInfo* left_reference_info = frame->LeftReferenceLineInfo();
  ReferenceLineInfo* right_reference_info = frame->RightReferenceLineInfo();

  const pnc::TrajectoryPoint& planning_start_point =
      frame->planning_start_point();
  auto adc_sl_info = cur_reference_line_info.reference_line().GetFrenetPoint(
      planning_start_point.path_point());
  const double adc_frenet_s = adc_sl_info.s();

  if (left_reference_info && (direction == LaneChangeDirection::LEFT ||
                              direction == LaneChangeDirection::BOTH)) {
    pnc::AccommodationLaneType type;
    left_reference_info->reference_line().GetAccommodationLaneType(adc_frenet_s,
                                                                   type);
    if (!left_reference_info->reference_line().is_death_lane() &&
        !left_reference_info->reference_line().is_emergency_lane() &&
        type == pnc::AccommodationLaneType::NONE_ACCOMMODATION_LANE_TYPE) {
      return true;
    } else {
      ADEBUG << "Left lanetype is not available for lanechange";
      return false;
    }
  }

  if (right_reference_info && (direction == LaneChangeDirection::RIGHT ||
                               direction == LaneChangeDirection::BOTH)) {
    pnc::AccommodationLaneType type;
    right_reference_info->reference_line().GetAccommodationLaneType(
        adc_frenet_s, type);
    if (!right_reference_info->reference_line().is_death_lane() &&
        !right_reference_info->reference_line().is_emergency_lane() &&
        type == pnc::AccommodationLaneType::NONE_ACCOMMODATION_LANE_TYPE) {
      return true;
    } else {
      ADEBUG << "Left lanetype is not available for lanechange";
      return false;
    }
  }
  return false;
}

bool LaneDecider::CheckLaneMarkSatisfied(
    const Frame& frame, const ReferenceLineInfo& cur_reference_line_info,
    const LaneChangeDirection& direction) const {
  const pnc_map::ReferenceLine cur_reference_line =
      cur_reference_line_info.reference_line();
  pnc::LaneMarkingType left_lane_marker, right_lane_marker;
  const pnc::TrajectoryPoint& planning_start_point =
      frame.planning_start_point();
  auto adc_sl_info =
      cur_reference_line.GetFrenetPoint(planning_start_point.path_point());
  const double adc_frenet_s = adc_sl_info.s();
  cur_reference_line.GetLaneMarkingType(adc_frenet_s, left_lane_marker,
                                        right_lane_marker);
  ADEBUG << "direction = " << static_cast<int>(direction);

  if (direction == LaneChangeDirection::LEFT ||
      direction == LaneChangeDirection::BOTH) {
    if (left_lane_marker == pnc::LaneMarkingType::SINGLE_WHITE_DASHED_LINE ||
        left_lane_marker == pnc::LaneMarkingType::
                                LEFT_WHITE_SOLID_LINE_RIGHT_WHITE_DASHED_LINE) {
      return true;
    } else {
      ADEBUG << "left_lane_mark is not DASHED_LINE";
      return false;
    }
  } else if (direction == LaneChangeDirection::RIGHT ||
             direction == LaneChangeDirection::BOTH) {
    if (right_lane_marker == pnc::LaneMarkingType::SINGLE_WHITE_DASHED_LINE ||
        right_lane_marker ==
            pnc::LaneMarkingType::
                RIGHT_YELLOW_SOLID_LINE_LEFT_YELLOW_DASHED_LINE) {
      return true;
    } else {
      ADEBUG << "right_lane_mark is not DASHED_LINE";
      return false;
    }
  } else {
    ADEBUG << "error, target_direction = FORWARD";
    return false;
  }
}

bool LaneDecider::CheckEgoSpeedSatisfied(
    const Frame& frame,
    const ReferenceLineInfo& cur_reference_line_info) const {
  ADEBUG << "cur_truck_speed = "
         << cur_reference_line_info.truck_state()
                .tractor_state()
                .linear_velocity();
  if (cur_reference_line_info.truck_state().tractor_state().linear_velocity() <
      config_.ego_speed_limit_lane_change()) {
    return true;
  } else {
    AINFO << "cur_truck_speed is high and can't change lane";
    return false;
  }
}

// judge traffic flow efficience for possible lane_change .
// 禁止向左非最右侧车道换道；
void LaneDecider::JudgeTrafficEfficiency(
    const ReferenceLineInfo& cur_reference_line_info,
    const double front_obstacle_v, Frame* const frame,
    LaneChangeDirection* const direction) const {
  ADEBUG << "front_obstacle_v = " << front_obstacle_v;
  ADEBUG << "left_lane_front_obs_index_ = " << left_lane_front_obs_index_;
  ADEBUG << "right_lane_front_obs_index_ = " << right_lane_front_obs_index_;

  bool left_ok = false;
  if (left_lane_front_obs_index_ > 0) {
    const Obstacle* left_obst_ptr = cur_reference_line_info.path_decision()
                                        .obstacles()
                                        .Items()[left_lane_front_obs_index_];
    ADEBUG << "left efficiency: left obs speed: " << left_obst_ptr->speed();
    if (left_obst_ptr) {
      if (left_obst_ptr->speed() >=
          front_obstacle_v * config_.traffic_efficiency_ratio()) {
        left_ok = true;
      } else {
        left_ok = false;
      }
    } else {
      AWARN << "left low speed obstacle is null in JudgeTrafficEfficiencyFun";
      left_ok = false;
    }
  } else {
    left_ok = true;
  }
  ADEBUG << "left_ok = " << left_ok;
  ReferenceLineInfo* left_reference_line_info = frame->LeftReferenceLineInfo();
  if (left_reference_line_info) {
    if (!IsChangLaneforLeftRoad(cur_reference_line_info, frame)) {
      left_ok = false;
    }
  } else {
    left_ok = false;
  }

  bool right_ok = false;
  if (right_lane_front_obs_index_ > 0) {
    const Obstacle* right_obst_ptr = cur_reference_line_info.path_decision()
                                         .obstacles()
                                         .Items()[right_lane_front_obs_index_];
    if (right_obst_ptr) {
      ADEBUG << "traffic_efficiency_ratio = "
             << config_.traffic_efficiency_ratio();
      if (right_obst_ptr->speed() >=
          front_obstacle_v * config_.traffic_efficiency_ratio()) {
        right_ok = true;
      } else {
        right_ok = false;
      }
    } else {
      AWARN << "right low speed obstacle is null in JudgeTrafficEfficiencyFun";
      right_ok = false;
    }
  }

  ADEBUG << "left_ok = " << left_ok;
  ADEBUG << "right_ok = " << right_ok;
  if (left_ok && right_ok) {
    *direction = LaneChangeDirection::BOTH;
  } else if (left_ok && !right_ok) {
    *direction = LaneChangeDirection::LEFT;
  } else if (right_ok && !left_ok) {
    *direction = LaneChangeDirection::RIGHT;
  } else {
    *direction = LaneChangeDirection::FORWARD;
  }
}

bool LaneDecider::CheckLaneBend(
    const Frame& frame,
    const ReferenceLineInfo& cur_reference_line_info) const {
  double average_kappa = 0.0;
  for (const auto& iter :
       cur_reference_line_info.reference_line().reference_points()) {
    average_kappa += fabs(iter.kappa());
  }

  if (0.0 == config_.curv_radius_thr() ||
      cur_reference_line_info.reference_line().reference_points().size() == 0) {
    AERROR << "config_.curv_radius is zero!";
    return false;
  }

  average_kappa /=
      cur_reference_line_info.reference_line().reference_points().size();
  if (average_kappa > 1.0 / config_.curv_radius_thr()) {
    ADEBUG << "Curve kappa not satisfied:" << average_kappa
           << " > req:" << 1.0 / config_.curv_radius_thr();
    return false;
  } else {
    return true;
  }
}

bool LaneDecider::CheckLaneChangeEnd(Frame* frame) {
  std::list<ReferenceLineInfo>* reference_lne_infos =
      frame->GetReferenceLineInfos();
  pnc::Vec2d truck_xy{
      (*reference_lne_infos).front().truck_state().tractor_state().x(),
      (*reference_lne_infos).front().truck_state().tractor_state().y()};
  pnc::SLPoint truck_sl;
  (*reference_lne_infos).front().reference_line().XYToSL(truck_xy, &truck_sl);

  if (truck_sl.l() < config_.lane_change_l_thr()) {
    auto* reference_line_info_priority =
        frame->GetPrioritizedReferenceLineInfos();
    auto iter = (*reference_line_info_priority).begin();
    while (iter != reference_line_info_priority->end()) {
      if ((*iter)->is_change_lane()) {
        reference_line_info_priority->erase(iter);
      }
      iter++;
    }
    return true;
  }
  return false;
}

bool LaneDecider::LaneChangeJudge(
    const ReferenceLineInfo& cur_reference_line_info, Frame* const frame) {
  ADEBUG << "LaneChangeJudgeFun in";
  LaneChangeDirection direction = LaneChangeDirection::BOTH;
  bool is_need_change =
      IsNeedChangeLane(cur_reference_line_info, frame, &direction);
  ADEBUG << "direction = " << static_cast<int>(direction);
  ADEBUG << "is_need_change = " << is_need_change;

  if (is_need_change) {
    if (direction == LaneChangeDirection::LEFT ||
        direction == LaneChangeDirection::BOTH) {
      if (CheckNearLaneFrontAndBackSpace(
              *frame, cur_reference_line_info, left_lane_front_obs_index_,
              left_lane_back_obs_index_, left_lane_closest_obs_dist_front_,
              left_lane_closest_obs_dist_back_) &&
          CheckLaneMarkSatisfied(*frame, cur_reference_line_info, direction) &&
          CheckLaneTypeSatisfied(cur_reference_line_info, direction, frame) &&
          CheckLaneBend(*frame, cur_reference_line_info)) {
        change_direction_ = LaneChangeDirection::LEFT;
      }
    }

    if (direction == LaneChangeDirection::RIGHT ||
        direction == LaneChangeDirection::BOTH) {
      if (CheckNearLaneFrontAndBackSpace(
              *frame, cur_reference_line_info, right_lane_front_obs_index_,
              right_lane_back_obs_index_, right_lane_closest_obs_dist_front_,
              right_lane_closest_obs_dist_back_) &&
          CheckLaneMarkSatisfied(*frame, cur_reference_line_info, direction) &&
          CheckLaneTypeSatisfied(cur_reference_line_info, direction, frame) &&
          CheckLaneBend(*frame, cur_reference_line_info)) {
        change_direction_ = LaneChangeDirection::RIGHT;
      }
    }
  }
  ADEBUG << "change_direction_ = " << static_cast<int>(change_direction_);
  return change_direction_ == LaneChangeDirection::LEFT ||
         change_direction_ == LaneChangeDirection::RIGHT;
}
bool LaneDecider::CheckSpaceByDirection(
    const ReferenceLineInfo& cur_reference_line_info,
    const LaneChangeDirection& direction, Frame* const frame) {
  GetNearObstaclesInfo(cur_reference_line_info, frame);

  if (direction == LaneChangeDirection::LEFT) {
    if (CheckNearLaneFrontAndBackSpace(
            *frame, cur_reference_line_info, left_lane_front_obs_index_,
            left_lane_back_obs_index_, left_lane_closest_obs_dist_front_,
            left_lane_closest_obs_dist_back_)) {
      return true;
    } else {
      return false;
    }
  } else if (direction == LaneChangeDirection::RIGHT) {
    if (CheckNearLaneFrontAndBackSpace(
            *frame, cur_reference_line_info, right_lane_front_obs_index_,
            right_lane_back_obs_index_, right_lane_closest_obs_dist_front_,
            right_lane_closest_obs_dist_back_)) {
      return true;
    } else {
      return false;
    }
  } else {
    return false;
  }
}
void LaneDecider::SetPrioritizedReferenceLineInfos(
    const LaneChangeDirection& direction, Frame* const frame) {
  std::list<ReferenceLineInfo*> reference_line_infos_priority;
  ReferenceLineInfo* cur_reference_line_info =
      frame->CurrentReferenceLineInfo();

  if (direction == LaneChangeDirection::FORWARD) {
    ADEBUG << "forward, only one refrence_line";
    reference_line_infos_priority.push_back(cur_reference_line_info);
  } else if (direction == LaneChangeDirection::LEFT) {
    ADEBUG << "LEFT reference_line_info need to be added";
    if (frame->LeftReferenceLineInfo()) {
      reference_line_infos_priority.push_back(frame->LeftReferenceLineInfo());
    }
    reference_line_infos_priority.push_back(cur_reference_line_info);
  } else if (direction == LaneChangeDirection::RIGHT) {
    if (frame->RightReferenceLineInfo()) {
      reference_line_infos_priority.push_back(frame->RightReferenceLineInfo());
    }
    reference_line_infos_priority.push_back(cur_reference_line_info);
  }

  for (auto ref : reference_line_infos_priority) {
    ADEBUG << "ref->reference_line().id()" << ref->reference_line().id();
  }
  frame->SetPrioritizedReferenceLineInfos(reference_line_infos_priority);
}

bool LaneDecider::CheckLongTimeOnNonRightRoad(
    const ReferenceLineInfo& cur_reference_line_info, Frame* const frame,
    LaneChangeDirection* const direction) const {
  double now = pnc::Time::NowInSeconds();
  if (IsOnNonRightRoad(cur_reference_line_info, frame) &&
      (now - non_right_lane_time_) > config_.non_right_lane_running_time()) {
    *direction = LaneChangeDirection::RIGHT;
    ADEBUG << "truck is on non-right road for a long time";
    return true;
  } else {
    return false;
  }
}

// TODO:reference_line nums will depend on map interface.
// It will be modified in future;
bool LaneDecider::IsOnNonRightRoad(
    const ReferenceLineInfo& cur_reference_line_info,
    Frame* const frame) const {
  const auto* reference_line_infos = frame->GetReferenceLineInfos();
  pnc::LaneOrder cur_lane_order =
      cur_reference_line_info.reference_line().lane_order();
  if ((*reference_line_infos).size() <= 3) {
    if (cur_lane_order == pnc::LaneOrder::FIRST_LANE) {
      return false;
    } else {
      ADEBUG << "truck is on non-right road,road_size <= 3";
      return true;
    }
  } else if ((*reference_line_infos).size() >= 4) {
    if (cur_lane_order == pnc::LaneOrder::FIRST_LANE ||
        cur_lane_order == pnc::LaneOrder::SECOND_LANE) {
      return false;
    } else {
      ADEBUG << "truck is on non-right road road_size >= 4";
      return true;
    }
  }
  return false;
}

// TODO:reference_line nums will depend on map interface.
// It will be modified in future;
bool LaneDecider::IsChangLaneforLeftRoad(
    const ReferenceLineInfo& cur_reference_line_info,
    Frame* const frame) const {
  const auto* reference_line_infos = frame->GetReferenceLineInfos();
  pnc::LaneOrder cur_lane_order =
      cur_reference_line_info.reference_line().lane_order();
  if ((*reference_line_infos).size() <= 1) {
    ADEBUG << "There is no left lane, lane change is not allowed";
    return false;
  } else if ((*reference_line_infos).size() <= 4) {
    if (cur_lane_order == pnc::LaneOrder::FIRST_LANE) {
      return true;
    } else {
      return false;
    }
  }
}

void LaneDecider::UpdateStatus(const LaneChangeStatus::Status& status_code,
                               const double timestamp,
                               const std::string& path_id) {
  LaneChangeStatus* lane_change_status =
      internal_->mutable_planning_status()->mutable_lane_change_status();
  lane_change_status->set_timestamp(timestamp);
  lane_change_status->set_path_id(path_id);
  lane_change_status->set_status(status_code);
}
}  // namespace planning
}  // namespace deepway
