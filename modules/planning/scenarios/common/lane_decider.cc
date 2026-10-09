/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "scenarios/common/lane_decider.h"

#include "common/file/file.h"
#include "common/logger.h"
#include "common/util/coordinate.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/truck_state/truck_state_provider.h"
#include "platoon/lead_vehicle.h"
#include "platoon/target_vehicle.h"
#include "common/planning_gflags/planning_gflags.h"
#include "patterns/pattern_fsm.h"
#include "pnc_map/topology_cognition/road_topology_helper.h"
#include "common/util/truck_helper.h"

namespace deepway {
namespace planning {

std::deque<uint8_t> LaneDecider::has_low_speed_obst_queue_;
bool LaneDecider::allow_use_negative_direction_lane_ = false;

LaneDecider::LaneDecider(std::shared_ptr<PlanningInternal>& internal)
    : internal_(internal) {
  pnc::File::GetProtoConfig<LaneDeciderConfig>(
      FLAGS_lane_decider_default_config_file, &config_);
  AINFO << "Default Lane Decider Config: ";
  AINFO << config_.DebugString();
  load_default_config_ = true;
  truck_config_ = pnc::TruckConfigProvider::GetConfig();
  lane_change_speed_decider_ptr_.reset(new LaneChangeSpeedDecider(config_));
  if (!LoadLaneChangeDisJudgeScheduler()) {
    AERROR << "Load Lane Change Distance Judge Scheduler Fialed.";
  }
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
  AINFO << "Switch Scenario, Lane Decider Config: ";
  AINFO << config_.DebugString();
  truck_config_ = pnc::TruckConfigProvider::GetConfig();
  lane_change_speed_decider_ptr_.reset(new LaneChangeSpeedDecider(config_));
  if (!LoadLaneChangeDisJudgeScheduler()) {
    AERROR << "Load Lane Change Distance Judge Scheduler Fialed.";
  }
}

void LaneDecider::SelectPlatoonCruisingRefLine(
    const std::shared_ptr<ReferenceLineInfo>& cur_ref_line,
    const std::shared_ptr<ReferenceLineInfo>& leader_ref_line,
    const bool& prioritize_follow_leader,
    std::list<std::shared_ptr<ReferenceLineInfo>>* ref_line_list) {
  if (prioritize_follow_leader) {
    if (leader_ref_line) {
      ADEBUG << "reference line: leader path";
      ref_line_list->push_back(leader_ref_line);
    } else if (cur_ref_line) {
      ADEBUG << "reference line: ego lane";
      ref_line_list->push_back(cur_ref_line);
    }
  } else {
    if (cur_ref_line) {
      ADEBUG << "reference line: ego lane";
      ref_line_list->push_back(cur_ref_line);
    } else if (leader_ref_line) {
      ADEBUG << "reference line: leader path";
      ref_line_list->push_back(leader_ref_line);
    }
  }
}

bool LaneDecider::PlatooningProcess(Frame* const frame) {
  // auto reference_line_infos = frame->GetReferenceLineInfos();
  // ADEBUG << "reference_line_infos.size() = " << reference_line_infos.size();
  auto cur_reference_line_info = frame->GetCurrentReferenceLineInfo();
  auto leader_reference_line_info = frame->GetPlatoonLeaderReferenceLineInfo();
  auto reference_line_infos = frame->GetReferenceLineInfos();
  std::list<std::shared_ptr<ReferenceLineInfo>> reference_line_infos_priority;
  if (!leader_reference_line_info && !cur_reference_line_info) {
    AERROR << "not has leader_reference_line_info and cur_reference_line_info";
    return false;
  }

  is_leader_lane_change_ = LeadVehicle::Instance()->is_lane_change();
  ADEBUG << "is_leader_lane_change_: " << is_leader_lane_change_;
  auto* lane_change_status =
      internal_->mutable_planning_status()->mutable_lane_change_status();

  if (reference_line_infos.empty() || !cur_reference_line_info) {
    ADEBUG << "Reference_infos empty or cur_reference_line_info is not "
              "existed.";
    reference_line_infos_priority.push_back(leader_reference_line_info);
    UpdateStatus(LaneChangeStatus::LANE_FOLLOW, pnc::Time::NowInSeconds(),
                 leader_reference_line_info->reference_line().id());
    frame->SetPrioritizedReferenceLineInfos(reference_line_infos_priority);
    return true;
  }

  if (!LaneDeciderInit(frame)) {
    AERROR << "Lane_Decider inits with failure";
    if (leader_reference_line_info) {
      ADEBUG << "use leader reference line";
      reference_line_infos_priority.push_back(leader_reference_line_info);
      UpdateStatus(LaneChangeStatus::LANE_FOLLOW, pnc::Time::NowInSeconds(),
                   leader_reference_line_info->reference_line().id());
      frame->SetPrioritizedReferenceLineInfos(reference_line_infos_priority);
      return true;
    } else {
      ADEBUG << "not has valid reference line"; 
      return false;
    }
  }

  SystemStatusTreatment(frame);
  PreLaneChangeDesisionPlatoon(frame);

  ADEBUG << "prioritize_follow_leader_: " << prioritize_follow_leader_;

  if (lane_change_status->status() == LaneChangeStatus::LANE_FOLLOW) {
    ADEBUG << "Lane follow, select platoon cruise ref line";
    SelectPlatoonCruisingRefLine(
        cur_reference_line_info, leader_reference_line_info,
        prioritize_follow_leader_, &reference_line_infos_priority);
    if (pre_desision_direction_ != LaneChangeDirection::FORWARD) {
      last_lane_change_status_ = LaneChangeStatus::LANE_FOLLOW;
      UpdateStatus(LaneChangeStatus::LANE_CHANGE_PREPARE, current_time_,
                   cur_reference_line_info_->reference_line().id());
      ADEBUG << "update status lane_follow to lane_change_prepare";
      space_satisfied_counter_ = 0;
    }
  } else if (lane_change_status->status() ==
             LaneChangeStatus::LANE_CHANGE_PREPARE) {
    if (pre_desision_direction_ != LaneChangeDirection::FORWARD) {
      if ((CheckSpaceByDirection(frame) && CheckLateralSpaceByCurRefLine())) {
        space_satisfied_counter_++;
      } else {
        SelectSpaceByDirection(frame);
        space_satisfied_counter_ = 0;
      }
      ADEBUG << "space_satisfied_counter_: " << space_satisfied_counter_;
      if (space_satisfied_counter_ > 0) {
        space_satisfied_counter_ = 0;
        ADEBUG << "lane change prepare, change space satisfied, update "
                  "status lane_change_prepare to lane_change";
        reference_line_infos_priority.push_back(leader_reference_line_info);
        last_lane_change_status_ = LaneChangeStatus::LANE_CHANGE_PREPARE;
        UpdateStatus(LaneChangeStatus::LANE_CHANGE, current_time_,
                     cur_reference_line_info_->reference_line().id());
      } else {
        ADEBUG << "lane change prepare, change space not satisfied";
        reference_line_infos_priority.push_back(cur_reference_line_info_);
      }
    } else {
      space_satisfied_counter_ = 0;
      ADEBUG << "lane change prepare, lane change direction is forward";
      SelectPlatoonCruisingRefLine(
          cur_reference_line_info, leader_reference_line_info,
          prioritize_follow_leader_, &reference_line_infos_priority);
      last_lane_change_status_ = LaneChangeStatus::LANE_CHANGE_PREPARE;
      UpdateStatus(LaneChangeStatus::LANE_FOLLOW, current_time_,
                   cur_reference_line_info_->reference_line().id());
    }
  } else if (lane_change_status->status() == LaneChangeStatus::LANE_CHANGE) {
    prioritize_follow_leader_ = true;
    if (is_platoon_in_same_lane_ &&
        (cur_reference_line_info_->reference_line().id() !=
             lane_change_status->path_id() ||
         current_time_ - lane_change_status->timestamp() >
             config_.max_platoon_lane_change_time())) {
      ADEBUG << "lane change finished, update status lane_change to "
                "lane_follow";
      last_lane_change_status_ = LaneChangeStatus::LANE_CHANGE;
      UpdateStatus(LaneChangeStatus::LANE_FOLLOW, current_time_,
                   cur_reference_line_info_->reference_line().id());
      SelectPlatoonCruisingRefLine(
          cur_reference_line_info, leader_reference_line_info,
          prioritize_follow_leader_, &reference_line_infos_priority);
    } else {
      ADEBUG << "lane changing ......";
      if (!CheckSpaceByDirection(frame)) {
        UpdateStatus(LaneChangeStatus::LANE_FOLLOW, current_time_,
                     cur_reference_line_info_->reference_line().id());
        last_lane_change_status_ = LaneChangeStatus::LANE_CHANGE;
        ADEBUG << "update status lane_change to lane_follow, lane change "
                  "failure, space is not content";
        prioritize_follow_leader_ = false;
      }
      SelectPlatoonCruisingRefLine(
          cur_reference_line_info, leader_reference_line_info,
          prioritize_follow_leader_, &reference_line_infos_priority);
    }
  } else {
    AERROR << "lane change status unknown";
    SelectPlatoonCruisingRefLine(
        cur_reference_line_info, leader_reference_line_info,
        prioritize_follow_leader_, &reference_line_infos_priority);
  }
  frame->SetPrioritizedReferenceLineInfos(reference_line_infos_priority);

  // status storage
  last_left_lane_width_ = left_lane_width_;
  last_right_lane_width_ = right_lane_width_;
  last_front_bumper_sl_.set_l(front_bumper_sl_.l());
  return true;
}

bool LaneDecider::VehicleFollowProcess(Frame* const frame) {
  auto cur_reference_line_info = frame->GetCurrentReferenceLineInfo();
  auto target_vehicle_reference_line_info =
      frame->GetSocialTargetVehicleReferenceLineInfo();
  std::list<std::shared_ptr<ReferenceLineInfo>> reference_line_infos_priority;
  if (TargetVehicle::Instance()->has_target_vehicle() &&
      target_vehicle_reference_line_info) {
    ADEBUG << "reference line: target vehicle path";
    reference_line_infos_priority.push_back(target_vehicle_reference_line_info);
  } else if (cur_reference_line_info) {
    ADEBUG << "reference line: ego lane";
    reference_line_infos_priority.push_back(cur_reference_line_info);
  } else {
    AERROR << "not has target_vehicle_reference_line_info and "
              "cur_reference_line_info";
    return false;
  }
  frame->SetPrioritizedReferenceLineInfos(reference_line_infos_priority);
  UpdateStatus(LaneChangeStatus::LANE_FOLLOW, pnc::Time::NowInSeconds(),
               frame->ego_lane_id());
  return true;
}

bool LaneDecider::Process(Frame* const frame) {
  ADEBUG << "reckless_lane_change_ = " << reckless_lane_change_;
  ADEBUG << "ignore_target_lane_front_obst_ = " << ignore_target_lane_front_obst_;
  auto* lane_change_status =
      internal_->mutable_planning_status()->mutable_lane_change_status();
  auto reference_line_infos = frame->GetReferenceLineInfos();
  ADEBUG << "reference_line_infos.size() = " << reference_line_infos.size();
  auto cur_refrence_line_info = frame->GetCurrentReferenceLineInfo();

  if (reference_line_infos.empty() || !cur_refrence_line_info) {
    AERROR << "Reference_infos empty or cur_reference_line_info is not existed.";
    return false;
  }

  if (!LaneDeciderInit(frame)) {
    AERROR << "Lane_Decider inits with failure";
    return false;
  }

  SystemStatusTreatment(frame);
  
  if (change_direction_enable_ &&
      lane_change_status->status() == LaneChangeStatus::LANE_FOLLOW) {
    pre_desision_direction_ = change_direction_by_paddle_;
    change_direction_ = change_direction_by_paddle_;
    UpdateStatus(LaneChangeStatus::LANE_CHANGE, current_time_, frame->ego_lane_id());
  }

  if (lane_change_status->status() == LaneChangeStatus::LANE_FOLLOW) {
    ADEBUG << "lane follow status";
    if (IsNeedChangeLane(frame) && CheckLaneByDirection() &&
        (CheckSpaceByDirection(frame) || SelectSpaceByDirection(frame))) {
      double lane_follow_keep_time =
          is_on_highway_ ? config_.lane_follow_keep_time().highway()
                              : config_.lane_follow_keep_time().city();
      ADEBUG << "lane follow time: " << current_time_ - lane_change_status->timestamp();
      if (current_time_ - lane_change_status->timestamp() >
          lane_follow_keep_time || reckless_lane_change_) {
        UpdateStatus(LaneChangeStatus::LANE_CHANGE_PREPARE, current_time_,
                     frame->ego_lane_id());
        ADEBUG << "update status lane_follow to lane_change_prepare";
      } else {
        ADEBUG << "lane_follow waits for lane_follow_keep_time to lane_prepare";
      }
    }
  } else if (lane_change_status->status() ==
             LaneChangeStatus::LANE_CHANGE_PREPARE) {
    ADEBUG << "lane prepare status";
    double lane_change_prepare_keep_time =
        is_on_highway_ ? config_.lane_change_prepare_keep_time().highway()
                            : config_.lane_change_prepare_keep_time().city();
    if (IsNeedChangeLane(frame)) {
      if (CheckLaneByDirection()) {
        if (CheckSpaceByDirection(frame)) {
          if (current_time_ - lane_change_status->timestamp() >
              lane_change_prepare_keep_time) {
            ADEBUG << "update status lane_change_prepare to lane_change";
            change_direction_ = pre_desision_direction_;
            no_need_change_counter_ = 0;
            UpdateStatus(LaneChangeStatus::LANE_CHANGE, current_time_,
                         frame->ego_lane_id());
          } else {
            ADEBUG << "lane_prepare waits for prepare_keep_time to lane_change";
          }
        } else {
          static int select_space_failure_counter = 0;
          if (SelectSpaceByDirection(frame)) {
            if (current_time_ - lane_change_status->timestamp() >
                config_.lane_change_max_prepare_keep_time()) {
              no_need_change_counter_ = 0;
              select_space_failure_counter = 0;
              UpdateStatus(LaneChangeStatus::LANE_FOLLOW, current_time_,
                           frame->ego_lane_id());
              pre_desision_direction_ = LaneChangeDirection::FORWARD;
              AERROR << "select space process is timeout, update status "
                        "lane_change_prepare to lane_follow ";
            }
          } else {
            select_space_failure_counter++;
          }
          if (select_space_failure_counter >
              config_.select_space_failure_counter()) {
            select_space_failure_counter = 0;
            UpdateStatus(LaneChangeStatus::LANE_FOLLOW, current_time_,
                         frame->ego_lane_id());
            pre_desision_direction_ = LaneChangeDirection::FORWARD;
            ADEBUG << "select space process can't select available space in "
                      "time, update status lane_change_prepare to lane_follow ";
          }
        }
      } else {
        no_need_change_counter_ = 0;
        ADEBUG << "lane condition is not allowed, update status "
                  "lane_change_prepare to lane_follow";
        UpdateStatus(LaneChangeStatus::LANE_FOLLOW, current_time_, frame->ego_lane_id());
      }
    } else {
      ADEBUG << "lane change need is not exsited in prerapre, update status "
                "lane_change_prepare to lane_follow";
      UpdateStatus(LaneChangeStatus::LANE_FOLLOW, current_time_, frame->ego_lane_id());
      reckless_lane_change_ = false;
      ignore_target_lane_front_obst_ = false;
    }
  } else if (lane_change_status->status() == LaneChangeStatus::LANE_CHANGE) {
    PreDecisionForPullOver(&change_direction_);
    ADEBUG << "lane change status, derection is : ";
    DirectionDebugLog(change_direction_);
    if (!IsChangeSuccessByFrontBumperPos(change_direction_)) {
      if (last_change_direction_enable_ && !change_direction_enable_) {
        UpdateStatus(LaneChangeStatus::LANE_FOLLOW, current_time_, frame->ego_lane_id());
        pre_desision_direction_ = LaneChangeDirection::FORWARD;
        change_direction_ = LaneChangeDirection::FORWARD;
        change_direction_by_paddle_ = LaneChangeDirection::FORWARD;
        change_direction_enable_ = false;
        ADEBUG << "update status lane_change to lane_follow, lane change conceled by paddle";
      }
      if (!last_change_direction_enable_ && !change_direction_enable_) {
        // if (IsNeedChangeLane(frame)) {
        // if (!CheckLaneByDirection()) {
        //   UpdateStatus(LaneChangeStatus::LANE_FOLLOW, current_time_,
        //                frame->ego_lane_id());
        //   pre_desision_direction_ = LaneChangeDirection::FORWARD;
        //   change_direction_ = LaneChangeDirection::FORWARD;
        //   ADEBUG << "update status lane_change to lane_follow, lane change "
        //             "failure, lane condition is not content";
        // }
        if (!CheckSpaceByDirection(frame)) {
          UpdateStatus(LaneChangeStatus::LANE_FOLLOW, current_time_,
                       frame->ego_lane_id());
          pre_desision_direction_ = LaneChangeDirection::FORWARD;
          change_direction_ = LaneChangeDirection::FORWARD;
          reckless_lane_change_ = false;
          ignore_target_lane_front_obst_ = false;
          ADEBUG << "update status lane_change to lane_follow, lane change "
                    "failure, space is not content";
        }
        // } else {
        //   UpdateStatus(LaneChangeStatus::LANE_FOLLOW, current_time_,
        //                frame->ego_lane_id());
        //   pre_desision_direction_ = LaneChangeDirection::FORWARD;
        //   change_direction_ = LaneChangeDirection::FORWARD;
        //   ADEBUG << "update status lane_change to lane_follow, lane change "
        //             "need is not exsited in lane_change";
        // }
      }
    } else {
      ADEBUG << "lane_change sucess, do not check lane and space, but lane_change "
                "machine still in lane_change";
      if (cur_refrence_line_info->reference_line().id() !=
          lane_change_status->path_id()) {
        if (!lane_change_status->has_change_start_point()) {
          UpdateStatus(LaneChangeStatus::LANE_FOLLOW, current_time_,
                       frame->ego_lane_id());
          pre_desision_direction_ = LaneChangeDirection::FORWARD;
          change_direction_ = LaneChangeDirection::FORWARD;
          change_direction_by_paddle_ = LaneChangeDirection::FORWARD;
          change_direction_enable_ = false;
          reckless_lane_change_ = false;
          ignore_target_lane_front_obst_ = false;
          ADEBUG << "update status lane_change to lane_follow, lane change "
                    "success w/o checking lane change start point";
        } else {
          double change_start_x = lane_change_status->change_start_point().x();
          double change_start_y = lane_change_status->change_start_point().y();
          // transform change start point from local to vehicle coordinate
          auto localize_pose = pnc::TruckStateProvider::localize_pose();
          pnc::TransformLocalToVehicleCoord(localize_pose.x, localize_pose.y,
                                            localize_pose.heading,
                                            &change_start_x, &change_start_y);
          pnc::Vec2d start_point(change_start_x, change_start_y);
          pnc::SLPoint start_point_sl;
          cur_refrence_line_info->reference_line().XYToSL(start_point,
                                                          &start_point_sl);
          ADEBUG << "start_point_xy: x = " << change_start_x
                 << ", y = " << change_start_y
                 << ", start_point_sl: s = " << start_point_sl.s()
                 << ", l = " << start_point_sl.l()
                 << ", truck_sl_: s = " << truck_sl_.s()
                 << ", l = " << truck_sl_.l();
          if (std::abs(start_point_sl.l()) >
              (left_lane_width_ + right_lane_width_) / 2) {
            UpdateStatus(LaneChangeStatus::LANE_FOLLOW, current_time_,
                         frame->ego_lane_id());
            pre_desision_direction_ = LaneChangeDirection::FORWARD;
            change_direction_ = LaneChangeDirection::FORWARD;
            change_direction_by_paddle_ = LaneChangeDirection::FORWARD;
            change_direction_enable_ = false;
            reckless_lane_change_ = false;
            ignore_target_lane_front_obst_ = false;
            ADEBUG << "update status lane_change to lane_follow, lane change "
                      "success with checking lane change start point";
          }
        }
      }
    }
  }
 
  bool set_prioritized_reference_status = false;
  if (lane_change_status->status() == LaneChangeStatus::LANE_CHANGE) {
    set_prioritized_reference_status =
        SetPrioritizedReferenceLineInfos(change_direction_, frame);
  } else {
    set_prioritized_reference_status =
        SetPrioritizedReferenceLineInfos(LaneChangeDirection::FORWARD, frame);
  }
  if (!set_prioritized_reference_status) {
    return false;
  }

  //status storage
  last_left_lane_width_ = left_lane_width_;
  last_right_lane_width_ = right_lane_width_;
  last_front_bumper_sl_.set_l(front_bumper_sl_.l());
  last_change_direction_enable_ = change_direction_enable_;

  return true;
}

bool LaneDecider::Process(
    const std::string& target_lane_id,
    Frame* const frame,
    bool* const ignore_prepare) {
  auto* lane_change_status =
      internal_->mutable_planning_status()->mutable_lane_change_status();
  auto reference_line_infos = frame->GetReferenceLineInfos();
  auto cur_refrence_line_info = frame->GetCurrentReferenceLineInfo();
  if (reference_line_infos.empty() || !cur_refrence_line_info) {
    AERROR << "Ramp Stage: Reference lines error";
    return false;
  }
  if (!LaneDeciderInit(frame)) {
    AERROR << "Lane_Decider inits with failure";
    return false;
  }
 
  SystemStatusTreatment(frame);

  static int lane_change_stay_counter = 0;
  const int stay_threshold = std::numeric_limits<int>::max();
  std::string left_lane_id = left_reference_line_info_
                                 ? left_reference_line_info_->reference_line().id()
                                 : "No Left";
  std::string right_lane_id = right_reference_line_info_
                                 ? right_reference_line_info_->reference_line().id()
                                 : "No Right";
  double lane_change_prepare_keep_time =
      is_on_highway_ ? config_.lane_change_prepare_keep_time().highway()
                          : config_.lane_change_prepare_keep_time().city();
  // const int stay_threshold = *ignore_prepare ? 10 :
  // std::numeric_limits<int>::max();
  switch (lane_change_status->status()) {
    case LaneChangeStatus::LANE_FOLLOW:
      lane_change_stay_counter = 0;
      if (target_lane_id == frame->ego_lane_id()) {
        ADEBUG << "Ramp Stage: target lane equal with ego, keep forward";
        *ignore_prepare = false;
        UpdateStatus(LaneChangeStatus::LANE_FOLLOW, current_time_, frame->ego_lane_id());
      } else if (target_lane_id != left_lane_id &&
                 target_lane_id != right_lane_id) {
        ADEBUG << "Ramp Stage: target lane " << target_lane_id
               << " not reachable, keep forward";
        *ignore_prepare = false;
        UpdateStatus(LaneChangeStatus::LANE_FOLLOW, current_time_, frame->ego_lane_id());
      } else {
        pre_desision_direction_ = target_lane_id == left_lane_id
                                      ? LaneChangeDirection::LEFT
                                      : LaneChangeDirection::RIGHT;
        if (CheckLaneByDirection()) {
          if (CheckSpaceByDirection(frame)) {
            ADEBUG << "Ramp Stage: update status to lane_change";
            change_direction_ = pre_desision_direction_;
            UpdateStatus(LaneChangeStatus::LANE_CHANGE, current_time_,
                         frame->ego_lane_id());
          } else if (!*ignore_prepare && SelectSpaceByDirection(frame)) {
            ADEBUG << "Ramp Stage: update status to lane_change_prepare";
            UpdateStatus(LaneChangeStatus::LANE_CHANGE_PREPARE, current_time_,
                         frame->ego_lane_id());
          } else {
            ADEBUG << "Ramp Stage: space not satisfied, keep forward";
            UpdateStatus(LaneChangeStatus::LANE_FOLLOW, current_time_,
                         frame->ego_lane_id());
          }
        } else {
          ADEBUG << "Ramp Stage: lane not satisfied, keep forward";
          *ignore_prepare = false;
          UpdateStatus(LaneChangeStatus::LANE_FOLLOW, current_time_,
                       frame->ego_lane_id());
        }
      }
      break;
    case LaneChangeStatus::LANE_CHANGE_PREPARE:
      lane_change_stay_counter = 0;
      if (CheckLaneByDirection()) {
        if (CheckSpaceByDirection(frame)) {
          if (*ignore_prepare ||
              current_time_ - lane_change_status->timestamp() >
                  lane_change_prepare_keep_time) {
            ADEBUG << "update status lane_change_prepare to lane_change";
            change_direction_ = pre_desision_direction_;
            no_need_change_counter_ = 0;
            UpdateStatus(LaneChangeStatus::LANE_CHANGE, current_time_,
                         frame->ego_lane_id());
          }
        } else {
          static int select_space_failure_counter = 0;
          if (SelectSpaceByDirection(frame)) {
            if (current_time_ - lane_change_status->timestamp() >
                config_.lane_change_max_prepare_keep_time()) {
              no_need_change_counter_ = 0;
              select_space_failure_counter = 0;
              UpdateStatus(LaneChangeStatus::LANE_FOLLOW, current_time_,
                           frame->ego_lane_id());
              pre_desision_direction_ = LaneChangeDirection::FORWARD;
              ADEBUG << "select space process is timeout, update status "
                        "lane_change_prepare to lane_follow";
            }
          } else {
            select_space_failure_counter++;
          }
          if (select_space_failure_counter >
              config_.select_space_failure_counter()) {
            select_space_failure_counter = 0;
            UpdateStatus(LaneChangeStatus::LANE_FOLLOW, current_time_,
                         frame->ego_lane_id());
            pre_desision_direction_ = LaneChangeDirection::FORWARD;
            ADEBUG << "select space process can't select available space in "
                      "time, update status "
                      "lane_change_prepare to lane_follow";
          }
        }
      } else {
        no_need_change_counter_ = 0;
        *ignore_prepare = false;
        ADEBUG << "lane is not allowed, update status lane_change_prepare to lane_follow";
        UpdateStatus(LaneChangeStatus::LANE_FOLLOW, current_time_, frame->ego_lane_id());
      }
      break;
    case LaneChangeStatus::LANE_CHANGE: {
      ++lane_change_stay_counter;
      double lane_change_sucess_judge_dis =
          (change_direction_ == LaneChangeDirection::LEFT
               ? last_left_lane_width_
               : last_right_lane_width_) -
          config_.lane_change_sucess_judge_buffer();
      ADEBUG << "last bumper l = " << last_front_bumper_sl_.l();
      ADEBUG << "lane_change_sucess_judge_dis = "
             << lane_change_sucess_judge_dis;
      if (std::fabs(last_front_bumper_sl_.l()) < lane_change_sucess_judge_dis) {
        // if (!CheckLaneByDirection() &&
        //     lane_change_stay_counter < stay_threshold) {
        //   UpdateStatus(LaneChangeStatus::LANE_FOLLOW, current_time_,
        //                frame->ego_lane_id());
        //   pre_desision_direction_ = LaneChangeDirection::FORWARD;
        //   change_direction_ = LaneChangeDirection::FORWARD;
        //   *ignore_prepare = false;
        //   ADEBUG << "update status lane_change to lane_follow, lane change "
        //             "failure, lane condition is not content";
        // }
        if (!CheckSpaceByDirection(frame) &&
            lane_change_stay_counter < stay_threshold) {
          UpdateStatus(LaneChangeStatus::LANE_FOLLOW, current_time_,
                       frame->ego_lane_id());
          pre_desision_direction_ = LaneChangeDirection::FORWARD;
          change_direction_ = LaneChangeDirection::FORWARD;
          ADEBUG << "update status lane_change to lane_follow, lane change "
                    "failure, space  is not content";
        }
      } else {
        ADEBUG << "lane_change sucess, not check lane and space "
                  ", but lane_change state still in lane_change";
        if (frame->ego_lane_id() == target_lane_id) {
          UpdateStatus(LaneChangeStatus::LANE_FOLLOW, current_time_,
                       frame->ego_lane_id());
          pre_desision_direction_ = LaneChangeDirection::FORWARD;
          change_direction_ = LaneChangeDirection::FORWARD;
          *ignore_prepare = false;
          ADEBUG << "Ramp Stage: lane change sucess";
        }
      }
      break;
    }
    default:
      lane_change_stay_counter = 0;
      ADEBUG << "Ramp Stage: lane_change_status->status() error ";
      break;
  }

  last_left_lane_width_ = left_lane_width_;
  last_right_lane_width_ = right_lane_width_;
  last_front_bumper_sl_.set_l(front_bumper_sl_.l());
  ADEBUG << "Ramp Stage: ";
  ADEBUG << "pre_desision_direction_ = ";
  DirectionDebugLog(pre_desision_direction_);
  ADEBUG << "change_direction_ = ";
  DirectionDebugLog(change_direction_);
  ADEBUG << "lane_change_status after judgement = "
         << lane_change_status->status()
         << "ignore_prepare = " << *ignore_prepare;
  bool set_prioritized_reference_status = false;
  if (lane_change_status->status() == LaneChangeStatus::LANE_CHANGE) {
    set_prioritized_reference_status =
        SetPrioritizedReferenceLineInfos(change_direction_, frame);
  } else {
    set_prioritized_reference_status =
        SetPrioritizedReferenceLineInfos(LaneChangeDirection::FORWARD, frame);
  }

  return set_prioritized_reference_status;
}

void LaneDecider::GetNearObstaclesInfo(Frame* const frame) {
  current_lane_front_obs_index_ = -1;
  current_lane_back_obs_index_ = -1;
  left_lane_front_obs_index_ = -1;
  left_lane_back_obs_index_ = -1;
  right_lane_front_obs_index_ = -1;
  right_lane_back_obs_index_ = -1;
  left_left_lane_front_obs_index_ = -1;
  left_left_lane_back_obs_index_ = -1;
  right_right_lane_front_obs_index_ = -1;
  right_right_lane_back_obs_index_ = -1;

  left_lane_obs_indexes_.clear();
  left_left_lane_obs_indexes_.clear();
  right_lane_obs_indexes_.clear();
  right_right_lane_obs_indexes_.clear();

  // Init distance between obstacle and ego.
  current_lane_closest_obs_dist_front_ = std::numeric_limits<float>::max();
  current_lane_closest_obs_dist_back_ = std::numeric_limits<float>::max();
  left_lane_closest_obs_dist_front_ = std::numeric_limits<float>::max();
  left_lane_closest_obs_dist_back_ = std::numeric_limits<float>::max();
  right_lane_closest_obs_dist_front_ = std::numeric_limits<float>::max();
  right_lane_closest_obs_dist_back_ = std::numeric_limits<float>::max();
  left_left_lane_closest_obs_dist_front_ = std::numeric_limits<float>::max();
  left_left_lane_closest_obs_dist_back_ = std::numeric_limits<float>::max();
  right_right_lane_closest_obs_dist_front_ = std::numeric_limits<float>::max();
  right_right_lane_closest_obs_dist_back_ = std::numeric_limits<float>::max();

  if (frame->obstacles().empty()) {
    return;
  }

  ADEBUG << "obstacles size = "
         << cur_reference_line_info_->path_decision()->obstacles().Items().size();
  double ego_start_s =
      cur_reference_line_info_->trailer_sl_boundary_vailed()
          ? cur_reference_line_info_->trailer_sl_boundary().start_s()
          : cur_reference_line_info_->tractor_sl_boundary().start_s();
  double ego_end_s = cur_reference_line_info_->tractor_sl_boundary().end_s();
  int i = 0;
  ADEBUG << "ego start_s = " << ego_start_s;
  ADEBUG << "ego end_s = " << ego_end_s;
  left_lane_obstacles_.clear();
  right_lane_obstacles_.clear();
  std::pair<std::array<double, 3>, double> obs_state;
  for (const auto* iter : frame->obstacles()) {
    i++;
    if (iter->is_virtual() || iter->is_occ()) {
      continue;
    }
    // judge if obstacle is in current lane
    SLBoundary obstacle_sl_boundary_cur, obstacle_sl_boundary_left,
        obstacle_sl_boundary_right, obstacle_sl_boundary_left_left,
        obstacle_sl_boundary_right_right;
    Obstacle* obstacle_in_cur_ref =
        cur_reference_line_info_->path_decision()->Find(iter->id());
    if (obstacle_in_cur_ref) {
      obstacle_sl_boundary_cur = obstacle_in_cur_ref->sl_boundary();
    }
    Obstacle* obstacle_in_left_ref = nullptr;
    if (left_reference_line_info_) {
      obstacle_in_left_ref =
          left_reference_line_info_->path_decision()->Find(iter->id());
      if (obstacle_in_left_ref) {
        obstacle_sl_boundary_left = obstacle_in_left_ref->sl_boundary();
      }
    }
    Obstacle* obstacle_in_right_ref = nullptr;
    if (right_reference_line_info_) {
      obstacle_in_right_ref =
          right_reference_line_info_->path_decision()->Find(iter->id());
      if (obstacle_in_right_ref) {
        obstacle_sl_boundary_right = obstacle_in_right_ref->sl_boundary();
      }
    }
    Obstacle* obstacle_in_left_left_ref = nullptr;
    if (left_left_reference_line_info_) {
      obstacle_in_left_left_ref =
          left_left_reference_line_info_->path_decision()->Find(iter->id());
      if (obstacle_in_left_left_ref) {
        obstacle_sl_boundary_left_left =
            obstacle_in_left_left_ref->sl_boundary();
      }
    }
    Obstacle* obstacle_in_right_right_ref = nullptr;
    if (right_right_reference_line_info_) {
      obstacle_in_right_right_ref =
          right_right_reference_line_info_->path_decision()->Find(iter->id());
      if (obstacle_in_right_right_ref) {
        obstacle_sl_boundary_right_right =
            obstacle_in_right_right_ref->sl_boundary();
      }
    }

    pnc::SLPoint obstacle_sl;
    pnc::Vec2d obstacle_xy{iter->perception_obstacle().position().x(),
                           iter->perception_obstacle().position().y()};
    cur_reference_line_info_->reference_line().XYToSL(obstacle_xy,
                                                      &obstacle_sl);

    // double lateral_buffer_cur_lane = is_on_highway_ ? 0.0 : 0.5;
    // if (cur_reference_line_info_->reference_line().is_right_turn_lane()) {
    //   lateral_buffer_cur_lane = 1.5;
    // }
    double lateral_buffer_cur_lane = 1.5;
    if (obstacle_in_cur_ref &&
        cur_reference_line_info_->reference_line().IsOnLane(
            obstacle_sl_boundary_cur, lateral_buffer_cur_lane)) {
      UpdateDecisionObsIndex(
          i, truck_sl_, obstacle_sl, ego_start_s, ego_end_s,
          obstacle_sl_boundary_cur, &current_lane_closest_obs_dist_front_,
          &current_lane_closest_obs_dist_back_, &current_lane_front_obs_index_,
          &current_lane_back_obs_index_);
      ADEBUG << "obstacle id = " << iter->id() << " is in current lane";
      continue;
    }

    // Lambda: 判断静态障碍物是否可被跳过（基于横向运动时间和纵向位移）
    auto skip_front_static = [&](const Obstacle* obs,
                                 const SLBoundary& obs_sl_in_cur,
                                 LaneChangeDirection direction) -> bool {
      if (!obs->is_static()) return false;
      if (obs_sl_in_cur.end_s() <= ego_start_s) return false;

      constexpr double kLaneWidth = 3.8;
      constexpr double kLaneChangeTime = 6.0;
      constexpr double kLateralSpeed = kLaneWidth / kLaneChangeTime;  // ~0.633 m/s
      constexpr double kLatSafeBuffer = 0.5;  // 横向安全缓冲（米）
      constexpr double kLonSafeBuffer = 5.0;  // 纵向安全缓冲（米）

      double ego_speed = cur_reference_line_info_->truck_state().tractor_state().linear_velocity();
      double ego_start_l = cur_reference_line_info_->tractor_sl_boundary().start_l();
      double ego_end_l = cur_reference_line_info_->tractor_sl_boundary().end_l();
      if (cur_reference_line_info_->trailer_sl_boundary_vailed()) {
        ego_start_l = std::min(ego_start_l, cur_reference_line_info_->trailer_sl_boundary().start_l());
        ego_end_l = std::max(ego_end_l, cur_reference_line_info_->trailer_sl_boundary().end_l());
      }

      double lateral_gap = 0;
      if (direction == LaneChangeDirection::LEFT) {
        lateral_gap = obs_sl_in_cur.start_l() - ego_end_l - kLatSafeBuffer;
      } else if (direction == LaneChangeDirection::RIGHT) {
        lateral_gap = ego_start_l - obs_sl_in_cur.end_l() - kLatSafeBuffer;
      }
      if (lateral_gap <= 0) return false;
      double collision_time = lateral_gap / kLateralSpeed;
      double collision_distance = ego_speed * collision_time;
      bool should_skip = obs_sl_in_cur.end_s() + kLonSafeBuffer < ego_start_s + collision_distance;
      if (should_skip) {
        ADEBUG << "skip static obst id: " << obs->id()
               << ", lateral_gap: " << lateral_gap
               << ", collision_time: " << collision_time
               << ", collision_dist: " << collision_distance
               << ", obs_end_s: " << obs_sl_in_cur.end_s()
               << ", ego_start_s: " << ego_start_s;
      }
      return should_skip;
    };

    const double lateral_buffer = is_on_highway_ ? 0.3 : 0.5;
    if (left_reference_line_info_ && obstacle_in_left_ref && obstacle_in_cur_ref &&
        left_reference_line_info_->reference_line().IsOnLane(
            obstacle_sl_boundary_left, lateral_buffer) &&
        !skip_front_static(iter, obstacle_sl_boundary_cur, LaneChangeDirection::LEFT)) {
      left_lane_obs_indexes_.push_back(i - 1);
      UpdateDecisionObsIndex(
          i, truck_sl_, obstacle_sl, ego_start_s, ego_end_s,
          obstacle_sl_boundary_cur, &left_lane_closest_obs_dist_front_,
          &left_lane_closest_obs_dist_back_, &left_lane_front_obs_index_,
          &left_lane_back_obs_index_);
      std::array<double, 3> state = {obstacle_sl.s(),
                                     obstacle_in_left_ref->speed(),
                                     obstacle_in_left_ref->acceleration()};
      obs_state = std::make_pair(
          state, obstacle_in_left_ref->perception_obstacle().length());
      left_lane_obstacles_.push_back(obs_state);
    }

    if (right_reference_line_info_ && obstacle_in_right_ref && obstacle_in_cur_ref &&
        right_reference_line_info_->reference_line().IsOnLane(
            obstacle_sl_boundary_right, lateral_buffer) &&
        !skip_front_static(iter, obstacle_sl_boundary_cur, LaneChangeDirection::RIGHT)) {
      right_lane_obs_indexes_.push_back(i - 1);
      UpdateDecisionObsIndex(
          i, truck_sl_, obstacle_sl, ego_start_s, ego_end_s,
          obstacle_sl_boundary_cur, &right_lane_closest_obs_dist_front_,
          &right_lane_closest_obs_dist_back_, &right_lane_front_obs_index_,
          &right_lane_back_obs_index_);
      std::array<double, 3> state = {obstacle_sl.s(),
                                     obstacle_in_right_ref->speed(),
                                     obstacle_in_right_ref->acceleration()};
      obs_state = std::make_pair(
          state, obstacle_in_right_ref->perception_obstacle().length());
      right_lane_obstacles_.push_back(obs_state);
    }
    if (left_left_reference_line_info_ && obstacle_in_left_left_ref &&
        obstacle_in_cur_ref &&
        left_left_reference_line_info_->reference_line().IsOnLane(
            obstacle_sl_boundary_left_left, lateral_buffer)) {
      left_left_lane_obs_indexes_.push_back(i - 1);
      UpdateDecisionObsIndex(
          i, truck_sl_, obstacle_sl, ego_start_s, ego_end_s,
          obstacle_sl_boundary_cur, &left_left_lane_closest_obs_dist_front_,
          &left_left_lane_closest_obs_dist_back_,
          &left_left_lane_front_obs_index_, &left_left_lane_back_obs_index_);
    }
    if (right_right_reference_line_info_ && obstacle_in_right_right_ref &&
        obstacle_in_cur_ref &&
        right_right_reference_line_info_->reference_line().IsOnLane(
            obstacle_sl_boundary_right_right, lateral_buffer)) {
      right_right_lane_obs_indexes_.push_back(i - 1);
      UpdateDecisionObsIndex(i, truck_sl_, obstacle_sl, ego_start_s, ego_end_s,
                             obstacle_sl_boundary_cur,
                             &right_right_lane_closest_obs_dist_front_,
                             &right_right_lane_closest_obs_dist_back_,
                             &right_right_lane_front_obs_index_,
                             &right_right_lane_back_obs_index_);
    }
  }
  std::sort(left_lane_obstacles_.begin(), left_lane_obstacles_.end(),
            [](const std::pair<std::array<double, 3>, double>& left,
               const std::pair<std::array<double, 3>, double>& right) {
              return left.first[0] < right.first[0];
            });
  std::sort(right_lane_obstacles_.begin(), right_lane_obstacles_.end(),
            [](const std::pair<std::array<double, 3>, double>& left,
               const std::pair<std::array<double, 3>, double>& right) {
              return left.first[0] < right.first[0];
            });

  if (current_lane_front_obs_index_ >= 0) {
    const Obstacle* obs = frame->obstacles()[current_lane_front_obs_index_];
    if (obs) {
      pnc::SLPoint obstacle_sl;
      pnc::Vec2d obstacle_xy{obs->perception_obstacle().position().x(),
                             obs->perception_obstacle().position().y()};
      cur_reference_line_info_->reference_line().XYToSL(obstacle_xy,
                                                        &obstacle_sl);
      std::array<double, 3> state = {obstacle_sl.s(), obs->speed(),
                                     obs->acceleration()};
      ego_lane_front_closest_obs_ =
          std::make_pair(state, obs->perception_obstacle().length());
    }
  } else {
    std::array<double, 3> state = {0, 0, 0};
    ego_lane_front_closest_obs_ = std::make_pair(state, 0);
  }

  if (current_lane_front_obs_index_ >= 0) {
    ADEBUG
        << "front obstacle index = " << current_lane_front_obs_index_
        << ", id: "
        << (current_lane_front_obs_index_ >= 0
                ? (frame->obstacles()[current_lane_front_obs_index_]
                       ? frame->obstacles()[current_lane_front_obs_index_]->id()
                       : "none")
                : "none");
    ADEBUG << "distance between ego and nearest front obstacle = "
           << current_lane_closest_obs_dist_front_;
  }

  if (current_lane_back_obs_index_ >= 0) {
    ADEBUG
        << "back obstacle index = " << current_lane_back_obs_index_ << ", id: "
        << (current_lane_back_obs_index_ >= 0
                ? (frame->obstacles()[current_lane_back_obs_index_]
                       ? frame->obstacles()[current_lane_back_obs_index_]->id()
                       : "none")
                : "none");
    ADEBUG << "distance between ego and nearest back obstacle = "
           << current_lane_closest_obs_dist_back_;
  }

  if (left_lane_front_obs_index_ >= 0) {
    ADEBUG << "left front obstacle index = " << left_lane_front_obs_index_
           << ", id: "
           << (left_lane_front_obs_index_ >= 0
                   ? (frame->obstacles()[left_lane_front_obs_index_]
                          ? frame->obstacles()[left_lane_front_obs_index_]->id()
                          : "none")
                   : "none");
    ADEBUG << "distance between ego and nearest left front obstacle = "
           << left_lane_closest_obs_dist_front_;
  }
  if (left_lane_back_obs_index_ >= 0) {
    ADEBUG << "left back obstacle index = " << left_lane_back_obs_index_
           << ", id: "
           << (left_lane_back_obs_index_ >= 0
                   ? (frame->obstacles()[left_lane_back_obs_index_]
                          ? frame->obstacles()[left_lane_back_obs_index_]->id()
                          : "none")
                   : "none");
    ADEBUG << "distance between ego and nearest left back obstacle = "
           << left_lane_closest_obs_dist_back_;
  }

  if (right_lane_front_obs_index_ >= 0) {
    ADEBUG
        << "right front obstacle index = " << right_lane_front_obs_index_
        << ", id: "
        << (right_lane_front_obs_index_ >= 0
                ? (frame->obstacles()[right_lane_front_obs_index_]
                       ? frame->obstacles()[right_lane_front_obs_index_]->id()
                       : "none")
                : "none");
    ADEBUG << "distance between ego and nearest right front obstacle = "
           << right_lane_closest_obs_dist_front_;
  }

  if (right_lane_back_obs_index_ >= 0) {
    ADEBUG << "right back obstacle index = " << right_lane_back_obs_index_
           << ", id: "
           << (right_lane_back_obs_index_ >= 0
                   ? (frame->obstacles()[right_lane_back_obs_index_]
                          ? frame->obstacles()[right_lane_back_obs_index_]->id()
                          : "none")
                   : "none");
    ADEBUG << "distance between ego and nearest right back obstacle = "
           << right_lane_closest_obs_dist_back_;
  }

  if (left_left_lane_front_obs_index_ >= 0) {
    ADEBUG << "left left front obstacle index = "
           << left_left_lane_front_obs_index_ << ", id: "
           << (left_left_lane_front_obs_index_ >= 0
                   ? (frame->obstacles()[left_left_lane_front_obs_index_]
                          ? frame->obstacles()[left_left_lane_front_obs_index_]
                                ->id()
                          : "none")
                   : "none");
    ADEBUG << "distance between ego and nearest left left front obstacle = "
           << left_left_lane_closest_obs_dist_front_;
  }

  if (left_left_lane_back_obs_index_ >= 0) {
    ADEBUG << "left left back obstacle index = "
           << left_left_lane_back_obs_index_ << ", id: "
           << (left_left_lane_back_obs_index_ >= 0
                   ? (frame->obstacles()[left_left_lane_back_obs_index_]
                          ? frame->obstacles()[left_left_lane_back_obs_index_]
                                ->id()
                          : "none")
                   : "none");
    ADEBUG << "distance between ego and nearest left left back obstacle = "
           << left_left_lane_closest_obs_dist_back_;
  }

  if (right_right_lane_front_obs_index_ >= 0) {
    ADEBUG << "right right front obstacle index = "
           << right_right_lane_front_obs_index_ << ", id: "
           << (right_right_lane_front_obs_index_ >= 0
                   ? (frame->obstacles()[right_right_lane_front_obs_index_]
                          ? frame
                                ->obstacles()[right_right_lane_front_obs_index_]
                                ->id()
                          : "none")
                   : "none");

    ADEBUG << "distance between ego and nearest right right front obstacle = "
           << right_right_lane_closest_obs_dist_front_;
  }

  if (right_right_lane_back_obs_index_ >= 0) {
    ADEBUG << "right right back obstacle index = "
           << right_right_lane_back_obs_index_ << ", id: "
           << (right_right_lane_back_obs_index_ >= 0
                   ? (frame->obstacles()[right_right_lane_back_obs_index_]
                          ? frame->obstacles()[right_right_lane_back_obs_index_]
                                ->id()
                          : "none")
                   : "none");
    ADEBUG << "distance between ego and nearest right right back obstacle = "
           << right_right_lane_closest_obs_dist_back_;
  }
}

bool LaneDecider::UpdateDecisionObsIndex(
    const int index, const pnc::SLPoint& ego_sl_point,
    const pnc::SLPoint& obstacle_sl_point, 
    const double ego_start_s, const double ego_end_s, 
    const SLBoundary& obstacle_slboundary,
    float* const closest_obs_dist_front, float* const closest_obs_dist_back,
    int* const closest_obs_front_index, int* const closest_obs_back_index) {
  bool is_obstacle_front =
      (obstacle_sl_point.s() > ego_sl_point.s()) ? true : false;
  double distance = 0;

  if (is_obstacle_front) {
    distance = obstacle_slboundary.start_s() - ego_end_s;
    if (distance < *closest_obs_dist_front) {
      *closest_obs_dist_front = static_cast<float>(distance);
      *closest_obs_front_index = index - 1;
    }
  } else {
    distance = ego_start_s - obstacle_slboundary.end_s();
    if (distance < *closest_obs_dist_back) {
      *closest_obs_dist_back = static_cast<float>(distance);
      *closest_obs_back_index = index - 1;
    }
  }
  return true;
}

bool LaneDecider::CheckCurReferencelineShort(Frame* const frame,
                                             LaneChangeDirection* direction) {
  if (cur_reference_line_info_->reference_line().reference_points().empty()) {
    return false;
  }
  double cur_reference_line_length =
      cur_reference_line_info_->reference_line().reference_points().back().s() -
      cur_reference_line_info_->tractor_sl_boundary().end_s();
  ADEBUG << "cur_reference_line_length = " << cur_reference_line_length;
  bool allow_change_right = false;
  bool allow_change_left = false;
  if (cur_reference_line_length <
      config_.reference_line_short_for_lane_change_thr()) {
    if (right_reference_line_info_ &&
        !right_reference_line_info_->reference_line().is_emergency_lane()) {
      if (!right_reference_line_info_->reference_line().reference_points().empty() &&
          (right_reference_line_info_->reference_line().reference_points().back().s() -
               right_reference_line_info_->tractor_sl_boundary().end_s() >
           cur_reference_line_length + 10.0)) {
        ADEBUG << "right_reference_line_length = "
               << right_reference_line_info_->reference_line().reference_points().back().s() -
                      right_reference_line_info_->tractor_sl_boundary().end_s();
        if (!CheckRightLaneHasStaticObst(frame, 40.0)) {
          allow_change_right = true;
          ADEBUG << "enable reckless lane change due to ref line short";
          reckless_lane_change_ = true;
        }
      } else if (right_right_reference_line_info_ &&
                 !right_right_reference_line_info_->reference_line().reference_points().empty() 
                  && (right_right_reference_line_info_->reference_line()
                          .reference_points().back().s() -
                      right_right_reference_line_info_->tractor_sl_boundary().end_s() >
                  cur_reference_line_length + 10.0)) {
        if (!CheckRightLaneHasStaticObst(frame, 40.0)) {
          allow_change_right = true;
          ADEBUG << "enable reckless lane change due to ref line short";
          reckless_lane_change_ = true;
        }
      }
    } 
    if (is_left_lane_allowed_enter_ && left_reference_line_info_) {
      if (!left_reference_line_info_->reference_line().reference_points().empty() &&
          (left_reference_line_info_->reference_line().reference_points().back().s() -
               left_reference_line_info_->tractor_sl_boundary().end_s() >
           cur_reference_line_length + 10.0)) {
        ADEBUG << "left_reference_line_length = "
               << left_reference_line_info_->reference_line().reference_points().back().s() -
                      cur_reference_line_info_->tractor_sl_boundary().end_s();
        allow_change_left = true;
        ADEBUG << "enable reckless lane change due to ref line short";
        reckless_lane_change_ = true;
      } else if (left_left_reference_line_info_ &&
               !left_left_reference_line_info_->reference_line().reference_points()
                    .empty() && (left_left_reference_line_info_->reference_line().reference_points().back().s() -
                    left_left_reference_line_info_->tractor_sl_boundary().end_s() >
                cur_reference_line_length + 10.0)) {
        ADEBUG << "left_left_reference_line_length = "
             << left_left_reference_line_info_->reference_line().reference_points().back().s() -
                    cur_reference_line_info_->tractor_sl_boundary().end_s();
        allow_change_left = true;
        ADEBUG << "enable reckless lane change due to ref line short";
        reckless_lane_change_ = true;
      } else if (RoadTopologyHelper::Instance()->HasOverlap(left_reference_line_info_->reference_line().id())) {
        std::string left_id = left_reference_line_info_->reference_line().id();
        auto overlap_ids =  RoadTopologyHelper::Instance()->GetOverlapLaneIds(left_id);
        for (auto& overlap_id : overlap_ids) {
          auto overlap_type = RoadTopologyHelper::Instance()->OverlapType(left_id, overlap_id);
          if (overlap_type == OverlapInfo::Type::KMerge) {
            continue;
          }
          auto reference_line_infos = frame->GetReferenceLineInfos();
          std::list<std::shared_ptr<ReferenceLineInfo>>::iterator overlap_iter =
            std::find_if(reference_line_infos.begin(), reference_line_infos.end(),
                     [&](std::shared_ptr<planning::ReferenceLineInfo>& ref) {
                       return ref->reference_line().id() == overlap_id;
                     });
          if (overlap_iter != reference_line_infos.end() && 
              !(*overlap_iter)->reference_line().reference_points().empty() && 
              ((*overlap_iter)->reference_line().reference_points().back().s() - 
              (*overlap_iter)->tractor_sl_boundary().end_s() > cur_reference_line_length + 10.0)) {
            allow_change_left = true;
            ADEBUG << "enable reckless lane change due to ref line short";
            reckless_lane_change_ = true;
          }
        }
      } else if (left_left_reference_line_info_ && 
          RoadTopologyHelper::Instance()->HasOverlap(left_left_reference_line_info_->reference_line().id())) {
        std::string left_left_id = left_left_reference_line_info_->reference_line().id();
        auto overlap_ids =  RoadTopologyHelper::Instance()->GetOverlapLaneIds(left_left_id);
        for (auto& overlap_id : overlap_ids) {
          auto overlap_type = RoadTopologyHelper::Instance()->OverlapType(left_left_id, overlap_id);
          if (overlap_type == OverlapInfo::Type::KMerge) {
            continue;
          }
          auto reference_line_infos = frame->GetReferenceLineInfos();
          std::list<std::shared_ptr<ReferenceLineInfo>>::iterator overlap_iter =
            std::find_if(reference_line_infos.begin(), reference_line_infos.end(),
                     [&](std::shared_ptr<planning::ReferenceLineInfo>& ref) {
                       return ref->reference_line().id() == overlap_id;
                     });
          if (overlap_iter != reference_line_infos.end() && 
              !(*overlap_iter)->reference_line().reference_points().empty() && 
              ((*overlap_iter)->reference_line().reference_points().back().s() - 
              (*overlap_iter)->tractor_sl_boundary().end_s() > cur_reference_line_length + 10.0)) {
            allow_change_left = true;
            ADEBUG << "enable reckless lane change due to ref line short";
            reckless_lane_change_ = true;
          }
        }
      }
    } 
  }

  if (allow_change_right && allow_change_left) {
    *direction = LaneChangeDirection::RIGHT;
    ADEBUG << "change right for ref line short";
    return true;
  } else if (allow_change_right && !allow_change_left) {
    *direction = LaneChangeDirection::RIGHT;
    ADEBUG << "change right for ref line short";
    return true;
  } else if (!allow_change_right && allow_change_left) {
    *direction = LaneChangeDirection::LEFT;
    ADEBUG << "change left for ref line short";
    return true;
  } else {
    return false;
  }

  return false;
}

bool LaneDecider::CheckCurReferencelineShort() {
  if (cur_reference_line_info_->reference_line().reference_points().empty()) {
    return true;
  }
  double cur_reference_line_length =
      cur_reference_line_info_->reference_line().reference_points().back().s() -
      cur_reference_line_info_->tractor_sl_boundary().end_s();
  constexpr double kRefLineLengthThres = 30.0;
  if (cur_reference_line_length < kRefLineLengthThres) {
    return true;
  }
  return false;
}

bool LaneDecider::CheckCurrentLaneDeath(Frame* const frame,
                                        LaneChangeDirection* const direction) {
  const double length_threshold = 140.0;
  bool allow_change_right = false;
  bool allow_change_left = false;
  if (cur_reference_line_info_->reference_line().is_death_lane().first &&
      cur_reference_line_info_->reference_line().is_death_lane().second <
          length_threshold) {
    ADEBUG << "cur_reference_line is death lane, death length: "
           << cur_reference_line_info_->reference_line().is_death_lane().second;
    if (right_reference_line_info_ &&
        !right_reference_line_info_->reference_line().is_emergency_lane()) {
      if (!right_reference_line_info_->reference_line().is_death_lane().first ||
          right_reference_line_info_->reference_line().is_death_lane().second >
              cur_reference_line_info_->reference_line().is_death_lane().second + 10.0) {
        ADEBUG << "right_reference_line is NOT death lane, change right";
        if (!CheckRightLaneHasStaticObst(frame, 40.0)) {
          allow_change_right = true;
          ADEBUG << "enable reckless lane change due to lane dead";
          reckless_lane_change_ = true;
        }
      } else if (right_right_reference_line_info_ && 
                 (!right_right_reference_line_info_->reference_line()
                      .is_death_lane().first || right_right_reference_line_info_->reference_line()
                         .is_death_lane().second > cur_reference_line_info_->reference_line()
                         .is_death_lane().second + 10.0)) {
        ADEBUG << "right_right_reference_line is NOT death lane, change right";
        if (!CheckRightLaneHasStaticObst(frame, 40.0)) {
          allow_change_right = true;
          ADEBUG << "enable reckless lane change due to lane dead";
          reckless_lane_change_ = true;
        }
      }
    }
    if (is_left_lane_allowed_enter_ && left_reference_line_info_) {
      if (!left_reference_line_info_->reference_line().is_death_lane().first || 
        left_reference_line_info_->reference_line().is_death_lane().second >
              cur_reference_line_info_->reference_line().is_death_lane().second + 10.0) {
        ADEBUG << "left_reference_line is NOT death lane, change left";
        allow_change_left = true;
        ADEBUG << "enable reckless lane change due to lane dead";
        reckless_lane_change_ = true;
      } else if (left_left_reference_line_info_ && 
                 (!left_left_reference_line_info_->reference_line()
                      .is_death_lane().first || left_left_reference_line_info_->reference_line()
                         .is_death_lane().second > cur_reference_line_info_->reference_line()
                         .is_death_lane().second + 10.0)) {
        ADEBUG << "left_left_reference_line is NOT death lane, change left";
        allow_change_left = true;
        ADEBUG << "enable reckless lane change due to lane dead";
        reckless_lane_change_ = true;
      } else if (RoadTopologyHelper::Instance()->HasOverlap(left_reference_line_info_->reference_line().id())) {
        std::string left_id = left_reference_line_info_->reference_line().id();
        auto overlap_ids =  RoadTopologyHelper::Instance()->GetOverlapLaneIds(left_id);
        for (auto& overlap_id : overlap_ids) {
          auto overlap_type = RoadTopologyHelper::Instance()->OverlapType(left_id, overlap_id);
          if (overlap_type == OverlapInfo::Type::KMerge) {
            continue;
          }
          auto reference_line_infos = frame->GetReferenceLineInfos();
          std::list<std::shared_ptr<ReferenceLineInfo>>::iterator overlap_iter =
            std::find_if(reference_line_infos.begin(), reference_line_infos.end(),
                     [&](std::shared_ptr<planning::ReferenceLineInfo>& ref) {
                       return ref->reference_line().id() == overlap_id;
                     });
          if (overlap_iter != reference_line_infos.end() && 
              (!(*overlap_iter)->reference_line()
                      .is_death_lane().first || (*overlap_iter)->reference_line()
                         .is_death_lane().second > cur_reference_line_info_->reference_line()
                         .is_death_lane().second + 10.0)) {
            allow_change_left = true;
            ADEBUG << "enable reckless lane change due to ref line short";
            reckless_lane_change_ = true;
          }
        }
      } else if (left_left_reference_line_info_ && 
          RoadTopologyHelper::Instance()->HasOverlap(left_left_reference_line_info_->reference_line().id())) {
        std::string left_left_id = left_left_reference_line_info_->reference_line().id();
        auto overlap_ids =  RoadTopologyHelper::Instance()->GetOverlapLaneIds(left_left_id);
        for (auto& overlap_id : overlap_ids) {
          auto overlap_type = RoadTopologyHelper::Instance()->OverlapType(left_left_id, overlap_id);
          if (overlap_type == OverlapInfo::Type::KMerge) {
            continue;
          }
          auto reference_line_infos = frame->GetReferenceLineInfos();
          std::list<std::shared_ptr<ReferenceLineInfo>>::iterator overlap_iter =
            std::find_if(reference_line_infos.begin(), reference_line_infos.end(),
                     [&](std::shared_ptr<planning::ReferenceLineInfo>& ref) {
                       return ref->reference_line().id() == overlap_id;
                     });
          if (overlap_iter != reference_line_infos.end() && 
              (!(*overlap_iter)->reference_line()
                      .is_death_lane().first || (*overlap_iter)->reference_line()
                         .is_death_lane().second > cur_reference_line_info_->reference_line()
                         .is_death_lane().second + 10.0)) {
            allow_change_left = true;
            ADEBUG << "enable reckless lane change due to ref line short";
            reckless_lane_change_ = true;
          }
        }
      }
    }
  }

  if (allow_change_right && allow_change_left) {
    *direction = LaneChangeDirection::RIGHT;
    ADEBUG << "change right for lane death";
    return true;
  } else if (allow_change_right && !allow_change_left) {
    *direction = LaneChangeDirection::RIGHT;
    ADEBUG << "change right for lane death";
    return true;
  } else if (!allow_change_right && allow_change_left) {
    *direction = LaneChangeDirection::LEFT;
    ADEBUG << "change left for lane death";
    return true;
  } else {
    return false;
  }

  return false;
}

bool LaneDecider::CheckCurrentLaneEmergency(
    LaneChangeDirection* const direction) {
  if (internal_->planning_status().scenario_status().scenario_type() ==
          pnc::ScenarioType::LANE_FOLLOW &&
      cur_reference_line_info_->reference_line().is_emergency_lane()) {
    ADEBUG << "cur_reference_line is emergency lane";
    if (is_left_lane_allowed_enter_ && left_reference_line_info_ &&
        !left_reference_line_info_->reference_line().is_death_lane().first) {
      ADEBUG << "has a left_reference_line, change left";
      *direction = LaneChangeDirection::LEFT;
      ADEBUG << "enable reckless lane change due to on emergency lane";
      reckless_lane_change_ = true;
      return true;
    }
  }
  return false;
}

bool LaneDecider::IsJaywalkingPedestrian(const Obstacle* obst_ptr) {
  if (!obst_ptr || !cur_reference_line_info_) {
    return false;
  }
  constexpr double regular_speed_threshold = 0.5;
  if (obst_ptr->perception_obstacle().type() ==
      pnc::PerceptionObstacle::PEDESTRIAN) {
    auto ref_point =
        cur_reference_line_info_->reference_line().GetReferencePoint(
            obst_ptr->perception_obstacle().position().x(),
            obst_ptr->perception_obstacle().position().y());
    pnc::Vec2d obst_velocity_vec(
        obst_ptr->perception_obstacle().velocity().x(),
        obst_ptr->perception_obstacle().velocity().y());
    pnc::Vec2d ref_line_direction =
        pnc::Vec2d::CreateUnitVec2d(ref_point.theta());
    // ADEBUG << "obst heading: " << obst_ptr->perception_obstacle().heading()
    //        << ", ref_point.theta(): " << ref_point.theta()
    //        << ", v_x: " << obst_ptr->perception_obstacle().velocity().x()
    //        << ", v_y: " << obst_ptr->perception_obstacle().velocity().y();
    ref_line_direction.Normalize();
    double velocity_regular = ref_line_direction.CrossProd(obst_velocity_vec);
    ADEBUG << "pedestrian's speed: " << obst_ptr->speed()
           << ", regular speed: " << velocity_regular;
    if (std::fabs(velocity_regular) > regular_speed_threshold) {
      ADEBUG << "encounter a jaywalking pedestrian";
      return true;
    }
  }
  return false;
}

// If static obstacle exists in self lane, it is possible for lanechange
bool LaneDecider::CheckAheadObsIsStatic(
    Frame* const frame, LaneChangeDirection* const direction) {
  static uint64_t counter = 0;
  constexpr int max_front_obsts_num = 3;
  bool is_front_obst_blocking = false;
  if (current_lane_front_obs_index_ >= 0) {
    auto* obst_ptr = frame->obstacles()[current_lane_front_obs_index_];

    double ego_speed = cur_reference_line_info_->truck_state()
                               .tractor_state()
                               .linear_velocity();
    if (obst_ptr &&
        obst_ptr->speed() < config_.static_obstacle_speed_threshold() &&
        !IsJaywalkingPedestrian(obst_ptr) &&
        !IsObstacleNearStopLine(frame, obst_ptr)) {
      ADEBUG << "static obstacle speed = " << obst_ptr->speed();
      // double distance_thr = GetLaneChangeDistanceBySpeed(
      //     ego_speed, obst_ptr->speed());
      double distance_thr = ego_speed * config_.front_static_obst_time_thr();
      distance_thr = std::min(std::max(60.0, distance_thr), 200.0);
      if (cur_reference_line_info_->reference_line().is_right_turn_lane()) {
        distance_thr = 45.0;
      }
      ADEBUG << "static obstacle lane change distance: " << distance_thr;
      const double adjacent_lane_obst_check_thres = 2.0;
      double leading_distance =
          ego_speed * adjacent_lane_obst_check_thres + 10.0;
      // if (obst_ptr->speed() < config_.static_obstacle_speed_threshold() &&
      //     (current_lane_closest_obs_dist_front_ < distance_thr)) {
      if (current_lane_closest_obs_dist_front_ < distance_thr &&
          current_lane_closest_obs_dist_front_ > 3.0) {
        counter++;
      } else {
        counter = 0;
      }
      ADEBUG << "CheckAheadObsIsStatic, counter: " << counter;
      if (counter > config_.static_obs_speed_counter_thr()) {
        SLBoundary obst_sl_boundary;
        Obstacle* obstacle_in_cur_ref =
            cur_reference_line_info_->path_decision()->Find(obst_ptr->id());
        if (obstacle_in_cur_ref) {
          obst_sl_boundary = obstacle_in_cur_ref->sl_boundary();
        }
        if (obst_sl_boundary.end_l() > -0.8 &&
            obst_sl_boundary.start_l() < 0.8) {
          is_front_obst_blocking = true;
        }
        ADEBUG << "is_front_obst_blocking: " << is_front_obst_blocking;

        // for static obst, right lane change is preferred, and not consider
        // current lane order
        if (right_reference_line_info_ &&
            CheckLaneMerge(LaneChangeDirection::RIGHT) &&
            CheckRightLaneMergeEmergencyLane(frame) &&
            (!frame->has_emergency_lane() ||
             (frame->has_emergency_lane() &&
              ego_lane_order_ != pnc::LaneOrder::FIRST_LANE)) &&
            !CheckRightRightLaneHasStaticObst(
                frame, current_lane_closest_obs_dist_front_)) {
          if (right_lane_front_obs_index_ >= 0) {
            auto* obst_right_ptr =
                frame->obstacles()[right_lane_front_obs_index_];
            if (obst_right_ptr) {
              ADEBUG << "right front obstacle speed = "
                     << obst_right_ptr->speed();
              if (obst_right_ptr->speed() >
                  config_.static_obstacle_speed_threshold()) {
                bool has_right_static_obst = false;
                int num = 0;
                for (const auto& obs_i : right_lane_obstacles_) {
                  std::array<double, 3> state = obs_i.first;
                  if (state[0] < truck_sl_.s()) {
                    continue;
                  }
                  if (state[1] < config_.static_obstacle_speed_threshold() &&
                      state[0] < front_bumper_sl_.s() +
                                     current_lane_closest_obs_dist_front_ +
                                     leading_distance) {
                    ADEBUG << "static right front obst exists, speed: "
                           << state[1] << ", s: " << state[0];
                    has_right_static_obst = true;
                    break;
                  }
                  if (++num > max_front_obsts_num) {
                    break;
                  }
                }
                if (!has_right_static_obst) {
                  *direction = LaneChangeDirection::RIGHT;
                  return true;
                }
              }
              if (right_lane_closest_obs_dist_front_ >
                  current_lane_closest_obs_dist_front_ + leading_distance) {
                ADEBUG << "right front obstacle is in front of current front "
                          "obstacle";
                *direction = LaneChangeDirection::RIGHT;
                return true;
              }
            }
          } else {
            *direction = LaneChangeDirection::RIGHT;
            ADEBUG << "right lane not has front obstacle";
            return true;
          }
        }
        if (/*is_left_lane_allowed_enter_ &&*/
            left_reference_line_info_) {
          if (left_lane_front_obs_index_ >= 0) {
            auto* obst_left_ptr =
                frame->obstacles()[left_lane_front_obs_index_];
            if (obst_left_ptr) {
              ADEBUG << "left front obstacle speed = "
                     << obst_left_ptr->speed();
              if (obst_left_ptr->speed() >
                  config_.static_obstacle_speed_threshold()) {
                bool has_left_static_obst = false;
                int num = 0;
                for (const auto& obs_i : left_lane_obstacles_) {
                  std::array<double, 3> state = obs_i.first;
                  if (state[0] < truck_sl_.s()) {
                    continue;
                  }
                  if (state[1] < config_.static_obstacle_speed_threshold() &&
                      state[0] < front_bumper_sl_.s() +
                                     current_lane_closest_obs_dist_front_ +
                                     leading_distance) {
                    ADEBUG << "static left front obst exists, speed: "
                           << state[1] << ", s: " << state[0];
                    has_left_static_obst = true;
                    break;
                  }
                  if (++num > max_front_obsts_num) {
                    break;
                  }
                }
                if (!has_left_static_obst) {
                  *direction = LaneChangeDirection::LEFT;
                  if (counter > 20 && is_front_obst_blocking  &&
                      left_reference_line_info_->reference_line()
                              .travel_direction() ==
                          pnc::TravelDirection::IN_NEGATIVE_DIRECTION ) {
                    if (CheckAjacentOncomingLaneSafe(
                            ego_speed, current_lane_closest_obs_dist_front_,
                            left_lane_closest_obs_dist_front_, obst_left_ptr)) {
                      allow_use_negative_direction_lane_ = true;
                    }
                  }
                  return true;
                }
              }
              if (left_lane_closest_obs_dist_front_ >
                  current_lane_closest_obs_dist_front_ + leading_distance) {
                ADEBUG << "left front obstacle is in front of current front "
                          "obstacle";
                *direction = LaneChangeDirection::LEFT;
                if (counter > 20 && is_front_obst_blocking  &&
                    left_reference_line_info_->reference_line()
                            .travel_direction() ==
                        pnc::TravelDirection::IN_NEGATIVE_DIRECTION ) {
                  if (CheckAjacentOncomingLaneSafe(
                          ego_speed, current_lane_closest_obs_dist_front_,
                          left_lane_closest_obs_dist_front_, obst_left_ptr)) {
                    allow_use_negative_direction_lane_ = true;
                  }
                }
                return true;
              } else {
                if (left_left_reference_line_info_ &&
                    !left_left_reference_line_info_->reference_line()
                         .is_death_lane()
                         .first) {
                  if (left_left_lane_front_obs_index_ < 0) {
                    ADEBUG << "left left lane has no front obstacle";
                    *direction = LaneChangeDirection::LEFT;
                    return true;
                  } else {
                    ADEBUG << "left left lane has front obstacle";
                    auto* left_left_obst_ptr =
                        frame->obstacles()[left_left_lane_front_obs_index_];
                    if (left_left_obst_ptr &&
                        left_left_obst_ptr->speed() >=
                            config_.static_obstacle_speed_threshold()) {
                      ADEBUG << "left left lane has no front static obstacle";
                      *direction = LaneChangeDirection::LEFT;
                      return true;
                    }
                  }
                  if (cur_reference_line_info_->reference_line().lane_type() ==
                      pnc::LaneType::LAT_ON_RAMP) {
                    ADEBUG << "exit ramp, allow change left";
                    *direction = LaneChangeDirection::LEFT;
                    ignore_target_lane_front_obst_ = true;
                    return true;
                  }
                }
              }
              if (obst_left_ptr->id() == obst_ptr->id()) {
                pnc::SLPoint obst_sl_cur, obst_sl_left;
                pnc::Vec2d obst_xy{
                    obst_ptr->perception_obstacle().position().x(),
                    obst_ptr->perception_obstacle().position().y()};
                cur_reference_line_info_->reference_line().XYToSL(obst_xy,
                                                                  &obst_sl_cur);
                left_reference_line_info_->reference_line().XYToSL(
                    obst_xy, &obst_sl_left);
                if (RoadTopologyHelper::Instance()->IsOverlap(
                        cur_reference_line_info_->reference_line().id(),
                        left_reference_line_info_->reference_line().id()) &&
                    RoadTopologyHelper::Instance()->HasOverlap(
                        cur_reference_line_info_->reference_line().id(),
                        obst_sl_cur.s()) &&
                    RoadTopologyHelper::Instance()->HasOverlap(
                        left_reference_line_info_->reference_line().id(),
                        obst_sl_left.s())) {
                  if (left_left_reference_line_info_ &&
                      !left_left_reference_line_info_->reference_line()
                           .is_death_lane()
                           .first) {
                    if (left_left_lane_front_obs_index_ < 0) {
                      ADEBUG << "left left lane has no front obstacle";
                      *direction = LaneChangeDirection::LEFT;
                      return true;
                    } else {
                      ADEBUG << "left left lane has front obstacle";
                      auto* left_left_obst_ptr =
                          frame->obstacles()[left_left_lane_front_obs_index_];
                      if (left_left_obst_ptr &&
                          left_left_obst_ptr->speed() >=
                              config_.static_obstacle_speed_threshold()) {
                        ADEBUG << "left left lane has no front static obstacle";
                        *direction = LaneChangeDirection::LEFT;
                        return true;
                      }
                    }
                    if (cur_reference_line_info_->reference_line()
                            .lane_type() == pnc::LaneType::LAT_ON_RAMP) {
                      ADEBUG << "exit ramp, allow change left";
                      *direction = LaneChangeDirection::LEFT;
                      ignore_target_lane_front_obst_ = true;
                      return true;
                    }
                  }
                }
              }
            }
          } else {
            ADEBUG << "left lane not has front obstacle";
            *direction = LaneChangeDirection::LEFT;
            if (counter > 20 && is_front_obst_blocking  &&
                left_reference_line_info_->reference_line()
                        .travel_direction() ==
                    pnc::TravelDirection::IN_NEGATIVE_DIRECTION) {
              allow_use_negative_direction_lane_ = true;
            }
            return true;
          }
        }
        ADEBUG << "cannot change to right or left";
        return false;
      } else {
        return false;
      }
    } else {
      ADEBUG << "front obstacle is not static or near stop line. IGNORE!";
      allow_use_negative_direction_lane_ = false;
      counter = 0;
      return false;
    }
  } else {
    counter = 0;
    allow_use_negative_direction_lane_ = false;
    return false;
  }
  return false;
}

bool LaneDecider::CheckAheadObsSpeedIsLow(
    Frame* const frame, LaneChangeDirection* const direction) {
  const double ratio = config_.front_low_speed_obst_counter_ratio(); 
  double obstacle_v = 0;
  double ego_speed =
      cur_reference_line_info_->truck_state().tractor_state().linear_velocity();
  const double target_cruise_speed = cur_reference_line_info_->cruise_speed();
  double speed_limit_from_ref_line = 120.0 / 3.6;
  if (FLAGS_enable_map_speed_limit &&
      !cur_reference_line_info_->reference_line().GetSpeedLimitFromS(
          truck_sl_.s(), &speed_limit_from_ref_line)) {
    AERROR << "Error in get frenet points speed limit";
    return false;
  }
  double judge_speed = std::fmax(
      ego_speed, std::fmin(target_cruise_speed, speed_limit_from_ref_line));

  double front_low_speed_ratio_level_one =
      is_on_highway_ ? config_.front_low_speed_ratio_level_one().highway()
                          : config_.front_low_speed_ratio_level_one().city();
  double front_low_speed_ratio_level_two =
      is_on_highway_ ? config_.front_low_speed_ratio_level_two().highway()
                          : config_.front_low_speed_ratio_level_two().city();
  double front_low_speed_ratio_level_three =
      is_on_highway_
          ? config_.front_low_speed_ratio_level_three().highway()
          : config_.front_low_speed_ratio_level_three().city();
  int front_low_speed_level_one_counter_thr = static_cast<int>(
      is_on_highway_ ? config_.front_low_speed_level_one_counter_thr().highway()
                     : config_.front_low_speed_level_one_counter_thr().city());
  int front_low_speed_level_two_counter_thr = static_cast<int>(
      is_on_highway_ ? config_.front_low_speed_level_two_counter_thr().highway()
                     : config_.front_low_speed_level_two_counter_thr().city());
  int front_low_speed_level_three_counter_thr = static_cast<int>(
      is_on_highway_
          ? config_.front_low_speed_level_three_counter_thr().highway()
          : config_.front_low_speed_level_three_counter_thr().city());
  int obst_live_cycles = static_cast<int>(has_low_speed_obst_queue_.size());
  int obst_level_one_counter = 0;
  int obst_level_two_counter = 0;
  int obst_level_three_counter = 0;
  ADEBUG << "obst_live_cycles: " << obst_live_cycles;

  if (current_lane_front_obs_index_ >= 0) {
    auto* obst_ptr = frame->obstacles()[current_lane_front_obs_index_];
    if (obst_ptr) {
      if (obst_ptr->speed() < config_.static_obstacle_speed_threshold()) {
        has_low_speed_obst_queue_.clear();
        return false;
      }
      if (IsObstacleNearStopLine(frame, obst_ptr, 150.0)) {
        ADEBUG << "Front moving obstacle is near stop line. IGNORE!";
        has_low_speed_obst_queue_.clear();
        return false;
      }
      if (IsJaywalkingPedestrian(obst_ptr)) {
        ADEBUG << "Front moving obstacle is a jaywalking pedestrian. IGNORE!";
        has_low_speed_obst_queue_.clear();
        return false;
      }
      obstacle_v = obst_ptr->speed();
      ADEBUG << "front obstacle speed: " << obstacle_v
             << " judge_speed: " << judge_speed
             << " crusing speed: " << target_cruise_speed
             << " speed_limit_from_ref_line: " << speed_limit_from_ref_line
             << " ego speed: " << ego_speed;
      // double distance_thr =
      //     GetLaneChangeDistanceBySpeed(ego_speed, obst_ptr->speed());
      double distance_thr = config_.front_low_speed_obst_dis_thr();
      ADEBUG << "dynamic obstacle lane change distance: " << distance_thr;

      if (current_lane_closest_obs_dist_front_ > distance_thr) {
        has_low_speed_obst_queue_.push_back(0);
      } else {
        if (obst_ptr->speed() < judge_speed * front_low_speed_ratio_level_three) {
          has_low_speed_obst_queue_.push_back(3);
        } else if (obst_ptr->speed() < judge_speed * front_low_speed_ratio_level_two) {
          has_low_speed_obst_queue_.push_back(2);
        } else if (obst_ptr->speed() < judge_speed * front_low_speed_ratio_level_one) {
          has_low_speed_obst_queue_.push_back(1);
        } else {
          has_low_speed_obst_queue_.push_back(0);
        }
      }
      if (has_low_speed_obst_queue_.size() >
          front_low_speed_level_one_counter_thr) {
        has_low_speed_obst_queue_.pop_front();
      }
      obst_live_cycles = static_cast<int>(has_low_speed_obst_queue_.size());
      if (obst_ptr->speed() < judge_speed * front_low_speed_ratio_level_three) {
        if (obst_live_cycles >= front_low_speed_level_three_counter_thr) {
          obst_level_three_counter = static_cast<int>(
              std::count_if(has_low_speed_obst_queue_.end() -
                                front_low_speed_level_three_counter_thr,
                            has_low_speed_obst_queue_.end(), [](uint8_t value) {
                              return value == 3 || value == 2 || value == 1;
                            }));
        }
      } else if (obst_ptr->speed() <
                 judge_speed * front_low_speed_ratio_level_two) {
        if (obst_live_cycles >= front_low_speed_level_two_counter_thr) {
          obst_level_two_counter = static_cast<int>(std::count_if(
              has_low_speed_obst_queue_.end() -
                  front_low_speed_level_two_counter_thr,
              has_low_speed_obst_queue_.end(),
              [](uint8_t value) { return value == 2 || value == 1; }));
        }
      } else if (obst_ptr->speed() <
                 judge_speed * front_low_speed_ratio_level_one) {
        if (obst_live_cycles >= front_low_speed_level_one_counter_thr) {
          obst_level_one_counter = static_cast<int>(
              std::count(has_low_speed_obst_queue_.end() -
                             front_low_speed_level_one_counter_thr,
                         has_low_speed_obst_queue_.end(), 1));
        }
      }
    } else {
      has_low_speed_obst_queue_.clear();
      AERROR << "cannot find front obstacle";
    }
  } else {
    has_low_speed_obst_queue_.clear();
    AWARN << "front obstacle is not existed";
    return false;
  }
  ADEBUG << "obst_live_cycles: " << obst_live_cycles
         << ", level 1: " << obst_level_one_counter
         << ", level 2: " << obst_level_two_counter
         << ", level 3: " << obst_level_three_counter;

  if (obst_level_one_counter >= front_low_speed_level_one_counter_thr * ratio ||
      obst_level_two_counter >= front_low_speed_level_two_counter_thr * ratio ||
      obst_level_three_counter >= front_low_speed_level_three_counter_thr * ratio) {
    JudgeTrafficEfficiencyToFrontObstSpeed(obstacle_v, frame, direction);
    if (LaneChangeDirection::FORWARD != *direction) {
      return true;
    } else {
      return false;
    }
  }
  return false;
}

bool LaneDecider::CheckCurrentLaneBackSpace(
    const Frame& frame, const int closest_obs_back_index,
    const double closest_obs_dist_back) {
  if (internal_->planning_status().lane_change_status().status() ==
      LaneChangeStatus::LANE_CHANGE) {
    return true;
  }
  if (cur_reference_line_info_->reference_line().travel_direction() ==
      pnc::TravelDirection::IN_NEGATIVE_DIRECTION) {
    return true;
  }
  const double min_safe_dist = is_on_highway_
                                   ? config_.space_min_safe_dist().highway()
                                   : config_.space_min_safe_dist().city();
  const double predicted_time = config_.space_predicted_time_lane_change();
  const double time_headway =
      is_on_highway_ ? config_.space_time_headway_lane_change().highway()
                     : config_.space_time_headway_lane_change().city();
  double prepare_remain_time =
      is_on_highway_ ? config_.lane_change_prepare_keep_time().highway()
                     : config_.lane_change_prepare_keep_time().city();
  if (internal_->planning_status().lane_change_status().status() ==
      LaneChangeStatus::LANE_CHANGE_PREPARE) {
    prepare_remain_time =
        prepare_remain_time -
        (current_time_ -
         internal_->planning_status().lane_change_status().timestamp());
    prepare_remain_time = std::max(0.0, prepare_remain_time);
  }

  ADEBUG << "on current lane, distance between ego and nearest back obstacle: "
         << closest_obs_dist_back;

  if (closest_obs_back_index >= 0) {
    double ego_speed = frame.truck_state().tractor_state().linear_velocity();
    const Obstacle* back_obstacle_ptr =
        frame.obstacles()[closest_obs_back_index];
    if (!back_obstacle_ptr) {
      return false;
    }
    double judge_speed =
        std::max(0.0, std::min(ego_speed, back_obstacle_ptr->speed()));
    ADEBUG << "ego speed: " << ego_speed
           << ", back obst speed: " << back_obstacle_ptr->speed()
           << ", judge_speed: " << judge_speed;
    if (back_obstacle_ptr->speed() <=
        ego_speed * config_.back_obst_overtake_speed_ratio()) {
      ADEBUG << "back obst speed is less than "
             << config_.back_obst_overtake_speed_ratio()
             << " times of ego speed";
      return true;
    }
    double speed_diff = ego_speed - back_obstacle_ptr->speed();
    double distance_threshold = judge_speed * time_headway + min_safe_dist -
                                speed_diff * predicted_time;
    double distance_threshold_prepare_over =
        judge_speed * time_headway + min_safe_dist -
        speed_diff * predicted_time - speed_diff * prepare_remain_time;
    distance_threshold = std::max(distance_threshold, min_safe_dist);
    distance_threshold_prepare_over =
        std::max(distance_threshold_prepare_over, min_safe_dist);
    ADEBUG << "back distance_threshold: " << distance_threshold
           << ", distance_threshold_prepare_over: "
           << distance_threshold_prepare_over;
    if (closest_obs_dist_back < min_safe_dist ||
        closest_obs_dist_back < distance_threshold) {
      ADEBUG << "closest_obs_dist_back: " << closest_obs_dist_back
             << " is smaller than distance_threshold";
      return false;
    }
    if (closest_obs_dist_back < distance_threshold_prepare_over) {
      ADEBUG << "closest_obs_dist_back: " << closest_obs_dist_back
             << " is smaller than distance_threshold_prepare_over";
      return false;
    }
  }
  return true;
}

// Judge if it has enough space for lanechange in adjacent lane.
bool LaneDecider::CheckNearLaneFrontAndBackSpace(
    const Frame& frame, const int closest_obs_front_index,
    const int closest_obs_back_index, const double closest_obs_dist_front,
    const double closest_obs_dist_back) {
  const double min_safe_dist = is_on_highway_
                                   ? config_.space_min_safe_dist().highway()
                                   : config_.space_min_safe_dist().city();
  double predicted_time = 0.0;
  double dist_buffer = 0.0;
  double time_headway = 0.0;
  if (internal_->planning_status().lane_change_status().status() ==
      LaneChangeStatus::LANE_CHANGE) {
    predicted_time = config_.space_predicted_time_lane_change();
    dist_buffer = -config_.space_hysteresis_buffer();
    time_headway = is_on_highway_
                       ? config_.space_time_headway_lane_change().highway()
                       : config_.space_time_headway_lane_change().city();
  } else {
    predicted_time = config_.space_predicted_time_prepare();
    dist_buffer = config_.space_hysteresis_buffer();
    time_headway = is_on_highway_
                       ? config_.space_time_headway_prepare().highway()
                       : config_.space_time_headway_prepare().city();
  }

  double prepare_remain_time =
      is_on_highway_ ? config_.lane_change_prepare_keep_time().highway()
                     : config_.lane_change_prepare_keep_time().city();
  bool ignore_static_obst = false;
  if (internal_->planning_status().lane_change_status().status() ==
      LaneChangeStatus::LANE_CHANGE) {
    prepare_remain_time = 0.0;
    ignore_static_obst = true;
    double lane_change_duration =  current_time_ -
         internal_->planning_status().lane_change_status().timestamp();
    lane_change_duration =
        std::max(0.0, std::min(predicted_time, lane_change_duration));
    predicted_time = predicted_time - lane_change_duration;
    ADEBUG << "lane_change_duration: " << lane_change_duration
           << ", predicted_time: " << predicted_time;
  } else if (internal_->planning_status().lane_change_status().status() ==
             LaneChangeStatus::LANE_CHANGE_PREPARE) {
    prepare_remain_time =
        prepare_remain_time -
        (current_time_ -
         internal_->planning_status().lane_change_status().timestamp());
    prepare_remain_time = std::max(0.0, prepare_remain_time);
    predicted_time = predicted_time + prepare_remain_time;
    ADEBUG << "prepare_remain_time: " << prepare_remain_time
           << ", predicted_time: " << predicted_time;
  }

  ADEBUG << "on target lane, distance between ego and nearest front obstacle: "
         << closest_obs_dist_front;
  ADEBUG << "on target lane, distance between ego and nearest back obstacle: "
         << closest_obs_dist_back;
  
  bool back_space_safe = true;
  if (closest_obs_back_index >= 0) {
    double ego_speed = frame.truck_state().tractor_state().linear_velocity();
    const Obstacle* back_obstacle_ptr =
        frame.obstacles()[closest_obs_back_index];
    if (!back_obstacle_ptr) {
      ADEBUG << "cannot find back obstacle";
      return false;
    }
    if (!back_obstacle_ptr->is_static() || !ignore_static_obst) {
      double judge_speed =
          std::max(0.0, std::min(ego_speed, back_obstacle_ptr->speed()));
      ADEBUG << "ego speed: " << ego_speed
             << ", back obst speed: " << back_obstacle_ptr->speed()
             << ", judge_speed: " << judge_speed;
      double speed_diff = ego_speed - back_obstacle_ptr->speed();
      double distance_threshold = judge_speed * time_headway + min_safe_dist -
                                  speed_diff * predicted_time;
      ADEBUG << "distance_threshold = " << judge_speed << " * " << time_headway << " + " << min_safe_dist
             << " - " << speed_diff << " * " << predicted_time;
      double distance_threshold_prepare_over =
          judge_speed * time_headway + min_safe_dist -
          speed_diff * predicted_time - speed_diff * prepare_remain_time;
      ADEBUG << "distance_threshold_prepare_over = " << judge_speed << " * " << time_headway << " + " << min_safe_dist
             << " - " << speed_diff << " * " << predicted_time
             << " - " << speed_diff << " * " << prepare_remain_time;
      distance_threshold =
          std::max(distance_threshold, min_safe_dist) + dist_buffer;
      ADEBUG << "back distance_threshold: " << distance_threshold
             << ", min_safe_dist: " << min_safe_dist
             << ", dist_buffer: " << dist_buffer;
      distance_threshold_prepare_over =
          std::max(distance_threshold_prepare_over, min_safe_dist) +
          dist_buffer;
      ADEBUG << "back distance_threshold_prepare_over: "
             << distance_threshold_prepare_over
             << ", min_safe_dist: " << min_safe_dist
             << ", dist_buffer: " << dist_buffer;
      ADEBUG << "back distance_threshold: " << distance_threshold
             << ", distance_threshold_prepare_over: "
             << distance_threshold_prepare_over;
      double back_dist_buffer = 0.0;
      if (back_obstacle_ptr->is_static()) {
        double ego_start_s =
            cur_reference_line_info_->trailer_sl_boundary_vailed()
                ? cur_reference_line_info_->trailer_sl_boundary().start_s()
                : cur_reference_line_info_->tractor_sl_boundary().start_s();
        back_dist_buffer =
            cur_reference_line_info_->tractor_sl_boundary().end_s() -
            ego_start_s;
      } else {
        back_dist_buffer =
            cur_reference_line_info_->trailer_sl_boundary_vailed() ? 3.0 : 0.0;
      }
      if (closest_obs_dist_back < min_safe_dist - back_dist_buffer ||
          closest_obs_dist_back < distance_threshold - back_dist_buffer) {
        ADEBUG << "closest_obs_dist_back: " << closest_obs_dist_back
               << " is smaller than distance_threshold";
        back_space_safe = false;
      }
      if (closest_obs_dist_back <
          distance_threshold_prepare_over - back_dist_buffer) {
        ADEBUG << "closest_obs_dist_back: " << closest_obs_dist_back
               << " is smaller than distance_threshold_prepare_over";
        back_space_safe = false;
      }
    }
  }
  
  bool front_space_safe = true;
  if (closest_obs_front_index >= 0) {
    double ego_speed = frame.truck_state().tractor_state().linear_velocity();
    const Obstacle* front_obstacle_ptr =
        frame.obstacles()[closest_obs_front_index];
    if (!front_obstacle_ptr) {
      ADEBUG << "cannot find front obstacle";
      return false;
    }
    if (!front_obstacle_ptr->is_static() || !ignore_static_obst) {
      double judge_speed =
          std::max(0.0, std::min(ego_speed, front_obstacle_ptr->speed()));
      ADEBUG << "ego speed: " << ego_speed
             << ", front obst speed: " << front_obstacle_ptr->speed()
             << ", judge_speed: " << judge_speed;
      double speed_diff = front_obstacle_ptr->speed() - ego_speed;
      double distance_threshold = judge_speed * time_headway + min_safe_dist -
                                  speed_diff * predicted_time;
      ADEBUG << "distance_threshold = " << judge_speed << " * " << time_headway << " + " << min_safe_dist
             << " - " << speed_diff << " * " << predicted_time;
      double distance_threshold_prepare_over =
          judge_speed * time_headway + min_safe_dist -
          speed_diff * predicted_time - speed_diff * prepare_remain_time;
      ADEBUG << "distance_threshold_prepare_over = " << judge_speed << " * " << time_headway << " + " << min_safe_dist
             << " - " << speed_diff << " * " << predicted_time
             << " - " << speed_diff << " * " << prepare_remain_time;
      distance_threshold =
          std::max(distance_threshold, min_safe_dist) + dist_buffer;
      ADEBUG << "front distance_threshold: " << distance_threshold
             << ", min_safe_dist: " << min_safe_dist
             << ", dist_buffer: " << dist_buffer;
      distance_threshold_prepare_over =
          std::max(distance_threshold_prepare_over, min_safe_dist) +
          dist_buffer;
      ADEBUG << "front distance_threshold_prepare_over: "
             << distance_threshold_prepare_over
             << ", min_safe_dist: " << min_safe_dist
             << ", dist_buffer: " << dist_buffer;
      ADEBUG << "front distance_threshold: " << distance_threshold
             << ", distance_threshold_prepare_over: "
             << distance_threshold_prepare_over;
      ADEBUG << "ignore_target_lane_front_obst_: "
             << ignore_target_lane_front_obst_;
      if (!ignore_target_lane_front_obst_ &&
          (closest_obs_dist_front < min_safe_dist ||
           closest_obs_dist_front < distance_threshold)) {
        ADEBUG << "closest_obs_dist_front: " << closest_obs_dist_front
               << " is smaller than distance_threshold";
        front_space_safe = false;
      }
      if (!ignore_target_lane_front_obst_ &&
          closest_obs_dist_front < distance_threshold_prepare_over) {
        ADEBUG << "closest_obs_dist_front: " << closest_obs_dist_front
               << " is smaller than distance_threshold_prepare_over";
        front_space_safe = false;
      }
    }
  }
  ADEBUG << "front_space_safe: " << front_space_safe
         << ", back_space_safe: " << back_space_safe;

  if (allow_use_negative_direction_lane_ &&
      pre_desision_direction_ == LaneChangeDirection::LEFT) {
    ADEBUG << "allow use negative direction lane, skip left front space check";
    return back_space_safe;
  }
  if (cur_reference_line_info_ != nullptr &&
      cur_reference_line_info_->reference_line().travel_direction() ==
          pnc::TravelDirection::IN_NEGATIVE_DIRECTION &&
      pre_desision_direction_ == LaneChangeDirection::RIGHT) {
    ADEBUG
        << "current lane is in negative direction, skip right back space check";
    return front_space_safe;
  }

  return back_space_safe && front_space_safe;
}

bool LaneDecider::CheckLateralSpaceByCurRefLine() {
  if (cur_reference_line_info_ == nullptr) {
    return true;
  }
  if (pre_desision_direction_ == LaneChangeDirection::FORWARD) {
    return true;
  }
  const auto obstacles_on_cur_lane =
      cur_reference_line_info_->path_decision()->obstacles().Items();

  double lon_buffer = 3.0;
  double ego_front_end_s =
      cur_reference_line_info_->tractor_sl_boundary().end_s() + lon_buffer;
  double ego_back_end_s =
      cur_reference_line_info_->tractor_sl_boundary().start_s() - lon_buffer;
  double ego_start_l = cur_reference_line_info_->tractor_sl_boundary().start_l();
  double ego_end_l = cur_reference_line_info_->tractor_sl_boundary().end_l();

  if (cur_reference_line_info_->trailer_sl_boundary_vailed()) {
    ego_start_l = std::min(
        ego_start_l, cur_reference_line_info_->trailer_sl_boundary().start_l());
    ego_end_l = std::max(
        ego_end_l, cur_reference_line_info_->trailer_sl_boundary().end_l());
    ego_back_end_s = cur_reference_line_info_->trailer_sl_boundary().start_s();
  }

  double lateral_buffer = 2.0;
  bool is_safe = true;
  for (const auto obstacle : obstacles_on_cur_lane) {
    if (obstacle->is_occ()) {
      continue;
    }
    SLBoundary obst_sl_boundary = obstacle->sl_boundary();
    if (obstacle->is_static()) {
      ego_back_end_s = cur_reference_line_info_->tractor_sl_boundary().start_s();
    }
    if (obst_sl_boundary.start_s() > ego_front_end_s ||
        obst_sl_boundary.end_s() < ego_back_end_s) {
      continue;
    }
    if (pre_desision_direction_ == LaneChangeDirection::LEFT) {
      if (obst_sl_boundary.end_l() > ego_end_l &&
          obst_sl_boundary.start_l() < ego_end_l + lateral_buffer) {
        is_safe = false;
        ADEBUG << "left obstacle exists, not safe, obst id: " << obstacle->id();
        break;
      }
    }
    if (pre_desision_direction_ == LaneChangeDirection::RIGHT) {
      if (obst_sl_boundary.start_l() < ego_start_l &&
          obst_sl_boundary.end_l() > ego_start_l - lateral_buffer) {
        is_safe = false;
        ADEBUG << "right obstacle exists, not safe, obst id: " << obstacle->id();
        break;
      }
    }
  }
  return is_safe;
}

bool LaneDecider::CheckLateralSpaceByCurRefLine(std::string direction) {
  if (cur_reference_line_info_ == nullptr) {
    return true;
  }
  if (direction.empty()) {
    return true;
  }
  const auto obstacles_on_cur_lane =
      cur_reference_line_info_->path_decision()->obstacles().Items();

  double lon_buffer = 5.0;
  double ego_front_end_s =
      cur_reference_line_info_->tractor_sl_boundary().end_s() + lon_buffer;
  double ego_back_end_s =
      cur_reference_line_info_->tractor_sl_boundary().start_s() - lon_buffer;
  double ego_start_l =
      cur_reference_line_info_->tractor_sl_boundary().start_l();
  double ego_end_l = cur_reference_line_info_->tractor_sl_boundary().end_l();

  if (cur_reference_line_info_->trailer_sl_boundary_vailed()) {
    ego_start_l = std::min(
        ego_start_l, cur_reference_line_info_->trailer_sl_boundary().start_l());
    ego_end_l = std::max(
        ego_end_l, cur_reference_line_info_->trailer_sl_boundary().end_l());
    ego_back_end_s =
        cur_reference_line_info_->trailer_sl_boundary().start_s() - lon_buffer;
  }

  double lateral_buffer = 2.5;
  bool is_safe = true;
  for (const auto obstacle : obstacles_on_cur_lane) {
    if (obstacle->is_occ()) {
      continue;
    }
    SLBoundary obst_sl_boundary = obstacle->sl_boundary();
    if (obstacle->is_static()) {
      ego_back_end_s =
          cur_reference_line_info_->tractor_sl_boundary().start_s();
    }
    if (obst_sl_boundary.start_s() > ego_front_end_s ||
        obst_sl_boundary.end_s() < ego_back_end_s) {
      continue;
    }
    if (direction == "left") {
      if (obst_sl_boundary.end_l() > ego_end_l &&
          obst_sl_boundary.start_l() < ego_end_l + lateral_buffer) {
        is_safe = false;
        ADEBUG << "left obstacle exists, not safe, obst id: " << obstacle->id();
        break;
      }
    }
    if (direction == "right") {
      if (obst_sl_boundary.start_l() < ego_start_l &&
          obst_sl_boundary.end_l() > ego_start_l - lateral_buffer) {
        is_safe = false;
        ADEBUG << "right obstacle exists, not safe, obst id: " << obstacle->id();
        break;
      }
    }
  }
  return is_safe;
}

bool LaneDecider::CheckFollowLeaderTrajSafety(Frame* const frame) {
  if (cur_reference_line_info_ == nullptr) {
    return true;
  }

  const auto& leader_reference_line_info =
      frame->GetPlatoonLeaderReferenceLineInfo();
  if (leader_reference_line_info == nullptr) {
    return false;
  }
  const auto obstacles =
      leader_reference_line_info->path_decision()->obstacles().Items();

  double ego_speed = frame->planning_start_point().v();

  pnc::SLPoint truck_sl;
  leader_reference_line_info->reference_line().XYToSL(plannig_start_point_,
                                                      &truck_sl);

  double init_s = truck_sl.s();
  constexpr double dt = 0.2;
  constexpr double horizon = 4.0;
  constexpr double length_extend = 4.0;
  constexpr double width_extend = 2.0;
  constexpr double on_leader_traj_l_thres = 1.5;

  const bool ego_on_leader_traj =
      std::fabs(truck_sl.l()) < on_leader_traj_l_thres;
  ADEBUG << "ego l on leader traj: " << truck_sl.l()
         << ", ego_on_leader_traj: " << ego_on_leader_traj;

  std::vector<std::string> valid_obst_ids;
  for (const auto obstacle : obstacles) {
    if (obstacle->is_lead_vehicle()) {
      continue;
    }
    SLBoundary obstacle_sl_boundary;
    Obstacle* obstacle_in_leader_ref =
        leader_reference_line_info->path_decision()->Find(obstacle->id());
    if (obstacle_in_leader_ref) {
      obstacle_sl_boundary = obstacle_in_leader_ref->sl_boundary();
      if (ego_on_leader_traj &&
          leader_reference_line_info->reference_line().IsOnLane(
              obstacle_sl_boundary, 1.5)) {
        continue;
      }
      if (obstacle_sl_boundary.start_l() > 5.0 ||
          obstacle_sl_boundary.end_l() < -5.0) {
        continue;
      }
      if (obstacle_sl_boundary.start_s() > init_s + 30.0 ||
          obstacle_sl_boundary.end_s() < init_s - 50.0) {
        continue;
      }
    }
    valid_obst_ids.push_back(obstacle->id());
  }

  for (double t = 0.0; t < horizon; t += dt) {
    double cur_s = init_s + ego_speed * t;
    pnc::PathPoint ego_pt =
        leader_reference_line_info->reference_line().GetReferencePoint(cur_s);
    pnc::Box2d ego_box = pnc::TruckStateProvider::is_trailer_jointed()
                             ? pnc::TruckHelper::TractorTrailerBox(ego_pt)
                             : pnc::TruckHelper::TractorBox(ego_pt);
    for (const auto obstacle : obstacles) {
      if (obstacle->is_static() || obstacle->is_occ()) {
        continue;
      }
      if (std::find(valid_obst_ids.begin(), valid_obst_ids.end(),
                    obstacle->id()) == valid_obst_ids.end()) {
        continue;
      }
      pnc::Box2d obst_box = obstacle->GetBoundingBoxAtTime(t);
      obst_box.Extend(length_extend, width_extend);
      if (ego_box.IsOverlap(obst_box)) {
        ADEBUG << "not safe at time " << t << ", obst id: " << obstacle->id();
        return false;
      }
    }
  }
  return true;
}

bool LaneDecider::PreDecisionForPullOver(LaneChangeDirection* const direction) {
  const auto& emergency_pull_over_status =
      internal_->planning_status().emergency_pull_over_status();
  if (internal_->planning_status().scenario_status().stage_type() ==
          pnc::StageType::EMERGENCY_PULL_OVER_LANE_CHANGE &&
      emergency_pull_over_status.lane_change_right() &&
      /*ego_lane_order_ != pnc::LaneOrder::FIRST_LANE &&*/
      right_reference_line_info_ &&
      !right_reference_line_info_->reference_line().is_emergency_lane() &&
      CheckRightLaneHasStaticObst(60.0)) {
    *direction = LaneChangeDirection::RIGHT;
    reckless_lane_change_ = true;
    ADEBUG << "Emergency pull over, need to change lane";
    ADEBUG << "enable reckless lane change due to emergency pull over";
    return true;
  }
  return false;
}

bool LaneDecider::PreLaneChangeDesision(
    Frame* const frame, LaneChangeDirection* const direction) {
  if (PreDecisionForPullOver(direction)) {
    change_direction_ = LaneChangeDirection::RIGHT;
    return true;
  }

  if (!config_.enable_lane_change()) {
    return false;
  }

  if (config_.enable_lane_change_ego_speed() && !CheckEgoSpeedSatisfied()) {
    return false;
  }

  // if (CheckNearDestination(frame)) {
  //   ADEBUG << "near destination, can't lane change";
  //   return false;
  // }
  
  // trick
  if (!cur_reference_line_info_->reference_line().is_death_lane().first &&
      cur_reference_line_info_->reference_line().lane_type() ==
          pnc::LaneType::LAT_RIGHT_TURN_LANE) {
    ADEBUG << "set reckless_lane_change_ false to avoid change left at right "
              "turn lane";
    reckless_lane_change_ = false;
  }

  if (config_.enable_lane_change_traffic_light() &&
      CheckLaneChangeForTrafficLight(frame, direction)) {
    ADEBUG << "cur lane has red light, need to lane change, direction is "
           << static_cast<int>(*direction);
    return true;
  }

  if (config_.enable_lane_change_reference_line_short() && !is_on_highway_ &&
      CheckCurReferencelineShort(frame, direction)) {
    ADEBUG << "Cur reference_line is short, need to change lane,direction is = "
           << static_cast<int>(*direction);
    return true;
  }

  if (config_.enable_lane_change_away_death_lane() &&
      CheckCurrentLaneDeath(frame, direction)) {
    ADEBUG << "Cur reference_line is death lane, need to change lane, "
              "direction is = "
           << static_cast<int>(*direction);
    return true;
  }

  if (config_.enable_lane_change_away_emergency_lane() &&
      CheckCurrentLaneEmergency(direction)) {
    ADEBUG << "Cur reference_line is emergency lane, need to change lane, "
              "direction is = "
           << static_cast<int>(*direction);
    return true;
  }

  if (config_.enable_lane_change_static_obstacle() &&
      (CheckAheadObsIsStatic(frame, direction))) {
    ADEBUG << "Static obstacle is front, need to change lane,direction is = ";
    DirectionDebugLog(*direction);
    ADEBUG << "allow_use_negative_direction_lane_: "
           << allow_use_negative_direction_lane_;
    return true;
  }

  if (config_.enable_lane_change_low_speed_obstacle() &&
      CheckAheadObsSpeedIsLow(frame, direction)) {
    ADEBUG << "Ahead low_speed osbtacle, need to change lane, direction is = ";
    DirectionDebugLog(*direction);
    return true;
  }

  if (!frame->recommended_lane_ids().empty() && FLAGS_use_lane_level_routing) {
    ADEBUG << "has " << frame->recommended_lane_ids().size()
           << " recommonded lanes";
    if (config_.enable_lane_change_recommended_lane() &&
        CheckChangeToRecommendedLane(frame, direction)) {
      ADEBUG << "Not on recommended lane, need to change lane, direction is = ";
      DirectionDebugLog(*direction);
      return true;
    }
  } else {
    ADEBUG << "recommended_lane_ids is empty or not use_lane_level_routing";
    if (config_.enable_lane_change_non_right_road() &&
        CheckLongTimeOnNonRightRoad(frame, direction)) {
      ADEBUG << "On non-right road, need to change lane";
      return true;
    }
  }

  return false;
}

pnc::LaneOrder LaneDecider::EstimateLeaderLaneOrder(
    const pnc::LaneOrder& ego_lane_order) {
  if (!LeadVehicle::Instance()->is_valided() ||
      LeadVehicle::Instance()->obstacle_ptr() == nullptr ||
      cur_reference_line_info_ == nullptr) {
    return ego_lane_order;
  }
  const auto& leader_position =
      LeadVehicle::Instance()->obstacle_ptr()->perception_obstacle().position();
  pnc::SLPoint leader_sl;
  if (!cur_reference_line_info_->reference_line().XYToSL(
          pnc::Vec2d(leader_position.x(), leader_position.y()), &leader_sl)) {
    return ego_lane_order;
  }
  const double lane_width = left_lane_width_ + right_lane_width_;
  if (lane_width < 1.0) {
    return ego_lane_order;
  }
  // 横向偏差换算成隔了几条车道，偏左为正，对应 lane_order 更大
  const double lateral_diff = leader_sl.l() - truck_sl_.l();
  const int lane_order = std::min(
      std::max(static_cast<int>(ego_lane_order) +
                   static_cast<int>(std::round(lateral_diff / lane_width)),
               static_cast<int>(pnc::LaneOrder::FIRST_LANE)),
      static_cast<int>(pnc::LaneOrder::FIFTEENTH_LANE));
  ADEBUG << "leader lane not matched, estimate order by lateral diff: "
         << lateral_diff << ", lane_width: " << lane_width
         << ", leader_lane_order: " << lane_order;
  return static_cast<pnc::LaneOrder>(lane_order);
}

bool LaneDecider::PreLaneChangeDesisionPlatoon(Frame* const frame) {
  // // 非正常控制情况下，强制不跟车
  // if (hnp_work_status_ != pnc::HNPStatus::HNP_CONTROL && 
  //     hnp_work_status_ != pnc::HNPStatus::HNP_MRM_1 &&
  //     hnp_work_status_ != pnc::HNPStatus::HNP_MRM_2 &&
  //     hnp_work_status_ != pnc::HNPStatus::HNP_MRM_3) {
  //   prioritize_follow_leader_ = false;
  //   ADEBUG << "HNP not working, force prioritize_follow_leader_ = false";
  //   return false;
  // }

  pnc::StageType stage_type =
      internal_->planning_status().scenario_status().stage_type();
  if (stage_type == pnc::StageType::PLATOON_FOLLOW_STAGE ||
      stage_type == pnc::StageType::TOLL_GATE_CREEP_STAGE ||
      stage_type == pnc::StageType::TOLL_GATE_STOP_STAGE ||
      CheckCurReferencelineShort()) {
    prioritize_follow_leader_ = true;
  } else {
    prioritize_follow_leader_ = false;
  }

  const ReferenceLine cur_reference_line =
      cur_reference_line_info_->reference_line();
  pnc::LaneMarkingType left_lane_marker, right_lane_marker;
  cur_reference_line.GetLaneMarkingType(front_bumper_sl_.s() + 10.0,
                                        &left_lane_marker, &right_lane_marker);
  if ((left_lane_marker == pnc::LaneMarkingType::LBR_MARKING_VIRTUAL ||
       right_lane_marker == pnc::LaneMarkingType::LBR_MARKING_VIRTUAL) &&
      !is_on_highway_) {
    ADEBUG << "virtual lane marking, CheckFollowLeaderTrajSafety";
    if (CheckFollowLeaderTrajSafety(frame)) {
      ADEBUG << "virtual lane marking, prioritize follow leader";
      prioritize_follow_leader_ = true;
      pre_desision_direction_ = LaneChangeDirection::FORWARD;
      return true;
    }
  }

  std::string leader_lane_id = LeadVehicle::Instance()->lane_id();
  std::string leader_lane_id_before_lane_change =
      LeadVehicle::Instance()->lane_id_before_lane_change();
  std::string ego_lane_id = cur_reference_line_info_->reference_line().id();
  ADEBUG << "leader_lane_id: " << leader_lane_id
         << ", leader_lane_id_before_lane_change: "
         << leader_lane_id_before_lane_change
         << ", ego_lane_id: " << ego_lane_id;
  
  ADEBUG << "IsOverlap: " << RoadTopologyHelper::Instance()->IsOverlap(ego_lane_id, leader_lane_id)
         << ", hasOverlap: " << RoadTopologyHelper::Instance()->HasOverlap(ego_lane_id, truck_sl_.s())
         << ", overlapType: " << static_cast<int>(RoadTopologyHelper::Instance()->OverlapType(leader_lane_id, ego_lane_id));
  if (stage_type == pnc::StageType::PLATOON_AUTONOMOUS_FOLLOW_STAGE &&
      RoadTopologyHelper::Instance()->HasOverlap(ego_lane_id, truck_sl_.s())) {
    if (RoadTopologyHelper::Instance()->IsOverlap(ego_lane_id,
                                                  leader_lane_id)) {
      auto overlap_type = RoadTopologyHelper::Instance()->OverlapType(
          leader_lane_id, ego_lane_id);
      if (overlap_type == OverlapInfo::Type::kSplit) {
        prioritize_follow_leader_ = true;
        ADEBUG << "leader is in split lane, prioritize follow leader";
      }
    } else if (leader_lane_id == ego_lane_id) {
      prioritize_follow_leader_ = true;
      ADEBUG << "leader is in same lane, prioritize follow leader";
    }
  }
  pnc::LaneOrder ego_lane_order =
      cur_reference_line_info_->reference_line().lane_order();
  pnc::LaneOrder leader_lane_order = ego_lane_order;
  pnc::LaneOrder leader_lane_order_before_lane_change = ego_lane_order;
  auto reference_line_infos = frame->GetReferenceLineInfos();
  std::list<std::shared_ptr<ReferenceLineInfo>>::iterator leader_iter =
      std::find_if(reference_line_infos.begin(), reference_line_infos.end(),
                   [&](std::shared_ptr<planning::ReferenceLineInfo>& ref) {
                     return ref->reference_line().id() == leader_lane_id;
                   });
  std::list<std::shared_ptr<ReferenceLineInfo>>::iterator
      leader_iter_before_lane_change =
          std::find_if(reference_line_infos.begin(), reference_line_infos.end(),
                       [&](std::shared_ptr<planning::ReferenceLineInfo>& ref) {
                         return ref->reference_line().id() ==
                                leader_lane_id_before_lane_change;
                       });
  if (leader_iter != reference_line_infos.end()) {
    leader_lane_order = (*leader_iter)->reference_line().lane_order();
  } else {
    leader_lane_order = EstimateLeaderLaneOrder(ego_lane_order);
  }
  if (leader_iter_before_lane_change != reference_line_infos.end()) {
    leader_lane_order_before_lane_change =
        (*leader_iter_before_lane_change)->reference_line().lane_order();
  }
  ADEBUG << "leader_lane_order: " << leader_lane_order
         << ", leader_lane_order_before_lane_change: "
         << leader_lane_order_before_lane_change
         << ", ego_lane_order: " << ego_lane_order;

  bool has_right_turn_lane = IsADCInRightTurn(frame);
  bool is_in_u_turn = IsInUTurn();
  if ((has_right_turn_lane &&
       LeadVehicle::Instance()->lane_change_direction() ==
           pnc::TurnSignal::TURN_RIGHT) ||
      (is_in_u_turn && LeadVehicle::Instance()->lane_change_direction() ==
                           pnc::TurnSignal::TURN_LEFT)) {
    is_leader_lane_change_ = false;
  }
  ADEBUG << "is_leader_lane_change_: " << is_leader_lane_change_
         << ", has_right_turn_lane: " << has_right_turn_lane
         << ", is_in_u_turn: " << is_in_u_turn;

  FindLeaderTargetLaneId();
  ADEBUG << "leader_target_lane_id_: " << leader_target_lane_id_;
  is_platoon_in_same_lane_ = CheckPlatoonInSameLane(frame);
  ADEBUG << "is_platoon_in_same_lane_: " << is_platoon_in_same_lane_;
  if (is_leader_lane_change_) {
    pnc::TurnSignal leader_change_direction =
        LeadVehicle::Instance()->lane_change_direction();
    bool is_overlap =
        RoadTopologyHelper::Instance()->IsOverlap(
            ego_lane_id, leader_lane_id_before_lane_change) &&
        RoadTopologyHelper::Instance()->HasOverlap(ego_lane_id, truck_sl_.s());
    if (leader_change_direction == pnc::TurnSignal::TURN_LEFT &&
        (static_cast<int>(leader_lane_order_before_lane_change) >=
             static_cast<int>(ego_lane_order) || is_overlap) &&
        !leader_target_lane_id_.empty() &&
        leader_target_lane_id_ != ego_lane_id) {
      pre_desision_direction_ = LaneChangeDirection::LEFT;
    } else if (leader_change_direction == pnc::TurnSignal::TURN_RIGHT &&
               (static_cast<int>(leader_lane_order_before_lane_change) <=
                    static_cast<int>(ego_lane_order) ||is_overlap) &&
        !leader_target_lane_id_.empty() &&
        leader_target_lane_id_ != ego_lane_id) {
      pre_desision_direction_ = LaneChangeDirection::RIGHT;
    } else {
      if (last_lane_change_status_ == LaneChangeStatus::LANE_CHANGE ||
          leader_iter == reference_line_infos.end()) {
        prioritize_follow_leader_ = true;
      }
      // if (leader_target_lane_id_ == ego_lane_id) {
      //   prioritize_follow_leader_ = false;
      // }
      pre_desision_direction_ = LaneChangeDirection::FORWARD;
    }
    ADEBUG << "leader lane change, pre_desision_direction_ = ";
    DirectionDebugLog(pre_desision_direction_);
  } else {
    leader_target_lane_id_ = "";
    if (!is_platoon_in_same_lane_ && !has_right_turn_lane && !is_in_u_turn) {
      if (static_cast<int>(leader_lane_order) >
              static_cast<int>(ego_lane_order) &&
          LeadVehicle::Instance()->current_turn_signal() !=
              pnc::TurnSignal::TURN_RIGHT) {
        pre_desision_direction_ = LaneChangeDirection::LEFT;
      } else if (static_cast<int>(leader_lane_order) <
                     static_cast<int>(ego_lane_order) &&
                 LeadVehicle::Instance()->current_turn_signal() !=
                     pnc::TurnSignal::TURN_LEFT) {
        pre_desision_direction_ = LaneChangeDirection::RIGHT;
      } else {
        pre_desision_direction_ = LaneChangeDirection::FORWARD;
      }
      ADEBUG << "leader not lane change, not in same lane, "
                "pre_desision_direction_ = ";
      DirectionDebugLog(pre_desision_direction_);
    } else {
      pre_desision_direction_ = LaneChangeDirection::FORWARD;
      ADEBUG
          << "leader not lane change, in same lane, pre_desision_direction_ = ";
      DirectionDebugLog(pre_desision_direction_);
    }
  }

  // 安全校验双向迟滞逻辑：
  // - 降级触发：连续 5 帧不安全 → prioritize_follow_leader_ = false
  // - 恢复触发：连续 5 帧安全 → prioritize_follow_leader_ = true
  if (pre_desision_direction_ == LaneChangeDirection::FORWARD &&
      prioritize_follow_leader_ && !is_platoon_in_same_lane_) {
    if (CheckFollowLeaderTrajSafety(frame)) {
      follow_leader_safe_counter_++;
      follow_leader_unsafe_counter_ = 0;
      ADEBUG << "safety check passed, safe_counter: " << follow_leader_safe_counter_;
      if (follow_leader_safety_ || follow_leader_safe_counter_ >= 5) {
        // prioritize_follow_leader_ = true;
        follow_leader_safety_ = true;
        follow_leader_safe_counter_ = 0;
        ADEBUG << "set follow_leader_safety_ to true";
      } else {
        prioritize_follow_leader_ = false;
      }
    } else {
      follow_leader_unsafe_counter_++;
      follow_leader_safe_counter_ = 0;
      ADEBUG << "safety check failed, unsafe_counter: " << follow_leader_unsafe_counter_;
      if (!follow_leader_safety_ || follow_leader_unsafe_counter_ >= 5) {
        prioritize_follow_leader_ = false;
        follow_leader_safety_ = false;
        follow_leader_unsafe_counter_ = 0;
        ADEBUG << "degrade prioritize_follow_leader_ to false";
      }
    }
  } else {
    follow_leader_unsafe_counter_ = 0;
    follow_leader_safe_counter_ = 0;
    follow_leader_safety_ = false;
  }

  // if (pre_desision_direction_ == LaneChangeDirection::FORWARD &&
  //     prioritize_follow_leader_ && !is_platoon_in_same_lane_) {
  //   if (!CheckFollowLeaderTrajSafety(frame)) {
  //     ADEBUG << "follow leader not safe, modify prioritize_follow_leader_ to "
  //               "false";
  //     prioritize_follow_leader_ = false;
  //   }
  // }
  return true;
}

bool LaneDecider::IsNeedChangeLane(Frame* const frame) {
  auto* lane_change_status =
      internal_->mutable_planning_status()->mutable_lane_change_status();
  LaneChangeDirection direction = LaneChangeDirection::FORWARD;
  if (PreLaneChangeDesision(frame, &direction)) {
    no_need_change_counter_ = 0;
    pre_desision_direction_ = direction;
    return true;
  } else {
    if (lane_change_status->status() == LaneChangeStatus::LANE_CHANGE_PREPARE ||
        lane_change_status->status() == LaneChangeStatus::LANE_CHANGE) {
      no_need_change_counter_++;
      ADEBUG << "No need lane change, delay couter is = "
             << no_need_change_counter_;
      if (no_need_change_counter_ < config_.no_need_change_counter_thr()) {
        return true;
      }
    }
  }
  pre_desision_direction_ = LaneChangeDirection::FORWARD;
  return false;
}

bool LaneDecider::CheckLaneTypeSatisfied(
    const LaneChangeDirection& direction) const {
  if (left_reference_line_info_ && direction == LaneChangeDirection::LEFT) {
    pnc::RestrictedLaneType type;
    left_reference_line_info_->reference_line().GetRestrictedLaneType(
        front_bumper_sl_.s(), &type);
    if (left_reference_line_info_->reference_line().travel_direction() ==
        pnc::TravelDirection::IN_NEGATIVE_DIRECTION) {
      if (allow_use_negative_direction_lane_) {
        return true;
      } else {
        return false;
      }
    }
    if (reckless_lane_change_) {
      return true;
    }
    if ((!left_reference_line_info_->reference_line().is_death_lane().first || 
         left_reference_line_info_->reference_line().is_death_lane().second > 80.0) &&
        !left_reference_line_info_->reference_line().is_emergency_lane() /* &&
        type == pnc::RestrictedLaneType::RESTRICTED_LANE_TYPE_NONE */) {
      return true;
    } else {
      ADEBUG << "Left lanetype is not content for lane change";
      return false;
    }
  }

  if (right_reference_line_info_ && direction == LaneChangeDirection::RIGHT) {
    if (reckless_lane_change_) {
      return true;
    }
    pnc::RestrictedLaneType type;
    right_reference_line_info_->reference_line().GetRestrictedLaneType(
        truck_sl_.s(), &type);
    if (/*!right_reference_line_info_->reference_line().is_death_lane().first &&*/ 
        !right_reference_line_info_->reference_line().is_emergency_lane() /* &&
        type == pnc::RestrictedLaneType::RESTRICTED_LANE_TYPE_NONE */) {
      return true;
    } else {
      ADEBUG << "Right lanetype is not content for lane change";
      return false;
    }
  }
  return false;
}

bool LaneDecider::CheckLaneMarkSatisfied(
    const LaneChangeDirection& direction) const {
  if (reckless_lane_change_) {
    return true;
  }
  const ReferenceLine cur_reference_line =
      cur_reference_line_info_->reference_line();
  pnc::LaneMarkingType left_lane_marker, right_lane_marker,
                       preview_left_lane_marker, preview_right_lane_marker;
  cur_reference_line.GetLaneMarkingType(front_bumper_sl_.s() + 10.0, &left_lane_marker,
                                        &right_lane_marker);
  const double preview_time = is_on_highway_ ? 5.5 : 3.5;
  double preview_distance = std::max(cur_reference_line_info_->truck_state()
                  .tractor_state().linear_velocity() * preview_time, 10.0);
  cur_reference_line.GetLaneMarkingType(front_bumper_sl_.s() + preview_distance,
                                        &preview_left_lane_marker,
                                        &preview_right_lane_marker);
  if (cur_reference_line.travel_direction() == pnc::TravelDirection::IN_NEGATIVE_DIRECTION) {
    ADEBUG << "cur lane is IN_POSITIVE_DIRECTION";
    return true;
  }
  if (direction == LaneChangeDirection::LEFT) {
    if (cur_reference_line.lane_type() == pnc::LaneType::LAT_ON_RAMP ||   // trick for hefei exit ramp obst avoiding, 20241213
      (left_lane_marker == pnc::LaneMarkingType::LBR_MARKING_NONE ||
        left_lane_marker == pnc::LaneMarkingType::LBR_MARKING_SINGLE_DASHED_LINE ||
        left_lane_marker == pnc::LaneMarkingType::LBR_MARKING_LEFT_SOLID_LINE_RIGHT_DASHED_LINE ||
        left_lane_marker == pnc::LaneMarkingType::LBR_MARKING_DOUBLE_WHITE_DOUBLE_YELLOW_DASHED_LINE ||
        left_lane_marker == pnc::LaneMarkingType::LBR_MARKING_DOUBLE_DASHED_LINE) && 
        (preview_left_lane_marker == pnc::LaneMarkingType::LBR_MARKING_NONE ||
        preview_left_lane_marker == pnc::LaneMarkingType::LBR_MARKING_SINGLE_DASHED_LINE ||
        preview_left_lane_marker == pnc::LaneMarkingType::LBR_MARKING_LEFT_SOLID_LINE_RIGHT_DASHED_LINE ||
        preview_left_lane_marker == pnc::LaneMarkingType::LBR_MARKING_DOUBLE_WHITE_DOUBLE_YELLOW_DASHED_LINE ||
        preview_left_lane_marker == pnc::LaneMarkingType::LBR_MARKING_DOUBLE_DASHED_LINE)) {
      return true;
    } else {
      if (allow_use_negative_direction_lane_ &&
          left_reference_line_info_->reference_line().travel_direction() ==
              pnc::TravelDirection::IN_NEGATIVE_DIRECTION) {
        return true;
      }
      ADEBUG << "left lane mark is not content for lane change";
      return false;
    }
  } else if (direction == LaneChangeDirection::RIGHT) {
    if ((right_lane_marker == pnc::LaneMarkingType::LBR_MARKING_NONE ||
        right_lane_marker == pnc::LaneMarkingType::LBR_MARKING_SINGLE_DASHED_LINE ||
        right_lane_marker == pnc::LaneMarkingType::LBR_MARKING_RIGHT_SOLID_LINE_LEFT_DASHED_LINE ||
        right_lane_marker == pnc::LaneMarkingType::LBR_MARKING_DOUBLE_WHITE_DOUBLE_YELLOW_DASHED_LINE ||
        right_lane_marker == pnc::LaneMarkingType::LBR_MARKING_DOUBLE_DASHED_LINE) &&
        (preview_right_lane_marker == pnc::LaneMarkingType::LBR_MARKING_NONE ||
        preview_right_lane_marker == pnc::LaneMarkingType::LBR_MARKING_SINGLE_DASHED_LINE ||
        preview_right_lane_marker == pnc::LaneMarkingType::LBR_MARKING_RIGHT_SOLID_LINE_LEFT_DASHED_LINE ||
        preview_right_lane_marker == pnc::LaneMarkingType::LBR_MARKING_DOUBLE_WHITE_DOUBLE_YELLOW_DASHED_LINE ||
        preview_right_lane_marker == pnc::LaneMarkingType::LBR_MARKING_DOUBLE_DASHED_LINE)) {
      return true;
    } else {
      ADEBUG << "right lane mark is not content for lane change";
      return false;
    }
  } else {
    ADEBUG << "error, target_direction is FORWARD, there is no need for lane "
              "marker judge";
    return false;
  }
}

bool LaneDecider::CheckLaneMerge(const LaneChangeDirection& direction) const {
  const double distance_thres = 100.0;
  // if (left_reference_line_info_ && direction == LaneChangeDirection::LEFT) {
  //   auto left_id = left_reference_line_info_->reference_line().id();
  //   auto current_id = cur_reference_line_info_->reference_line().id();
  //   if (RoadTopologyHelper::Instance()->IsOverlap(left_id, current_id) &&
  //       RoadTopologyHelper::Instance()->OverlapType(left_id, current_id) ==
  //           OverlapInfo::Type::KMerge) {
  //     double dist_forward, dist_backward;
  //     RoadTopologyHelper::Instance()->DistanceIntoOverlap(
  //         current_id, truck_sl_.s(), &dist_backward, &dist_forward);
  //     ADEBUG << "dist_backward: " << dist_backward
  //            << ", dist_forward: " << dist_forward;
  //     if (dist_forward < distance_thres) {
  //       ADEBUG << "current lane will merge to left lane, dist_forward: "
  //              << dist_forward;
  //       return false;
  //     }
  //   }
  // }

  // Only check the right lane to give ego truck a chance to change to the left
  // left lane

  if (right_reference_line_info_ && direction == LaneChangeDirection::RIGHT) {
    auto right_id = right_reference_line_info_->reference_line().id();
    auto current_id = cur_reference_line_info_->reference_line().id();
    if (RoadTopologyHelper::Instance()->IsOverlap(right_id, current_id) &&
        RoadTopologyHelper::Instance()->OverlapType(right_id, current_id) ==
            OverlapInfo::Type::KMerge) {
      double dist_forward, dist_backward;
      RoadTopologyHelper::Instance()->DistanceIntoOverlap(
          current_id, truck_sl_.s(), &dist_backward, &dist_forward);
      ADEBUG << "dist_backward: " << dist_backward
             << ", dist_forward: " << dist_forward;
      if (dist_forward < distance_thres) {
        ADEBUG << "current lane will merge to right lane, dist_forward: "
               << dist_forward;
        return false;
      }
    }
  }
  return true;
}

bool LaneDecider::CheckRightLaneMergeEmergencyLane(Frame* const frame) const {
  const double distance_thres = 80.0;
  if (right_reference_line_info_ && right_right_reference_line_info_ &&
      right_right_reference_line_info_->reference_line().is_emergency_lane()) {
    auto right_id = right_reference_line_info_->reference_line().id();
    auto right_right_id =
        right_right_reference_line_info_->reference_line().id();
    if (RoadTopologyHelper::Instance()->IsOverlap(right_id, right_right_id) &&
        RoadTopologyHelper::Instance()->OverlapType(right_id, right_right_id) ==
            OverlapInfo::Type::KMerge) {
      pnc::Vec2d truck_xy{frame->planning_start_point().path_point().x(),
                          frame->planning_start_point().path_point().y()};
      pnc::SLPoint truck_sl;
      right_reference_line_info_->reference_line().XYToSL(truck_xy, &truck_sl);
      double dist_forward, dist_backward;
      RoadTopologyHelper::Instance()->DistanceIntoOverlap(
          right_id, truck_sl.s(), &dist_backward, &dist_forward);
      if (dist_forward < distance_thres) {
        ADEBUG << "right lane will merge to emergency lane, dist_forward: "
               << dist_forward;
        return false;
      }
    }
  }
  return true;
}

bool LaneDecider::CheckEgoSpeedSatisfied() const {
  ADEBUG << "ego speed = "
         << cur_reference_line_info_->truck_state()
                .tractor_state()
                .linear_velocity();
  if (cur_reference_line_info_->truck_state()
          .tractor_state()
          .linear_velocity() < config_.ego_speed_limit_lane_change()) {
    return true;
  } else {
    AINFO << "ego speed is so high that ego can't change lane";
    return false;
  }
}

bool LaneDecider::CheckNearDestination(Frame* const frame) const {
  pnc::Vec2d truck_xy{frame->planning_start_point().path_point().x(),
                      frame->planning_start_point().path_point().y()};
  pnc::SLPoint truck_sl;
  cur_reference_line_info_->reference_line().XYToSL(truck_xy, &truck_sl);
  const pnc::Vec2d destination = frame->destination();
  pnc::SLPoint truck_destination_sl;
  cur_reference_line_info_->reference_line().XYToSL(destination,
                                                    &truck_destination_sl);
  double distance = truck_destination_sl.s() - truck_sl.s();
  if (distance > 0 && distance < 50) {
    ADEBUG << "distance to destination: " << distance;
    return true;
  } else {
    return false;
  }
}

// judge traffic flow efficience for possible lane_change .
void LaneDecider::JudgeTrafficEfficiencyToFrontObstSpeed(
    const double front_obstacle_v, Frame* const frame,
    LaneChangeDirection* const direction) {
  constexpr int max_front_obsts_num = 3;
  bool left_ok = false;
  // for overtake lane change, left lane change is preferred, and current lane
  // order is considered, which means right 3rd lane may not be allowed to use
  if (left_reference_line_info_) {
    if (left_lane_front_obs_index_ >= 0) {
      const Obstacle* left_obst_ptr =
          frame->obstacles()[left_lane_front_obs_index_];
      if (left_obst_ptr && !left_obst_ptr->is_virtual()) {
        ADEBUG << "left nearest front obstacle speed " << left_obst_ptr->speed();
        if (left_obst_ptr->speed() >=
            front_obstacle_v * config_.traffic_efficiency_ratio()) {
          // check the everage speed of left front nearest obsts
          int num = 0;
          double left_average_speed = 0;
          double sum_speed = 0;
          for (const auto& obs_i : left_lane_obstacles_) {
            std::array<double, 3> state = obs_i.first;
            if (state[0] < truck_sl_.s()) {
              continue;
            }
            if (state[1] < front_obstacle_v) {
              ADEBUG << "set left_average_speed to ZERO due to left obst speed < front_obstacle_v";
              left_average_speed = 0.0;
              break;
            }
            sum_speed += state[1];
            left_average_speed = sum_speed / (++num);
            if (num > max_front_obsts_num) {
              break;
            }
          }
          ADEBUG << "average speed of left front obstacles is "
                 << left_average_speed;
          if (left_average_speed >=
              front_obstacle_v * config_.traffic_efficiency_ratio()) {
            left_ok = true;
          } else {
            ADEBUG << "lane change to left is not needed by average speed in "
                     "left lane is low";
            left_ok = false;
          }
        } else {
          ADEBUG << "lane change to left is not needed by nearest left front "
                    "obst speed is low";
          left_ok = false;
        }
      } else {
        AERROR << "cannot find left front obstacle";
        left_ok = false;
      }
    } else {
      left_ok = true;
      AWARN << "left front obstacle is not existed";
    }
  } else {
    left_ok = false;
  }
  ADEBUG << "left efficiency is = " << left_ok;
  if (left_reference_line_info_) {
    if (!is_left_lane_allowed_enter_) {
      ADEBUG << "left lane is not allowed enter";
      left_ok = false;
    }
  } else {
    ADEBUG << "left ref line is not exist";
    left_ok = false;
  }

  bool right_ok = false;
  if ((!is_on_recommended_lane_ &&
       recommended_lane_direction_ == LaneChangeDirection::RIGHT) &&
      right_reference_line_info_ &&
      (!right_reference_line_info_->reference_line().is_emergency_lane())) {
    if (right_lane_front_obs_index_ >= 0) {
      const Obstacle* right_obst_ptr =
          frame->obstacles()[right_lane_front_obs_index_];
      if (right_obst_ptr && !right_obst_ptr->is_virtual()) {
        ADEBUG << "right nearest front obstacle speed "
               << right_obst_ptr->speed();
        if (right_obst_ptr->speed() >=
            front_obstacle_v * config_.traffic_efficiency_ratio()) {
          // check the everage speed of right front nearest obsts
          int num = 0;
          double right_average_speed = 0;
          double sum_speed = 0;
          for (const auto& obs_i : right_lane_obstacles_) {
            std::array<double, 3> state = obs_i.first;
            if (state[0] < truck_sl_.s()) {
              continue;
            }
            if (state[1] < front_obstacle_v) {
              ADEBUG << "set right_average_speed to ZERO due to right obst "
                        "speed < front_obstacle_v";
              right_average_speed = 0.0;
              break;
            }
            sum_speed += state[1];
            right_average_speed = sum_speed / (++num);
            if (num > max_front_obsts_num) {
              break;
            }
          }
          ADEBUG << "average speed of right front obstacles is "
                 << right_average_speed;
          if (right_average_speed >=
              front_obstacle_v * config_.traffic_efficiency_ratio()) {
            right_ok = true;
          } else {
            ADEBUG << "lane change to right is not needed by average speed in "
                     "right lane is low";
            right_ok = false;
          }
        } else {
          ADEBUG << "lane change to right is not needed by nearest right front "
                    "obst speed is low";
          right_ok = false;
        }
      } else {
        AERROR << "cannot find right front obstacle";
        right_ok = false;
      }
    } else {
      right_ok = true;
      AWARN << "right front obstacle is not existed";
    }
  } else {
    right_ok = false;
  }
  ADEBUG << "final left efficiency is = " << left_ok;
  ADEBUG << "right efficiency is = " << right_ok;
  if (left_ok) {
    *direction = LaneChangeDirection::LEFT;
  } else if (right_ok) {
    *direction = LaneChangeDirection::RIGHT;
  } else {
    *direction = LaneChangeDirection::FORWARD;
  }
}

bool LaneDecider::JudgeRightLaneEfficiencyToEgoSpeed(const double ego_speed,
                                                     Frame* const frame) {
  constexpr int max_front_obsts_num = 3;
  bool right_ok = false;
  double ratio = config_.change_to_default_lane_speed_ratio();
  if (right_reference_line_info_) {
    if (right_lane_front_obs_index_ >= 0) {
      const Obstacle* right_obst_ptr =
          frame->obstacles()[right_lane_front_obs_index_];
      if (right_obst_ptr) {
        if (right_obst_ptr->speed() > ego_speed * ratio) {
          // check the everage speed of right front nearest obsts
          int num = 0;
          double right_average_speed = 0;
          double sum_speed = 0;
          for (const auto& obs_i : right_lane_obstacles_) {
            std::array<double, 3> state = obs_i.first;
            if (state[0] < truck_sl_.s()) {
              continue;
            }
            if (state[1] < config_.static_obstacle_speed_threshold()) {
              ADEBUG << "set right_average_speed to ZERO due to right obst "
                        "speed < static_obstacle_speed_threshold";
              right_average_speed = 0.0;
              break;
            }
            sum_speed += state[1];
            right_average_speed = sum_speed / (++num);
            if (num > max_front_obsts_num) {
              break;
            }
          }
          ADEBUG << "average speed of right front obstacles is "
                 << right_average_speed;
          if (right_average_speed > ego_speed * ratio) {
            right_ok = true;
          } else {
            ADEBUG << "lane change to right is not needed by average speed in "
                     "right lane is low";
            right_ok = false;
          }
        } else {
          if (IsObstacleNearStopLine(frame, right_obst_ptr, 60.0)) {
            right_ok = true;
          } else {
            ADEBUG << "lane change to right is not needed by right_front "
                      "obstacle, low efficient";
            right_ok = false;
          }
        }
      } else {
        AERROR << "cannot find right front obstacle";
        right_ok = false;
      }
    } else {
      right_ok = true;
      AWARN << "right low speed obstacle is not existed";
    }
  } else {
    right_ok = false;
  }
  ADEBUG << "final right efficiency is = " << right_ok;
  return right_ok;
}

bool LaneDecider::JudgeLeftLaneEfficiencyToEgoSpeed(const double ego_speed,
                                                     Frame* const frame) {
  constexpr int max_front_obsts_num = 3;
  bool left_ok = false;
  double ratio = config_.change_to_default_lane_speed_ratio();
  if (left_reference_line_info_) {
    if (left_lane_front_obs_index_ >= 0) {
      const Obstacle* left_obst_ptr =
          frame->obstacles()[left_lane_front_obs_index_];
      if (left_obst_ptr) {
        if (left_obst_ptr->speed() > ego_speed * ratio) {
          // check the everage speed of left front nearest obsts
          int num = 0;
          double left_average_speed = 0;
          double sum_speed = 0;
          for (const auto& obs_i : left_lane_obstacles_) {
            std::array<double, 3> state = obs_i.first;
            if (state[0] < truck_sl_.s()) {
              continue;
            }
            if (state[1] < config_.static_obstacle_speed_threshold()) {
              ADEBUG << "set left_average_speed to ZERO due to left obst "
                        "speed < static_obstacle_speed_threshold";
              left_average_speed = 0.0;
              break;
            }
            sum_speed += state[1];
            left_average_speed = sum_speed / (++num);
            if (num > max_front_obsts_num) {
              break;
            }
          }
          ADEBUG << "average speed of left front obstacles is "
                 << left_average_speed;
          if (left_average_speed > ego_speed * ratio) {
            left_ok = true;
          } else {
            ADEBUG << "lane change to left is not needed by average speed in "
                     "left lane is low";
            left_ok = false;
          }
        } else {
          if (IsObstacleNearStopLine(frame, left_obst_ptr, 40.0)) {
            left_ok = true;
          } else {
            ADEBUG << "lane change to left is not needed by left_front "
                      "obstacle, low efficient";
            left_ok = false;
          }
        }
      } else {
        AERROR << "cannot find left front obstacle";
        left_ok = false;
      }
    } else {
      left_ok = true;
      AWARN << "left low speed obstacle is not existed";
    }
  } else {
    left_ok = false;
  }
  ADEBUG << "final left efficiency is = " << left_ok;
  return left_ok;
}

bool LaneDecider::CheckLaneBend() const {
  double average_kappa = 0.0;
  for (const auto& iter :
       cur_reference_line_info_->reference_line().reference_points()) {
    average_kappa += std::fabs(iter.kappa());
  }

  if (0.0 == config_.curv_radius_thr() ||
      cur_reference_line_info_->reference_line().reference_points().size() == 0) {
    AERROR << "cur radius threshold is set zero, check para set.";
    return false;
  }

  average_kappa = average_kappa / static_cast<double>(
      cur_reference_line_info_->reference_line().reference_points().size());
  if (average_kappa > 1.0 / config_.curv_radius_thr()) {
    ADEBUG << "Curve kappa not satisfied:" << average_kappa
           << " > req:" << 1.0 / config_.curv_radius_thr();
    return false;
  } else {
    return true;
  }
}

bool LaneDecider::CheckLaneChangeEnd(Frame* const frame) {
  auto reference_lne_infos = frame->GetReferenceLineInfos();
  pnc::Vec2d truck_xy{frame->planning_start_point().path_point().x(),
                      frame->planning_start_point().path_point().y()};
  pnc::SLPoint truck_sl;
  (reference_lne_infos).front()->reference_line().XYToSL(truck_xy, &truck_sl);

  if (truck_sl.l() < config_.lane_change_l_thr()) {
    auto reference_line_info_priority =
        frame->GetPrioritizedReferenceLineInfos();
    auto iter = (reference_line_info_priority).begin();
    while (iter != reference_line_info_priority.end()) {
      if ((*iter)->is_change_lane()) {
        reference_line_info_priority.erase(iter);
      }
      iter++;
    }
    return true;
  }
  return false;
}

bool LaneDecider::CheckRightLaneHasStaticObst(
    Frame* const frame, const double obstacle_lon_position) {
  if (!cur_reference_line_info_ || !right_reference_line_info_) {
    return false;
  }
  double ego_speed =
      cur_reference_line_info_->truck_state().tractor_state().linear_velocity();
  double lon_distance_thr = ego_speed * config_.front_static_obst_time_thr();
  lon_distance_thr =
      std::min(std::max(60.0, lon_distance_thr), obstacle_lon_position);
  ADEBUG << "right lane static obstacle lane change distance: "
         << lon_distance_thr
         << ", obstacle_lon_position: " << obstacle_lon_position;

  if (!right_lane_obs_indexes_.empty()) {
    for (const auto& index : right_lane_obs_indexes_) {
      auto* obst_ptr = frame->obstacles()[index];
      if (obst_ptr &&
          obst_ptr->speed() < config_.static_obstacle_speed_threshold()) {
        SLBoundary obstacle_sl_boundary_cur;
        Obstacle* obstacle_in_cur_ref =
            cur_reference_line_info_->path_decision()->Find(obst_ptr->id());
        if (obstacle_in_cur_ref) {
          obstacle_sl_boundary_cur = obstacle_in_cur_ref->sl_boundary();
        }
        double lon_distance =
            obstacle_sl_boundary_cur.end_s() - truck_sl_.s();
        if (lon_distance < lon_distance_thr && lon_distance > -5.0) {
          ADEBUG << "right lane has static obstacle";
          return true;
        }
      }
    }
  }

  return false;
}

bool LaneDecider::CheckRightLaneHasStaticObst(const double distance_thres) {
  bool right_ok = true;
  if (right_reference_line_info_) {
    for (const auto& obs_i : right_lane_obstacles_) {
      std::array<double, 3> state = obs_i.first;
      if (state[0] < truck_sl_.s()) {
        continue;
      }
      if (state[0] - truck_sl_.s() < distance_thres &&
          state[1] < config_.static_obstacle_speed_threshold()) {
        ADEBUG << "right lane has static obstacle within " << distance_thres
               << " m, set right_ok to false";
        right_ok = false;
        break;
      }
    }
  } else {
    right_ok = false;
  }
  return right_ok;
}

bool LaneDecider::CheckRightRightLaneHasStaticObst(Frame* const frame) {
  if (!cur_reference_line_info_ || !right_right_reference_line_info_) {
    return false;
  }
  double ego_speed =
      cur_reference_line_info_->truck_state().tractor_state().linear_velocity();
  double lon_distance_thr = ego_speed * config_.front_static_obst_time_thr();
  lon_distance_thr = std::min(std::max(120.0, lon_distance_thr), 200.0);
  ADEBUG << "right right lane static obstacle lane change distance: "
         << lon_distance_thr;

  if (!right_right_lane_obs_indexes_.empty()) {
    for (const auto& index : right_right_lane_obs_indexes_) {
      auto* obst_ptr = frame->obstacles()[index];
      if (obst_ptr &&
          (obst_ptr->speed() < config_.static_obstacle_speed_threshold() ||
           obst_ptr->speed() < ego_speed * config_.obs_speed_ratio()) &&
          obst_ptr->perception_obstacle().type() ==
              pnc::PerceptionObstacle::VEHICLE) {
        SLBoundary obstacle_sl_boundary_cur;
        Obstacle* obstacle_in_cur_ref =
            cur_reference_line_info_->path_decision()->Find(obst_ptr->id());
        if (obstacle_in_cur_ref) {
          obstacle_sl_boundary_cur = obstacle_in_cur_ref->sl_boundary();
        }
        double ego_start_s =
            cur_reference_line_info_->trailer_sl_boundary_vailed()
                ? cur_reference_line_info_->trailer_sl_boundary().start_s()
                : cur_reference_line_info_->tractor_sl_boundary().start_s();
        double lon_distance =
            obstacle_sl_boundary_cur.end_s() - ego_start_s;
        if (lon_distance < lon_distance_thr && lon_distance > 0.0) {
          ADEBUG << "right right lane has low speed vehicle";
          return true;
        }
      }
    }
  }

  return false;
}

bool LaneDecider::CheckRightRightLaneHasStaticObst(
    Frame* const frame, const double obstacle_lon_position) {
  if (!cur_reference_line_info_ || !right_right_reference_line_info_) {
    return false;
  }
  double ego_speed =
      cur_reference_line_info_->truck_state().tractor_state().linear_velocity();
  double lon_distance_thr = ego_speed * config_.front_static_obst_time_thr();
  lon_distance_thr =
      std::min(std::max(60.0, lon_distance_thr), obstacle_lon_position);
  ADEBUG << "right right lane static obstacle lane change distance: "
         << lon_distance_thr
         << ", obstacle_lon_position: " << obstacle_lon_position;

  if (!right_right_lane_obs_indexes_.empty()) {
    for (const auto& index : right_right_lane_obs_indexes_) {
      auto* obst_ptr = frame->obstacles()[index];
      if (obst_ptr &&
          (obst_ptr->speed() < config_.static_obstacle_speed_threshold() ||
           obst_ptr->speed() < ego_speed * config_.obs_speed_ratio()) &&
          obst_ptr->perception_obstacle().type() ==
              pnc::PerceptionObstacle::VEHICLE) {
        SLBoundary obstacle_sl_boundary_cur;
        Obstacle* obstacle_in_cur_ref =
            cur_reference_line_info_->path_decision()->Find(obst_ptr->id());
        if (obstacle_in_cur_ref) {
          obstacle_sl_boundary_cur = obstacle_in_cur_ref->sl_boundary();
        }
        double lon_distance =
            obstacle_sl_boundary_cur.start_s() - truck_sl_.s();
        if (lon_distance < lon_distance_thr && lon_distance > 0.0) {
          ADEBUG << "right right lane has low speed vehicle";
          return true;
        }
      }
    }
  }

  return false;
}

bool LaneDecider::SelectSpaceByDirection(Frame* const frame) {
  change_direction_ = LaneChangeDirection::FORWARD;
  // v of feasible_state initials with crusing speed
  std::array<double, 3> feasible_state{
      0.0, cur_reference_line_info_->cruise_speed(), 0.0};
  LaneChangeStatus* lane_change_status =
      internal_->mutable_planning_status()->mutable_lane_change_status();
  lane_change_status->set_prepare_acceleration((feasible_state).at(0));
  lane_change_status->set_prepare_speed((feasible_state).at(1));
  lane_change_status->set_prepare_time((feasible_state).at(2));
  if (!config_.enable_lane_change_speed_decider()) {
    ADEBUG << "lane_change_speed_decider is disabled";
    return false;
  }

  if (pre_desision_direction_ == LaneChangeDirection::LEFT) {
    if (lane_change_speed_decider_ptr_->Process(
            frame, left_lane_obstacles_, ego_lane_front_closest_obs_,
            truck_state_, &feasible_state, is_on_highway_)) {
      lane_change_status->set_prepare_acceleration((feasible_state).at(0));
      lane_change_status->set_prepare_speed((feasible_state).at(1));
      lane_change_status->set_prepare_time((feasible_state).at(2));
      ADEBUG << "select left lane space is available";
      return true;
    } else {
      ADEBUG << "select left lane space is not available";
      return false;
    }
  } else if (pre_desision_direction_ == LaneChangeDirection::RIGHT) {
    if (lane_change_speed_decider_ptr_->Process(
            frame, right_lane_obstacles_, ego_lane_front_closest_obs_,
            truck_state_, &feasible_state, is_on_highway_)) {
      lane_change_status->set_prepare_acceleration((feasible_state).at(0));
      lane_change_status->set_prepare_speed((feasible_state).at(1));
      lane_change_status->set_prepare_time((feasible_state).at(2));
      ADEBUG << "select right lane space is available";
      return true;
    } else {
      ADEBUG << "select right lane space is not available";
      return false;
    }
  } else {
    return true;
  }
}

bool LaneDecider::CheckSpaceByDirection(Frame* const frame) {
  if (config_.ignore_lane_change_space_check()) {
    ADEBUG << "ignore lane change space check";
    return true;
  }

  // if (!CheckCurrentLaneBackSpace(*frame, current_lane_back_obs_index_,
  //                               current_lane_closest_obs_dist_back_)) {
  //   ADEBUG << "current lane back space is not content for lane change";
  //   return false;
  // }
  if (pre_desision_direction_ == LaneChangeDirection::LEFT) {
    if (CheckNearLaneFrontAndBackSpace(*frame, left_lane_front_obs_index_,
                                       left_lane_back_obs_index_,
                                       left_lane_closest_obs_dist_front_,
                                       left_lane_closest_obs_dist_back_)) {
      ADEBUG << "left lane space is content for lane change";
      return true;
    } else {
      ADEBUG << "left lane space is not content for lane change";
      return false;
    }
  } else if (pre_desision_direction_ == LaneChangeDirection::RIGHT) {
    if (CheckNearLaneFrontAndBackSpace(*frame, right_lane_front_obs_index_,
                                       right_lane_back_obs_index_,
                                       right_lane_closest_obs_dist_front_,
                                       right_lane_closest_obs_dist_back_)) {
      ADEBUG << "right lane space is content for lane change";
      return true;
    } else {
      ADEBUG << "right lane space is not content for lane change";
      return false;
    }
  } else {
    return true;
  }
}

bool LaneDecider::CheckLaneByDirection() {
  if (reckless_lane_change_) {
    ADEBUG << "reckless lane change, skip lane check.";
    return true;
  }

  if (pre_desision_direction_ == LaneChangeDirection::LEFT) {
    if (CheckLaneMarkSatisfied(pre_desision_direction_) &&
        CheckLaneTypeSatisfied(pre_desision_direction_) &&
        CheckLaneBend() && CheckLaneMerge(pre_desision_direction_)) {
      ADEBUG << "left lane conditon is content for lane change";
      return true;
    } else {
      ADEBUG << "left lane conditon is not content for lane change";
      return false;
    }
  } else if (pre_desision_direction_ == LaneChangeDirection::RIGHT) {
    if (CheckLaneMarkSatisfied(pre_desision_direction_) &&
        CheckLaneTypeSatisfied(pre_desision_direction_) &&
        CheckLaneBend() && CheckLaneMerge(pre_desision_direction_)) {
      ADEBUG << "right lane conditon is content for lane change";
      return true;
    } else {
      ADEBUG << "right lane conditon is not content for lane change";
      return false;
    }
  } else {
    return true;
  }
}

bool LaneDecider::SetPrioritizedReferenceLineInfos(
    const LaneChangeDirection& direction, Frame* const frame) {
  std::list<std::shared_ptr<ReferenceLineInfo>> reference_line_infos_priority;
  if (direction == LaneChangeDirection::FORWARD) {
    ADEBUG << "forward, there is no lane change request";
    reference_line_infos_priority.push_back(cur_reference_line_info_);
  } else if (direction == LaneChangeDirection::LEFT) {
    if (left_reference_line_info_) {
      ADEBUG << "Left lane becomes target lane for lane change request";
      reference_line_infos_priority.push_back(left_reference_line_info_);
    } else {
      AWARN << "Left lane is not existed, so it can't become target lane";
      UpdateStatus(LaneChangeStatus::LANE_FOLLOW, current_time_, frame->ego_lane_id());
    }
    reference_line_infos_priority.push_back(cur_reference_line_info_);
  } else if (direction == LaneChangeDirection::RIGHT) {
    if (right_reference_line_info_) {
      ADEBUG << "Right lane becomes target lane for lane change request";
      reference_line_infos_priority.push_back(right_reference_line_info_);
    } else {
      AWARN << "Right lane is not existed, so it can't become target lane";
      UpdateStatus(LaneChangeStatus::LANE_FOLLOW, current_time_, frame->ego_lane_id());
    }
    reference_line_infos_priority.push_back(cur_reference_line_info_);
  }
  int i = 0;
  for (auto ref : reference_line_infos_priority) {
    ADEBUG << "Priority(" << i << ")"
           << "reference_line id = " << ref->reference_line().id();
    i++;

    // trick, limit target cruise speed avoid front near obstacle
    const double speed_avoid_static_obtacle = 3.0;
    if (internal_->planning_status().lane_change_status().status() ==
            LaneChangeStatus::LANE_CHANGE &&
        current_lane_front_obs_index_ >= 0 &&
        current_lane_closest_obs_dist_front_ < 20.0) {
      auto* obst_ptr = frame->obstacles()[current_lane_front_obs_index_];
      if (obst_ptr &&
          obst_ptr->speed() < config_.static_obstacle_speed_threshold() &&
          cur_reference_line_info_->truck_state()
                  .tractor_state()
                  .linear_velocity() < speed_avoid_static_obtacle) {
        ADEBUG << "Avoid near front obstacle, set cuise speed to 3.0";
        ref->set_cruise_speed(speed_avoid_static_obtacle);
      }
    }
    if (internal_->planning_status().lane_change_status().status() ==
            LaneChangeStatus::LANE_CHANGE_PREPARE &&
        current_lane_front_obs_index_ >= 0 &&
        current_lane_closest_obs_dist_front_ < 20.0 &&
        current_lane_closest_obs_dist_front_ > 5.0) {
      auto* obst_ptr = frame->obstacles()[current_lane_front_obs_index_];
      if (obst_ptr &&
          obst_ptr->speed() < config_.static_obstacle_speed_threshold()) {
        SLBoundary obstacle_sl_boundary;
        Obstacle* obstacle_in_ref = ref->path_decision()->Find(obst_ptr->id());
        if (obstacle_in_ref) {
          obstacle_sl_boundary = obstacle_in_ref->sl_boundary();
        }
        if (ref->reference_line().IsOnLane(obstacle_sl_boundary, 1.5)) {
          ADEBUG << "Avoid near front obstacle, set cuise speed to 0.0";
          ref->set_cruise_speed(0.1);
        }
      }
    }
  }
  frame->SetPrioritizedReferenceLineInfos(reference_line_infos_priority);
  return true;
}

bool LaneDecider::CheckLongTimeOnNonRightRoad(
    Frame* const frame, LaneChangeDirection* const direction) {
  double ego_speed =
      cur_reference_line_info_->truck_state().tractor_state().linear_velocity();
  ADEBUG << std::fixed << std::setprecision(10)
         << "non_right_lane_time_: " << non_right_lane_time_
         << ", current_time_: " << current_time_;
  double non_right_lane_running_time =
      is_on_highway_ ? config_.non_right_lane_running_time().highway()
                     : config_.non_right_lane_running_time().city();
  if (is_on_non_rightmost_lane_ && right_reference_line_info_ &&
      (current_time_ - non_right_lane_time_) > non_right_lane_running_time &&
      JudgeRightLaneEfficiencyToEgoSpeed(ego_speed, frame) &&
      !CheckRightRightLaneHasStaticObst(frame) &&
      CheckRightLaneMergeEmergencyLane(frame)) {
    *direction = LaneChangeDirection::RIGHT;
    ADEBUG << "Truck is on non-right road for a long time, need change to "
              "right lane";
    return true;
  } else {
    return false;
  }
}

bool LaneDecider::CheckChangeToRecommendedLane(
    Frame* const frame, LaneChangeDirection* const direction) {
  bool ignore_judge_efficiency = false;
  double not_on_recommended_lane_running_time =
      is_on_highway_ ? config_.not_on_recommended_lane_running_time().highway()
                     : config_.not_on_recommended_lane_running_time().city();
  if (cur_reference_line_info_->reference_line().travel_direction() ==
      pnc::TravelDirection::IN_NEGATIVE_DIRECTION) {
    not_on_recommended_lane_running_time = 1.0;
    ignore_judge_efficiency = true;
  }
  if (frame->has_right_turn_lane() &&
      !cur_reference_line_info_->reference_line().is_right_turn_lane() &&
      right_reference_line_info_ != nullptr &&
      !right_reference_line_info_->reference_line().is_right_turn_lane()) {
    not_on_recommended_lane_running_time = 1.0;
    ignore_judge_efficiency = true;
  }
  ADEBUG << "not_on_recommended_lane_time_: "
         << current_time_ - not_on_recommended_lane_time_;
  if (!is_on_recommended_lane_ &&
      (current_time_ - not_on_recommended_lane_time_) >
          not_on_recommended_lane_running_time) {
    int min_order_diff = std::numeric_limits<int>::max();
    pnc::LaneOrder ego_lane_order =
        cur_reference_line_info_->reference_line().lane_order();
    std::string ego_lane_id = frame->ego_lane_id();
    pnc::LaneOrder target_lane_order = ego_lane_order;
    std::string target_lane_id = ego_lane_id;
    auto reference_line_infos = frame->GetReferenceLineInfos();
    bool found_recommended_lane = false;
    for (auto& lane_id : frame->recommended_lane_ids()) {
      std::list<std::shared_ptr<ReferenceLineInfo>>::iterator recomm_iter =
          std::find_if(reference_line_infos.begin(), reference_line_infos.end(),
                       [&](std::shared_ptr<planning::ReferenceLineInfo>& ref) {
                         return ref->reference_line().id() == lane_id;
                       });
      if (recomm_iter == reference_line_infos.end()) {
        continue;
      }
      // Skip leader virtual trajectory reference lines to prevent target_lane_id
      auto prop_type = (*recomm_iter)->reference_line().platoon_property().type;
      if (lane_id == "9999" ||
          prop_type == PlatooningRefLineProperty::Type::LEADING_VEHICLE_CRUISE_PATH ||
          prop_type == PlatooningRefLineProperty::Type::LEADING_VEHICLE_LANE_CHANGE_PATH) {
        continue;
      }
      found_recommended_lane= true;
      pnc::LaneOrder recommended_lane_order =
          (*recomm_iter)->reference_line().lane_order();
      int order_diff = std::abs(static_cast<int>(recommended_lane_order) -
                                static_cast<int>(ego_lane_order));
      // ADEBUG << "recommended_lane_id: " << lane_id
      //        << ", order_diff: " << order_diff << ", min_order_diff: "
      //        << min_order_diff;
      if (order_diff < min_order_diff) {
        target_lane_order = recommended_lane_order;
        target_lane_id = lane_id;
        min_order_diff = order_diff;
      }
    }
    if (!found_recommended_lane) {
      ADEBUG << "not found recommended lane";
      return false;
    }
    ADEBUG << "target_lane_order: " << target_lane_order
           << ", target_lane_id: " << target_lane_id
           << ", ego_lane_order: " << ego_lane_order
           << ", ego_lane_id: " << ego_lane_id;
    if (RoadTopologyHelper::Instance()->IsOverlap(ego_lane_id,
                                                  target_lane_id)) {
      ADEBUG << "ego lane is overlapped with target recommoned lane";
      return false;
    }
    double ego_speed = cur_reference_line_info_->truck_state()
                           .tractor_state()
                           .linear_velocity();
    if (static_cast<int>(target_lane_order) <
            static_cast<int>(ego_lane_order) &&
        (ignore_judge_efficiency ||
         JudgeRightLaneEfficiencyToEgoSpeed(ego_speed, frame))) {
      *direction = LaneChangeDirection::RIGHT;
      ADEBUG << "recommonded lane is on right, efficiency is OK";
      return true;
    } else if (static_cast<int>(target_lane_order) >
                   static_cast<int>(ego_lane_order) &&
               (ignore_judge_efficiency ||
                JudgeLeftLaneEfficiencyToEgoSpeed(ego_speed, frame))) {
      *direction = LaneChangeDirection::LEFT;
      ADEBUG << "recommonded lane is on left, efficiency is OK";
      return true;
    } else {
      return false;
    }
  }
  return false;
}

void LaneDecider::CheckOnRecommendedLane(Frame* const frame) {
  std::vector<std::string> recommended_lane_ids = frame->recommended_lane_ids();
  if (recommended_lane_ids.empty()) {
    ADEBUG << "recommended_lane_ids is empty";
    is_on_recommended_lane_ = true;
    recommended_lane_direction_ = LaneChangeDirection::FORWARD;
    return;
  }
  std::string ego_lane_id = frame->ego_lane_id();
  auto iter = std::find(recommended_lane_ids.begin(),
                        recommended_lane_ids.end(), ego_lane_id);
  is_on_recommended_lane_ = (iter != recommended_lane_ids.end());
  ADEBUG << "is_on_recommended_lane_: " << is_on_recommended_lane_;
  if (is_on_recommended_lane_) {
    recommended_lane_direction_ = LaneChangeDirection::FORWARD;
    ADEBUG << "recommended_lane_direction_ is FORWARD";
    return;
  }

  int min_order_diff = std::numeric_limits<int>::max();
  pnc::LaneOrder ego_lane_order =
      cur_reference_line_info_->reference_line().lane_order();
  pnc::LaneOrder target_lane_order = ego_lane_order;
  std::string target_lane_id = ego_lane_id;
  auto reference_line_infos = frame->GetReferenceLineInfos();
  for (auto& lane_id : frame->recommended_lane_ids()) {
    std::list<std::shared_ptr<ReferenceLineInfo>>::iterator recomm_iter =
        std::find_if(reference_line_infos.begin(), reference_line_infos.end(),
                     [&](std::shared_ptr<planning::ReferenceLineInfo>& ref) {
                       return ref->reference_line().id() == lane_id;
                     });
    if (recomm_iter == reference_line_infos.end()) {
      ADEBUG << "not found recommended lane";
      return;
    }
    // Skip leader virtual trajectory reference lines to prevent target_lane_id
    auto prop_type = (*recomm_iter)->reference_line().platoon_property().type;
    if (lane_id == "9999" ||
        prop_type == PlatooningRefLineProperty::Type::LEADING_VEHICLE_CRUISE_PATH ||
        prop_type == PlatooningRefLineProperty::Type::LEADING_VEHICLE_LANE_CHANGE_PATH) {
      continue;
    }
    pnc::LaneOrder recommended_lane_order =
        (*recomm_iter)->reference_line().lane_order();
    int order_diff = std::abs(static_cast<int>(recommended_lane_order) -
                              static_cast<int>(ego_lane_order));
    // ADEBUG << "recommended_lane_id: " << lane_id
    //        << ", order_diff: " << order_diff << ", min_order_diff: "
    //        << min_order_diff;
    if (order_diff < min_order_diff) {
      target_lane_order = recommended_lane_order;
      target_lane_id = lane_id;
      min_order_diff = order_diff;
    }
  }
  ADEBUG << "target_lane_order: " << target_lane_order
         << ", target_lane_id: " << target_lane_id
         << ", ego_lane_order: " << ego_lane_order
         << ", ego_lane_id: " << ego_lane_id;
  if (RoadTopologyHelper::Instance()->IsOverlap(ego_lane_id, target_lane_id)) {
    is_on_recommended_lane_ = true;
    recommended_lane_direction_ = LaneChangeDirection::FORWARD;
    ADEBUG << "ego lane is overlapped with target recommoned lane";
    return;
  }
  if (static_cast<int>(target_lane_order) < static_cast<int>(ego_lane_order)) {
    recommended_lane_direction_ = LaneChangeDirection::RIGHT;
  } else if (static_cast<int>(target_lane_order) >
             static_cast<int>(ego_lane_order)) {
    recommended_lane_direction_ = LaneChangeDirection::LEFT;
  } else {
    recommended_lane_direction_ = LaneChangeDirection::FORWARD;
  } 
}

bool LaneDecider::CheckLaneChangeForTrafficLight(
    Frame* const frame, LaneChangeDirection* const direction) {
  std::shared_ptr<pnc::TrafficLights> traffic_lights_ptr =
      frame->GetTrafficLightsInfo();
  auto lane_change_status = internal_->planning_status().lane_change_status();
  if (lane_change_status.status() == LaneChangeStatus::LANE_CHANGE_PREPARE && lane_change_for_traffic_light_) {
    if (lane_change_status.turn_signal() == pnc::TurnSignal::TURN_LEFT) {
      *direction = LaneChangeDirection::LEFT;
    } else if (lane_change_status.turn_signal() == pnc::TurnSignal::TURN_RIGHT) {
      *direction = LaneChangeDirection::RIGHT;
    }
    return true;
  } 
  lane_change_for_traffic_light_ = false;
  
  if (traffic_lights_ptr == nullptr ||
      traffic_lights_ptr->traffic_light_size() == 0) {
    ADEBUG << "not has traffic lights";
    return false;
  }
  std::pair<double, pnc::TrafficLight::Color> cur_lane_light{
      1e6, pnc::TrafficLight::GREEN}; // (distance, color)
  std::pair<double, pnc::TrafficLight::Color> left_lane_light{
      1e6, pnc::TrafficLight::GREEN};
  std::pair<double, pnc::TrafficLight::Color> right_lane_light{
      1e6, pnc::TrafficLight::GREEN};
  for (const auto& light : traffic_lights_ptr->traffic_light()) {
    // ADEBUG << "light color: " << light.color() << ", ids: " << light.lane_ids();
    for (const auto lane_id :
         cur_reference_line_info_->reference_line().GetHdMapLaneIds()) {
      std::string current_id = lane_id;
      // ADEBUG << "current lane id: " << current_id;
      current_id += ',';
      if (light.lane_ids().find(current_id) != std::string::npos &&
          light.position().x() < cur_lane_light.first) {
        cur_lane_light.first = light.position().x();
        cur_lane_light.second = light.color();
      }
    }
    if (left_reference_line_info_ != nullptr) {
      for (const auto lane_id :
           left_reference_line_info_->reference_line().GetHdMapLaneIds()) {
        std::string left_id = lane_id;
        // ADEBUG << "left lane id: " << left_id;
        left_id += ',';
        if (light.lane_ids().find(left_id) != std::string::npos &&
            light.position().x() < left_lane_light.first) {
          left_lane_light.first = light.position().x();
          left_lane_light.second = light.color();
        }
      }
    }
    if (right_reference_line_info_ != nullptr) {
      for (const auto lane_id :
           right_reference_line_info_->reference_line().GetHdMapLaneIds()) {
        std::string right_id = lane_id;
        // ADEBUG << "right lane id: " << right_id;
        right_id += ',';
        if (light.lane_ids().find(right_id) != std::string::npos &&
            light.position().x() < right_lane_light.first) {
          right_lane_light.first = light.position().x();
          right_lane_light.second = light.color();
        }
      }
    }
  }
  if (std::get<0>(frame->nearest_stop_line()) &&
      std::get<2>(frame->nearest_stop_line()).x() < cur_lane_light.first) {
    ADEBUG << "has stop line, not lane change for traffic lights";
    return false;
  }
  ADEBUG << "current lane light: " << cur_lane_light.first <<
      ", " << pnc::TrafficLight::Color_Name(cur_lane_light.second);
  ADEBUG << "left lane light: " << left_lane_light.first <<
      ", " << pnc::TrafficLight::Color_Name(left_lane_light.second);
  ADEBUG << "right lane light: " << right_lane_light.first <<
      ", " << pnc::TrafficLight::Color_Name(right_lane_light.second);

  if (cur_lane_light.second == pnc::TrafficLight::GREEN) {
    lane_change_for_traffic_light_ = false;
    return false;
  }

  if (right_lane_light.second == pnc::TrafficLight::GREEN) {
    lane_change_for_traffic_light_ = true;
    *direction = LaneChangeDirection::RIGHT;
    ADEBUG << "current lane has red light, change to right";
    return true;
  }

  if (left_lane_light.second == pnc::TrafficLight::GREEN) {
    lane_change_for_traffic_light_ = true;
    *direction = LaneChangeDirection::LEFT;
    ADEBUG << "current lane has red light, change to left";
    return true;
  }

  return false;
}

void LaneDecider::CheckLaneOrder() {
  int effective_lane_num = (cur_reference_line_info_ ? 1 : 0) +
                        (left_reference_line_info_ ? 1 : 0) +
                        (left_left_reference_line_info_ ? 1 : 0) +
                        (right_reference_line_info_ ? 1 : 0) +
                        (right_right_reference_line_info_ ? 1 : 0);
  if (effective_lane_num < 2) {
    is_on_non_rightmost_lane_ = false;
    is_left_lane_allowed_enter_ = false;
    ADEBUG << "effective_lane_num < 2";
    return;
  }
  ego_lane_order_ = cur_reference_line_info_->reference_line().lane_order();
  if (!right_reference_line_info_) {
    ego_lane_order_ = pnc::LaneOrder::FIRST_LANE;
  } else if (!right_right_reference_line_info_) {
    ego_lane_order_ = pnc::LaneOrder::SECOND_LANE;
  } else {
    ego_lane_order_ = pnc::LaneOrder::THIRD_LANE;
  }
  ADEBUG << "effective_lane_num: " << effective_lane_num
         << ", ego_lane_order_: " << ego_lane_order_;
  const double length_threshold = 155.0;
  if (right_right_reference_line_info_) {
    if ((right_right_reference_line_info_->reference_line()
             .is_death_lane()
             .first &&
         right_right_reference_line_info_->reference_line().is_death_lane().second  <
             length_threshold) ||
        right_right_reference_line_info_->reference_line()
            .is_emergency_lane()) {
      ADEBUG << "right right lane is death lane or emergency lane";
      effective_lane_num--;
      ego_lane_order_ =
          static_cast<pnc::LaneOrder>(static_cast<int>(ego_lane_order_) - 1);
      if (right_reference_line_info_ &&
          ((right_reference_line_info_->reference_line()
                .is_death_lane()
                .first &&
            right_reference_line_info_->reference_line().is_death_lane().second  <
                length_threshold) ||
           right_reference_line_info_->reference_line().is_emergency_lane())) {
        ADEBUG << "right right lane and rigth lane both are death lane or "
                  "emergency lane";
        effective_lane_num--;
        ego_lane_order_ =
            static_cast<pnc::LaneOrder>(static_cast<int>(ego_lane_order_) - 1);
      }
    }
  } else {
    if (right_reference_line_info_ &&
        ((right_reference_line_info_->reference_line()
              .is_death_lane()
              .first &&
          right_reference_line_info_->reference_line().is_death_lane().second <
              length_threshold) ||
         right_reference_line_info_->reference_line().is_emergency_lane())) {
      ADEBUG << "right lane is death lane or emergency lane";
      effective_lane_num--;
      ego_lane_order_ =
          static_cast<pnc::LaneOrder>(static_cast<int>(ego_lane_order_) - 1);
    }
  }
  ADEBUG << "effective_lane_num: " << effective_lane_num
         << ", ego_lane_order_: " << ego_lane_order_;

  if (effective_lane_num == 2) {
    if (ego_lane_order_ == pnc::LaneOrder::FIRST_LANE) {
      is_on_non_rightmost_lane_ = false;
      is_left_lane_allowed_enter_ = true;
      ADEBUG << "TWO lanes, ego on right 1st lane, on_non_rightmost = "
             << is_on_non_rightmost_lane_ << ", left_lane_allowed = "
             << is_left_lane_allowed_enter_;
    } else {
      is_on_non_rightmost_lane_ = true;
      is_left_lane_allowed_enter_ = false;
      ADEBUG
          << "TWO lanes, ego not on right 1st lane, on_non_rightmost = "
          << is_on_non_rightmost_lane_
          << ", left_lane_allowed = " << is_left_lane_allowed_enter_;
    }
  } else if (effective_lane_num == 3) {
    if (ego_lane_order_ == pnc::LaneOrder::FIRST_LANE) {
      is_on_non_rightmost_lane_ = false;
      is_left_lane_allowed_enter_ = true;
      ADEBUG << "THREE lanes, ego on right 1st lane, on_non_rightmost = "
             << is_on_non_rightmost_lane_ << ", left_lane_allowed = "
             << is_left_lane_allowed_enter_;
    } else {
      is_on_non_rightmost_lane_ = true;
      is_left_lane_allowed_enter_ = false;
      ADEBUG << "THREE lanes, ego not on right 1st lane, on_non_rightmost = "
             << is_on_non_rightmost_lane_ << ", left_lane_allowed = "
             << is_left_lane_allowed_enter_;      
    }
  } else {
    if (ego_lane_order_ == pnc::LaneOrder::FIRST_LANE) {
      is_on_non_rightmost_lane_ = false;
      is_left_lane_allowed_enter_ = true;
      ADEBUG << ">= FOUR lanes, ego on right 1st lane, on_non_rightmost = "
             << is_on_non_rightmost_lane_ << ", left_lane_allowed = "
             << is_left_lane_allowed_enter_;
    } else if (ego_lane_order_ == pnc::LaneOrder::SECOND_LANE) {
      is_on_non_rightmost_lane_ = false;
      is_left_lane_allowed_enter_ = false;
      ADEBUG << ">= FOUR lanes, ego on right 2nd lane, on_non_rightmost = "
             << is_on_non_rightmost_lane_ << ", left_lane_allowed = "
             << is_left_lane_allowed_enter_;
    } else {
      is_on_non_rightmost_lane_ = true;
      is_left_lane_allowed_enter_ = false;
      ADEBUG << ">= FOUR lanes, ego not on right 1st or 2nd lane, "
              "on_non_rightmost = " << is_on_non_rightmost_lane_ << 
              ", left_lane_allowed = " << is_left_lane_allowed_enter_;
    }
  }
}

void LaneDecider::CheckIsOnHighway() {
  if (!cur_reference_line_info_) {
    return;
  }
  double ego_speed =
      cur_reference_line_info_->truck_state().tractor_state().linear_velocity();
  if (is_on_highway_ &&
      ego_speed < (config_.highway_speed_threshold_kph() -
                   config_.highway_speed_hysteresis_buffer_kph()) /
                      3.6) {
    is_on_highway_ = false;
    ADEBUG << "Exit highway mode.";
  }
  if (!is_on_highway_ &&
      ego_speed > (config_.highway_speed_threshold_kph() +
                   config_.highway_speed_hysteresis_buffer_kph()) /
                      3.6) {
    is_on_highway_ = true;
    ADEBUG << "Enter highway mode";
  }
}

bool LaneDecider::IsObstacleNearStopLine(Frame* const frame,
                                         const Obstacle* obstacle,
                                         double distance_thres) {
  if (!std::get<0>(frame->nearest_stop_line())) {
    return false;
  }
  const auto& reference_line = cur_reference_line_info_->reference_line();
  if (cur_reference_line_info_->reference_line().is_right_turn_lane() &&
      obstacle->speed() < config_.static_obstacle_speed_threshold()) {
    ADEBUG << "current lane is right turn";
    return false;
  }
  pnc::SLPoint stop_line_center_sl;
  if (!reference_line.XYToSL(std::get<2>(frame->nearest_stop_line()),
                             &stop_line_center_sl)) {
    return false;
  }

  pnc::SLPoint obstacle_sl;
  pnc::Vec2d obstacle_xy{obstacle->perception_obstacle().position().x(),
                         obstacle->perception_obstacle().position().y()};
  if (!reference_line.XYToSL(obstacle_xy, &obstacle_sl)) {
    return false;
  }
  double distance = obstacle_sl.s() - stop_line_center_sl.s();
  if (distance < 20.0 && distance > -distance_thres) {
    ADEBUG << "obstacle is near stop line, distance: " << distance;
    return true;
  } else {
    return false;
  }
}

bool LaneDecider::CheckAjacentOncomingLaneSafe(
    const double& ego_speed, const double& front_obst_dist,
    const double& oncoming_vehicle_dist, const Obstacle* oncoming_vehicle) {
  double heading_diff = std::fabs(
      pnc::NormalizeAngle(oncoming_vehicle->perception_obstacle().heading() -
                          pnc::TruckStateProvider::tractor_heading()));
  if (heading_diff < M_PI * 2 / 3) {
    ADEBUG << "oncoming vehicle heading_diff: " << heading_diff;
    return true;
  }
  // if (front_obst_dist < 20.0 && oncoming_vehicle_dist > 20.0) {
  //   ADEBUG << "too close to front obst, force lane change!";
  //   return true;
  // }
  if (front_obst_dist < 60.0) {
    ADEBUG << "too close to front obst, force decelarate";
    double target_speed = std::max(cur_reference_line_info_->truck_state()
                                           .tractor_state()
                                           .linear_velocity() -
                                       6.0,
                                   0.0);
    cur_reference_line_info_->set_cruise_speed(target_speed);
  }
  double ego_meeting_time = std::numeric_limits<float>::max();
  double oncoming_vehicle_meeting_time = std::numeric_limits<float>::max();
  double standstill_speed = pnc::TruckConfigProvider::GetConfig()
                                .tractor_config()
                                .max_abs_speed_when_stopped();
  if (ego_speed > standstill_speed) {
    ego_meeting_time = front_obst_dist / ego_speed;
  }
  double oncoming_vehicle_dist_to_front_obst =
      oncoming_vehicle_dist - front_obst_dist;
  ADEBUG << "oncoming_vehicle_dist_to_front_obst: "
         << oncoming_vehicle_dist_to_front_obst
         << ", oncoming speed: " << std::fabs(oncoming_vehicle->speed());
  if (std::fabs(oncoming_vehicle->speed()) > standstill_speed) {
    if (oncoming_vehicle_dist_to_front_obst > 40.0) {
      oncoming_vehicle_meeting_time = oncoming_vehicle_dist_to_front_obst /
                                      std::fabs(oncoming_vehicle->speed());
    } else {
      oncoming_vehicle_meeting_time = 0.0;
    }
  } else {
    if (oncoming_vehicle_dist_to_front_obst < 30.0) {
      oncoming_vehicle_meeting_time = 0.0;
    }
  }
  constexpr double hysteresis_time = 1.0;
  constexpr double time_threshold = 2.0;
  double time_buffer = allow_use_negative_direction_lane_
                           ? time_threshold - hysteresis_time
                           : time_threshold + hysteresis_time;
  ADEBUG << "ego_meeting_time: " << ego_meeting_time
         << ", oncoming_vehicle_meeting_time: " << oncoming_vehicle_meeting_time
         << ", time_buffer: " << time_buffer;
  if (ego_meeting_time < oncoming_vehicle_meeting_time - time_buffer) {
    ADEBUG << "ego is closer in meeting time";
    return true;
  }
  return false;
}

void LaneDecider::UpdateStatus(
    const LaneChangeStatus::Status& status_code,
    const double timestamp, const std::string& path_id) {
  LaneChangeStatus* lane_change_status =
      internal_->mutable_planning_status()->mutable_lane_change_status();

  // prepare_speed is set when stutus from lane_follow to lane_change_prepare
  if (lane_change_status->status() == LaneChangeStatus::LANE_FOLLOW &&
      status_code == LaneChangeStatus::LANE_CHANGE_PREPARE) {
    lane_change_status->set_prepare_acceleration(0);
    lane_change_status->set_prepare_speed(
        cur_reference_line_info_->cruise_speed());
    lane_change_status->set_prepare_time(0);
  }

  lane_change_status->set_timestamp(timestamp);
  lane_change_status->set_path_id(path_id);
  lane_change_status->set_status(status_code);

  if (status_code == LaneChangeStatus::LANE_FOLLOW) {
    lane_change_status->set_turn_signal(pnc::TurnSignal::TURN_NONE);
    lane_change_status->clear_change_start_point();
  } else {
    if (pre_desision_direction_ == LaneChangeDirection::LEFT) {
      lane_change_status->set_turn_signal(pnc::TurnSignal::TURN_LEFT);
    } else if (pre_desision_direction_ == LaneChangeDirection::RIGHT) {
      lane_change_status->set_turn_signal(pnc::TurnSignal::TURN_RIGHT);
    } else {
      lane_change_status->set_turn_signal(pnc::TurnSignal::TURN_NONE);
    }
    const auto& change_start_point =
        cur_reference_line_info_->reference_line().GetReferencePoint(
            plannig_start_point_.x(), plannig_start_point_.y());
    double start_x = change_start_point.x();
    double start_y = change_start_point.y();
    ADEBUG << "start_x: " << start_x << ", start_y: " << start_y;
    if (!FLAGS_use_utm_coordinate) {
      // transform change start point from vehicle to localize coordinate
      auto localize_pose = pnc::TruckStateProvider::localize_pose();
      pnc::TransformVehicleToLocalCoord(localize_pose.x, localize_pose.y,
                                        localize_pose.heading, &start_x,
                                        &start_y);
    }
    lane_change_status->mutable_change_start_point()->set_x(start_x);
    lane_change_status->mutable_change_start_point()->set_y(start_y);
  }
}

bool LaneDecider::LaneDeciderInit(Frame* const frame) {
  current_time_ = pnc::Time::NowInSeconds();

  is_on_non_rightmost_lane_ = false;
  is_left_lane_allowed_enter_ = false;
  is_on_recommended_lane_ = true;

  cur_reference_line_info_ = frame->GetCurrentReferenceLineInfo();
  left_reference_line_info_ = frame->GetLeftReferenceLineInfo();
  right_reference_line_info_ = frame->GetRightReferenceLineInfo();
  left_left_reference_line_info_ = frame->GetLeftLeftReferenceLineInfo();
  right_right_reference_line_info_ = frame->GetRightRightReferenceLineInfo();

  CheckIsOnHighway();
  ADEBUG << "Lane_decider, is_on_highway_: " << is_on_highway_;

  pnc::Vec2d truck_xy{frame->planning_start_point().path_point().x(),
                      frame->planning_start_point().path_point().y()};
  cur_reference_line_info_->reference_line().XYToSL(truck_xy, &truck_sl_);

  ADEBUG << "truck_sl_, s: " << truck_sl_.s() << ", l: " << truck_sl_.l()
         << ", cur ref line id: "
         << cur_reference_line_info_->reference_line().id();

  constexpr double lateral_offset_thres = 3.5;
  if (std::fabs(truck_sl_.l()) > lateral_offset_thres) {
    ADEBUG << "Lateral offset to cur ref line is " << truck_sl_.l() << ", larger than "
           << lateral_offset_thres;
    return false;
  }
  constexpr double longi_offset_thres = 5.0;
  if (truck_sl_.s() < cur_reference_line_info_->reference_line()
                       .reference_points().front().s() -longi_offset_thres ||
      truck_sl_.s() > cur_reference_line_info_->reference_line()
                       .reference_points().back().s() +longi_offset_thres) {
    ADEBUG << "Longi offset to cur ref line is larger than "
           << longi_offset_thres;
    return false;
  }

  truck_state_ = {truck_sl_.s(), frame->planning_start_point().v(),
                  frame->planning_start_point().a()};

  plannig_start_point_.set_x(frame->planning_start_point().path_point().x());
  plannig_start_point_.set_y(frame->planning_start_point().path_point().y());

  double front_bumper_x = truck_config_.tractor_config().length() -
      truck_config_.tractor_config().back_overhang_length();
  
  double start_point_theta = frame->planning_start_point().path_point().theta();
  pnc::Vec2d truck_front_bumper_xy{
      frame->planning_start_point().path_point().x() + front_bumper_x * std::cos(start_point_theta),
      frame->planning_start_point().path_point().y() + front_bumper_x * std::sin(start_point_theta),};
  cur_reference_line_info_->reference_line().XYToSL(truck_front_bumper_xy,
                                                    &front_bumper_sl_);

  if (!cur_reference_line_info_->reference_line().GetLaneWidth(
          front_bumper_sl_.s(), &left_lane_width_, &right_lane_width_)) {
    left_lane_width_ = 3.75 / 2.0;
    right_lane_width_ = 3.75 / 2.0;
    AWARN << "Failed to get lane width, using default lane width 3.75.";
    // return false;
  }

  //pad signal for lane_change
  pnc::TurnSignal turn_signal = frame->LaneChangeByPanel();
  bool trigger = frame->LaneChangeByPanelTriggerStatus();
  if (trigger) {
    if (turn_signal == pnc::TurnSignal::TURN_LEFT) {
      change_direction_by_paddle_ = LaneChangeDirection::LEFT;
      change_direction_enable_ = true;
    } else if (turn_signal == pnc::TurnSignal::TURN_RIGHT) {
      change_direction_by_paddle_ = LaneChangeDirection::RIGHT;
      change_direction_enable_ = true;
    } else {
      change_direction_by_paddle_ = LaneChangeDirection::FORWARD;
      change_direction_enable_ = false;
    }
  }
  // if (config_.enable_lane_change_right_by_remote_control()) {
  //   if (frame->TrafficLightLaneChangeByRemote()) {
  //     ADEBUG << "lane change left by remote control";
  //     change_direction_by_paddle_ = LaneChangeDirection::LEFT;
  //     change_direction_enable_ = true;
  //   } else {
  //     change_direction_by_paddle_ = LaneChangeDirection::FORWARD;
  //     change_direction_enable_ = false;
  //   }
  // }

  // Check lane status
  CheckLaneOrder();

  CheckOnRecommendedLane(frame);

  //system state
  hnp_work_status_ = frame->GetHNPStatus();
  GetNearObstaclesInfo(frame);

  return true;
}

bool LaneDecider::LoadLaneChangeDisJudgeScheduler() {
  pnc::Interpolation1D::DataType xy1, xy2;

  for (const auto& scheduler :
       config_.ego_speed_lane_change_dis_scheduler().scheduler()) {
    xy1.emplace_back(std::make_pair(scheduler.speed(), scheduler.ratio()));
  }

  for (const auto& scheduler :
       config_.relative_speed_lane_change_dis_scheduler().scheduler()) {
    xy2.emplace_back(std::make_pair(scheduler.speed(), scheduler.ratio()));
  }

  ego_speed_dis_thr_interpolation_table_.reset(new pnc::Interpolation1D);
  if (!ego_speed_dis_thr_interpolation_table_->Init(xy1)) {
    AERROR << "ego_speed_dis_thr_interpolation_table Fail to load ";
    return false;
  }

  relative_speed_dis_thr_interpolation_table_.reset(new pnc::Interpolation1D);
  if (!relative_speed_dis_thr_interpolation_table_->Init(xy2)) {
    AERROR << "relative_speed_dis_thr_interpolation_table Fail to load ";
    return false;
  }

  return true;
}

double LaneDecider::GetLaneChangeDistanceBySpeed(
    const double ego_speed, const double obs_speed) const {
  double distance_thr = 20.0;
  double speed_diff = ego_speed - obs_speed;
  if (ego_speed > obs_speed) {
    if (speed_diff < 2.0) {
      speed_diff = 2.0;
    }
    distance_thr =
        speed_diff * relative_speed_dis_thr_interpolation_table_->Interpolate(speed_diff) +
        ego_speed * ego_speed_dis_thr_interpolation_table_->Interpolate(ego_speed);
    ADEBUG << "relative_speed_factor: "
           << relative_speed_dis_thr_interpolation_table_->Interpolate(speed_diff); 
    ADEBUG << "relative_speed_factor_dis_thr: " 
           << speed_diff * relative_speed_dis_thr_interpolation_table_->Interpolate(speed_diff);        
    ADEBUG << "ego_speed_dis_thr_factor: " 
           << ego_speed_dis_thr_interpolation_table_->Interpolate(ego_speed);
    ADEBUG << "ego_speed_dis_thr: " 
           << ego_speed * ego_speed_dis_thr_interpolation_table_->Interpolate(ego_speed);
  } else {
    distance_thr = ego_speed * ego_speed_dis_thr_interpolation_table_->Interpolate(ego_speed);
  }
  ADEBUG << "lane change distance = " << distance_thr;
  if (distance_thr < config_.min_dis_thr()) {
    distance_thr = config_.min_dis_thr();
  } else if (distance_thr > config_.max_dis_thr()) {
    distance_thr = config_.max_dis_thr();
  }
  ADEBUG << "lane change distance with limit = " << distance_thr;
  return distance_thr;
}

void LaneDecider::SystemStatusTreatment(Frame* const frame) {
  static bool is_hnp_work_status_first_run = true;
  if ((last_hnp_work_status_ == pnc::HNPStatus::HNP_CONTROL || last_hnp_work_status_ == pnc::HNPStatus::HNP_MRM_1) && 
      (hnp_work_status_ != pnc::HNPStatus::HNP_CONTROL && hnp_work_status_ != pnc::HNPStatus::HNP_MRM_1)) {
    is_hnp_work_status_first_run = true;
  }
  
  ADEBUG << "hnp_work_status: " << hnp_work_status_;
  if (hnp_work_status_ == pnc::HNPStatus::HNP_CONTROL || hnp_work_status_ == pnc::HNPStatus::HNP_MRM_1) {
    if (is_hnp_work_status_first_run) {
      UpdateStatus(LaneChangeStatus::LANE_FOLLOW, current_time_, frame->ego_lane_id());
      is_hnp_work_status_first_run = false;
      reckless_lane_change_ = false;
      ignore_target_lane_front_obst_ = false;
    }
    if (!is_on_non_rightmost_lane_) {
      non_right_lane_time_ = pnc::Time::NowInSeconds();
    }
    if (is_on_recommended_lane_) {
      not_on_recommended_lane_time_ = pnc::Time::NowInSeconds();
    }
  } else {
    UpdateStatus(LaneChangeStatus::LANE_FOLLOW, current_time_, frame->ego_lane_id());
    non_right_lane_time_ = pnc::Time::NowInSeconds();
    not_on_recommended_lane_time_ = pnc::Time::NowInSeconds();
    reckless_lane_change_ = false;
    ignore_target_lane_front_obst_ = false;
  }
  last_hnp_work_status_ = hnp_work_status_;
}

bool LaneDecider::CheckPlatoonInSameLane(Frame* const frame) {
  std::string leader_lane_id = LeadVehicle::Instance()->is_valided()
                                   ? LeadVehicle::Instance()->lane_id()
                                   : "";
  const auto& cur_refrence_line_info = frame->GetCurrentReferenceLineInfo();
  const ReferenceLine cur_reference_line =
      cur_refrence_line_info->reference_line();

  pnc::Vec2d leader_xy(LeadVehicle::Instance()
                           ->obstacle_ptr()
                           ->perception_obstacle()
                           .position()
                           .x(),
                       LeadVehicle::Instance()
                           ->obstacle_ptr()
                           ->perception_obstacle()
                           .position()
                           .y());
  pnc::SLPoint leader_sl;
  cur_reference_line.XYToSL(leader_xy, &leader_sl);

  pnc::LaneMarkingType ego_left_lane_marker, ego_right_lane_marker;
  cur_reference_line.GetLaneMarkingType(
      truck_sl_.s(), &ego_left_lane_marker, &ego_right_lane_marker);
  if ((ego_left_lane_marker == pnc::LaneMarkingType::LBR_MARKING_VIRTUAL ||
       ego_right_lane_marker == pnc::LaneMarkingType::LBR_MARKING_VIRTUAL) &&
      !is_on_highway_) {
    ADEBUG << "current lane is virtual lane, not check platoon in same lane";
    return true;
  }

  auto reference_line_infos = frame->GetReferenceLineInfos();
  std::list<std::shared_ptr<ReferenceLineInfo>>::iterator leader_iter =
      std::find_if(reference_line_infos.begin(), reference_line_infos.end(),
                   [&](std::shared_ptr<planning::ReferenceLineInfo>& ref) {
                     return ref->reference_line().id() == leader_lane_id;
                   });
  if (leader_iter == reference_line_infos.end() && leader_lane_id != "") {
    return true;
  }
  if (cur_refrence_line_info) {
    std::string ego_lane_id = cur_refrence_line_info->reference_line().id();

    if (leader_lane_id == "" || leader_lane_id == ego_lane_id) {
      ADEBUG << "lateral diff between ego and leader: "
             << std::fabs(truck_sl_.l() - leader_sl.l());
      if (!is_platoon_in_same_lane_) {
        if (std::fabs(truck_sl_.l() - leader_sl.l()) < 0.5) {
          ADEBUG << "leader_lane_id == ego_lane_id, lateral diff < 0.5, platoon in same lane";
          return true;
        } else {
          ADEBUG << "leader_lane_id == ego_lane_id, lateral diff > 0.5, platoon not in same lane";
          return false;
        }
      } else {
        ADEBUG << "leader_lane_id == ego_lane_id, platoon in same lane";
        return true;
      }
    } else {
      if (RoadTopologyHelper::Instance()->IsOverlap(leader_lane_id,
                                                    ego_lane_id)) {
        auto overlap_type = RoadTopologyHelper::Instance()->OverlapType(
            leader_lane_id, ego_lane_id);
        if (overlap_type == OverlapInfo::Type::KMerge ||
            overlap_type == OverlapInfo::Type::KCross) {
          if (std::fabs(truck_sl_.l() - leader_sl.l()) < 0.5) {
            return true;
          }
        }
        if (overlap_type == OverlapInfo::Type::kSplit) {
          auto reference_line_infos = frame->GetReferenceLineInfos();
          std::list<std::shared_ptr<ReferenceLineInfo>>::iterator leader_iter =
              std::find_if(
                  reference_line_infos.begin(), reference_line_infos.end(),
                  [&](std::shared_ptr<planning::ReferenceLineInfo>& ref) {
                    return ref->reference_line().id() == leader_lane_id;
                  });
          if (leader_iter != reference_line_infos.end() && *leader_iter != nullptr) {
            pnc::Vec2d truck_xy{frame->planning_start_point().path_point().x(),
                                frame->planning_start_point().path_point().y()};
            pnc::SLPoint truck_sl;
            (*leader_iter)->reference_line().XYToSL(truck_xy, &truck_sl);
            if (RoadTopologyHelper::Instance()->HasOverlap(ego_lane_id,
                                                           truck_sl_.s()) &&
                RoadTopologyHelper::Instance()->HasOverlap(leader_lane_id,
                                                           truck_sl.s())) {                                          
              return true;
            }
          }
        }
      }
      if (std::fabs(truck_sl_.l() - leader_sl.l()) < 1.2) {
        return true;
      }
    }
  }
  return false;
}

bool LaneDecider::IsChangeSuccessByFrontBumperPos(
    const LaneChangeDirection& direction) {
  double lane_change_sucess_judge_dis = last_left_lane_width_;
  if (direction == LaneChangeDirection::LEFT) {
    lane_change_sucess_judge_dis =
        last_left_lane_width_ - config_.lane_change_sucess_judge_buffer();
  } else if (direction == LaneChangeDirection::RIGHT) {
    lane_change_sucess_judge_dis =
        last_right_lane_width_ - config_.lane_change_sucess_judge_buffer();
  }
  ADEBUG << "last bumper l = " << last_front_bumper_sl_.l();
  ADEBUG << "lane change sucess judge distance = "
         << lane_change_sucess_judge_dis;
  if (std::fabs(last_front_bumper_sl_.l()) < lane_change_sucess_judge_dis) {
    return false;
  }
  return true;
}

void LaneDecider::FindLeaderTargetLaneId() {
  if (!LeadVehicle::Instance()->is_valided() ||
      !is_leader_lane_change_) {
    ADEBUG << "leader is invalid or not lane-changing";
    leader_target_lane_id_ = "";
    return;
  }
  std::string leader_lane_id_before_lane_change =
      LeadVehicle::Instance()->lane_id_before_lane_change();
  std::string leader_lane_id = LeadVehicle::Instance()->lane_id();
  if (leader_lane_id_before_lane_change.empty() && leader_lane_id.empty()) {
    ADEBUG << "leader lane id is empty";
    leader_target_lane_id_ = "";
    return;
  } else if (leader_lane_id_before_lane_change.empty()) {
    leader_lane_id_before_lane_change = leader_lane_id;
  }

  std::vector<std::string> lane_ids{
      right_right_reference_line_info_ != nullptr ? right_right_reference_line_info_->reference_line().id() : "",
      right_reference_line_info_ != nullptr ? right_reference_line_info_->reference_line().id() : "",
      cur_reference_line_info_ != nullptr ? cur_reference_line_info_->reference_line().id() : "",
      left_reference_line_info_ != nullptr ? left_reference_line_info_->reference_line().id() : "",
      left_left_reference_line_info_ != nullptr ? left_left_reference_line_info_->reference_line().id() : ""};

  pnc::TurnSignal leader_change_direction =
      LeadVehicle::Instance()->lane_change_direction();
  pnc::TurnSignal leader_last_lane_change_direction =
      LeadVehicle::Instance()->last_lane_change_direction();
  ADEBUG << "leader_change_direction: " << leader_change_direction
         << ", leader_last_lane_change_direction: "
         << leader_last_lane_change_direction;

  if (!leader_target_lane_id_.empty()) {
    auto it =
        std::find(lane_ids.begin(), lane_ids.end(), leader_target_lane_id_);
    if (it != lane_ids.end() &&
        leader_change_direction == leader_last_lane_change_direction) {
      ADEBUG << "leader already has target lane id: " << leader_target_lane_id_;
      return;
    }
  }

  auto iter = std::find(lane_ids.begin(), lane_ids.end(),
                        leader_lane_id_before_lane_change);
  if (iter == lane_ids.end()) {
    ADEBUG << "cannot find leader_lane_id_before_lane_change, use current "
              "leader lane id";
    iter = std::find(lane_ids.begin(), lane_ids.end(),
                     LeadVehicle::Instance()->lane_id());
    if (iter == lane_ids.end()) {
      ADEBUG << "cannot find leader_lane_id";
      leader_target_lane_id_ = "";
      return;
    }
  }

  if (leader_change_direction == pnc::TurnSignal::TURN_LEFT) {
    if (iter + 1 != lane_ids.end()) {
      leader_target_lane_id_ = *(iter + 1);
    }
  } else if (leader_change_direction == pnc::TurnSignal::TURN_RIGHT) {
    if (iter != lane_ids.begin()) {
      leader_target_lane_id_ = *(iter - 1);
    }
  }
}

bool LaneDecider::IsADCInRightTurn(Frame* const frame) {
  bool is_in_right_turn = false;
  for (const auto& line_info : frame->GetReferenceLineInfos()) {
    if (!line_info) {
      continue;
    }
    pnc::Vec2d truck_xy{frame->planning_start_point().path_point().x(),
                        frame->planning_start_point().path_point().y()};
    pnc::SLPoint truck_sl;
    line_info->reference_line().XYToSL(truck_xy, &truck_sl);
    double distance = 0.0;
    line_info->reference_line().DistanceToTurn(truck_sl.s(), &distance);
    constexpr double buffer = 40.0;
    if (distance > -buffer && distance < buffer) {
      is_in_right_turn = true;
      break;
    }
  }
  return is_in_right_turn;
}

bool LaneDecider::IsInUTurn() {
  if (cur_reference_line_info_ == nullptr) {
    return false;
  }
  double dis;
  cur_reference_line_info_->reference_line().DistanceToUTurn(truck_sl_.s(),
                                                             &dis);
  if (dis < 20.0) {
    return true;
  }
  return false;
}

void LaneDecider::DirectionDebugLog(
    const LaneChangeDirection& direction) const {
  switch (direction) {
    case LaneChangeDirection::FORWARD:
      ADEBUG << "FORWARD";
      break;
    case LaneChangeDirection::LEFT:
      ADEBUG << "LEFT";
      break;
    case LaneChangeDirection::RIGHT:
      ADEBUG << "RIGHT";
      break;
    default:
      ADEBUG << "FORWARD";
      break;
  }
}

}  // namespace planning
}  // namespace deepway
