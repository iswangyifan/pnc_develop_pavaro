/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "planning/common/planning_gflags/planning_gflags.h"
#include "planning/common/util/util.h"
#include "planning/scenarios/road_change/road_change_stage.h"

#include "common/time/time.h"
#include "common/logger/logger.h"

namespace deepway {
namespace planning {

RoadChangeStage::RoadChangeStage(
    const pnc::StageConfig& config,
    std::shared_ptr<PlanningInternal>& internal)
    : Stage(config, internal) {
  if (config.has_lane_decider_config()) {
    lane_decider_ptr_.reset(new LaneDecider(config_.lane_decider_config(), internal_));
  } else {
    lane_decider_ptr_.reset(new LaneDecider(internal_));
  }
}

Stage::Status RoadChangeStage::Process(Frame* frame) {
  Stage::Process(frame);
  internal_->mutable_planning_status()->clear_path_point_to_pass_through();
  auto lane_ids = frame->LanesToChangePoint();
  auto target_lane_id = frame->ego_lane_id();
  auto ego_iter =
      std::find(lane_ids.begin(), lane_ids.end(), frame->ego_lane_id());
  if (ego_iter != lane_ids.end() && ego_iter != lane_ids.end() - 1) {
    target_lane_id = *std::next(ego_iter);
  }  
  const double lane_segment = 500;
  int lanes_to_target = std::distance(ego_iter, lane_ids.end() - 1);
  auto change_point_dist = frame->DistToChangePoint();
  bool near = lanes_to_target > 0 &&
              change_point_dist <= lane_segment * lanes_to_target;
  if(!lane_decider_ptr_->Process(target_lane_id, near, frame)) {
    return Stage::Status::ERROR;
  }
  auto reference_line_infos = frame->GetPrioritizedReferenceLineInfos();
  if (near) {
    auto current_lane_remain =
        change_point_dist - lane_segment * (lanes_to_target - 1);
    if (current_lane_remain < 0) {
      AERROR << "RoadChange: missing: lanes_to_target: " << lanes_to_target
             << " current_lane_remain: " << current_lane_remain;
      // TODO(tony): what action should we do here?
    }
    auto self_ref_line_info = reference_line_infos.back();

    pnc::Vec2d truck_xy(frame->truck_state().tractor_state().x(),
                        frame->truck_state().tractor_state().y());
    pnc::SLPoint truck_sl;
    const double truck_s =
        self_ref_line_info->reference_line().XYToSL(truck_xy, &truck_sl)
            ? truck_sl.s() : 25;

    const double stop_margin = 10.0;
    const std::string stop_id =
        "830000" + self_ref_line_info->reference_line().id();
    auto stop_s = std::max(0.0, truck_s + current_lane_remain - stop_margin);
    // TODO(tony): stop_s = 0 trajectory fallback will not stop
    if (-1 == planning::util::BuildStopDecision(stop_id, stop_s, 0.0, frame,
                                                self_ref_line_info)) {
      AERROR << "RoadChange : BuildStopDecision error!";
    }

    auto speed = std::min(
        // FLAGS_road_change_cruise_speed,
        5.55,
        self_ref_line_info->reference_line().GetSpeedLimitFromS(stop_s));
    self_ref_line_info->set_cruise_speed(speed);

    if (reference_line_infos.size() > 1) {
      auto target_ref_line_info = reference_line_infos.front();
      auto through_s = stop_s + stop_margin;
      const auto& through_point =
          target_ref_line_info->reference_line().GetReferencePoint(through_s);
      auto through = internal_->mutable_planning_status()
                         ->mutable_path_point_to_pass_through();
      through->set_x(through_point.x());
      through->set_y(through_point.y());
      through->set_theta(through_point.theta());
      ADEBUG << "RoadChange : set through point! " << through->ShortDebugString();

      speed = std::min(
          FLAGS_road_change_cruise_speed,
          target_ref_line_info->reference_line().GetSpeedLimitFromS(through_s));
      target_ref_line_info->set_cruise_speed(speed);
    }
  }
  const double now_time = frame->planning_start_time();
  for (auto& reference_line_info : reference_line_infos) {
    bool status = ProcessTaskOnReferenceLine(reference_line_info, frame);
    if (internal_->planning_status().lane_change_status().status() == LaneChangeStatus::LANE_CHANGE && 
        !status) {
      ADEBUG << "RoadChange : update status lane_change to lane_follow";
      UpdateStatus(LaneChangeStatus::LANE_FOLLOW, now_time, reference_line_info->path_id());
      continue;
    }
    if (status) {
      return Stage::Status::PROCESSING;
    } else {
      UpdateStatus(LaneChangeStatus::LANE_FOLLOW, now_time, reference_line_info->path_id());
      return Stage::Status::ERROR;
    }
  }
  return Stage::Status::ERROR;
}

void RoadChangeStage::UpdateStatus(
    const LaneChangeStatus::Status status_code,
    const double timestamp,
    const std::string& path_id) {
  LaneChangeStatus* lane_change_status = internal_->mutable_planning_status()
                                             ->mutable_lane_change_status();
  lane_change_status->set_timestamp(timestamp);
  lane_change_status->set_path_id(path_id);
  lane_change_status->set_status(status_code);
}

} // namespace planning
} // namespace deepway