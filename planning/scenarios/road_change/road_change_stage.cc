/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "planning/common/planning_gflags/planning_gflags.h"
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
  auto lane_ids = frame->LanesToChangePoint();
  auto target_lane_id = frame->ego_lane_id();
  auto ego_iter =
      std::find(lane_ids.begin(), lane_ids.end(), frame->ego_lane_id());
  if (ego_iter != lane_ids.end() && ego_iter != lane_ids.end() - 1) {
    target_lane_id = *std::next(ego_iter);
  }
  bool lane_decider_status = lane_decider_ptr_->Process(target_lane_id, frame);
  if(!lane_decider_status) {
    return Stage::Status::ERROR;
  }
  auto reference_line_infos = frame->GetPrioritizedReferenceLineInfos();
  if (reference_line_infos.size() > 1 &&
      frame->DistToChangePoint() <
          500 * std::distance(ego_iter, lane_ids.end() - 1)) { // todo by tony: more information from map
    reference_line_infos.pop_back();
  }
  const double now_time = frame->planning_start_time();
  for (auto& reference_line_info : reference_line_infos) {
    // auto speed =
    //     std::min(FLAGS_road_change_cruise_speed,
    //              reference_line_info->reference_line().GetSpeedLimitFromS(0.0));
    // reference_line_info->set_cruise_speed(speed);
    bool status = ProcessTaskOnReferenceLine(reference_line_info, frame);
    if (internal_->planning_status().lane_change_status().status() == LaneChangeStatus::LANE_CHANGE && 
        !status) {
      ADEBUG << "update status lane_change to lane_follow";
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