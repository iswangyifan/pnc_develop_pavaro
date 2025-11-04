/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "scenarios/adaptive_cruise/adaptive_cruise_stage.h"

#include "common/time/time.h"
#include "common/logger/logger.h"

namespace deepway {
namespace planning {

AdaptiveCruiseStage::AdaptiveCruiseStage(
    const pnc::StageConfig& config,
    std::shared_ptr<PlanningInternal>& internal)
    : Stage(config, internal) {
  if (config.has_lane_decider_config()) {
    lane_decider_ptr_.reset(new LaneDecider(config_.lane_decider_config(), internal_));
  } else {
    lane_decider_ptr_.reset(new LaneDecider(internal_));
  }
  lane_break_decider_ptr_.reset(new LaneBreakDecider(internal_));
}

Stage::Status AdaptiveCruiseStage::Process(
    Frame* frame, DiscretizedTrajectory* const adc_trajectory) {
  Stage::Process(frame, adc_trajectory);
  // TODO(wsy): add lane decider process for adaptive cruise
  bool lane_decider_status = lane_decider_ptr_->Process(frame);
  if (!lane_decider_status) {
    return Stage::Status::ERROR;
  }
  auto reference_line_infos = frame->GetPrioritizedReferenceLineInfos();
  const double now_time = frame->planning_start_time();
  for (auto& reference_line_info : reference_line_infos) {
    bool status = ProcessTaskOnReferenceLine(reference_line_info, frame);
    if (!status) {
      UpdateStatus(LaneChangeStatus::LANE_FOLLOW, now_time,
                   reference_line_info->path_id());
      ADEBUG << "ProcessTaskOnReferenceLine failed";
      continue;
    } else {
      bool lane_break_decider_status = lane_break_decider_ptr_->Process(frame);
      if (!lane_break_decider_status) {
        return Stage::Status::ERROR;
      }
      if (SelectPlannedTrajectory(frame, adc_trajectory)) {
        return Stage::Status::PROCESSING;
      } else {
        continue;
      }
    }
  }
  return Stage::Status::ERROR;
}

void AdaptiveCruiseStage::UpdateStatus(
    const LaneChangeStatus::Status status_code,
    const double timestamp,
    const std::string& path_id) {
  LaneChangeStatus* lane_change_status = internal_->mutable_planning_status()
                                             ->mutable_lane_change_status();
  lane_change_status->set_timestamp(timestamp);
  lane_change_status->set_path_id(path_id);
  lane_change_status->set_status(status_code);
  lane_change_status->set_turn_signal(pnc::TurnSignal::TURN_NONE);
}

} // namespace planning  
} // namespace deepway