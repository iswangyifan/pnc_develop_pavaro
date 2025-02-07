/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "scenarios/platoon/platoon_follow_stage.h"

#include "common/time/time.h"
#include "common/logger/logger.h"

namespace deepway {
namespace planning {

PlatoonFollowStage::PlatoonFollowStage(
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

Stage::Status PlatoonFollowStage::Process(
    Frame* frame, DiscretizedTrajectory* const adc_trajectory) {
  Stage::Process(frame, adc_trajectory);
  bool lane_decider_status = lane_decider_ptr_->PlatooningProcess(frame);
  if(!lane_decider_status) {
    return Stage::Status::ERROR;
  }
  auto reference_line_infos = frame->GetPrioritizedReferenceLineInfos();
  if (reference_line_infos.empty()) {
    return Stage::Status::ERROR;
  }
  auto reference_line_info = reference_line_infos.front();
  if (!reference_line_info) {
    return Stage::Status::ERROR;
  }

  bool status = ProcessTaskOnReferenceLine(reference_line_info, frame);

  if (!SelectPlannedTrajectory(frame, adc_trajectory)) {
    AERROR << "Counld not get planned trajectory";
    return Stage::Status::ERROR;
  }

  if (status) {
    bool lane_break_decider_status = lane_break_decider_ptr_->Process(frame);
    if (!lane_break_decider_status) {
      return Stage::Status::ERROR;
    }

    auto cur_reference_line_info = frame->GetCurrentReferenceLineInfo();
    auto leader_reference_line_info = frame->GetPlatoonLeaderReferenceLineInfo();
    if (leader_reference_line_info && cur_reference_line_info &&
        LeadVehicle::Instance()->is_valided() &&
        cur_reference_line_info->reference_line().id() ==
            reference_line_info->reference_line().id() &&
        LeadVehicle::Instance()->is_lane_change()) {
      return FinishStage();
    }

    return Stage::Status::PROCESSING;
  } else {
    return Stage::Status::ERROR;
  }

  return Stage::Status::ERROR;
}

void PlatoonFollowStage::UpdateStatus(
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

Stage::Status PlatoonFollowStage::FinishStage() {
  ADEBUG << "PlatoonFollowStage --> PlatoonAutonomousFollowStage";
  next_stage_type_ = pnc::StageType::PLATOON_AUTONOMOUS_FOLLOW_STAGE;
  return Stage::Status::FINISHED;
}

} // namespace planning
} // namespace deepway