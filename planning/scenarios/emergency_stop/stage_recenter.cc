/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "scenarios/emergency_stop/stage_recenter.h"

#include "common/time/time.h"
#include "common/logger/logger.h"
#include "common/truck_state/truck_state_provider.h"
#include "platoon/lead_vehicle.h"
#include "platoon/target_vehicle.h"

namespace deepway {
namespace planning {

EmergencyStopStageRecenter::EmergencyStopStageRecenter(
    const pnc::StageConfig& config, std::shared_ptr<PlanningInternal>& internal)
    : Stage(config, internal) {}

Stage::Status EmergencyStopStageRecenter::Process(
    Frame* frame, DiscretizedTrajectory* const adc_trajectory) {
  Stage::Process(frame, adc_trajectory);
  
  auto reference_line_info = frame->GetCurrentReferenceLineInfo();
  if (reference_line_info == nullptr) {
    if (LeadVehicle::Instance()->is_valided() &&
        frame->GetPlatoonLeaderReferenceLineInfo()) {
      reference_line_info = frame->GetPlatoonLeaderReferenceLineInfo();
    } else if (TargetVehicle::Instance()->has_target_vehicle() &&
               frame->GetSocialTargetVehicleReferenceLineInfo()) {
      reference_line_info = frame->GetSocialTargetVehicleReferenceLineInfo();
    } else {
      AERROR << "Current ref line is nullptr";
      return Stage::Status::ERROR;
    }
  }
  ADEBUG << "Current ref line id:" << reference_line_info->path_id();
  const double now_time = frame->planning_start_time();
  UpdateStatus(LaneChangeStatus::LANE_FOLLOW, now_time,
               reference_line_info->path_id());
  bool status = ProcessTaskOnReferenceLine(reference_line_info, frame);
  if (!status) {
    AERROR << "EmergencyStopStageRecenter planning error";
  }

  if (!SelectPlannedTrajectory(frame, adc_trajectory)) {
    AERROR << "Counld not get planned trajectory";
    return Stage::Status::ERROR;
  }

  pnc::SLPoint truck_sl;
  reference_line_info->reference_line().XYToSL(
      {frame->planning_start_point().path_point().x(),
       frame->planning_start_point().path_point().y()},
      &truck_sl);
  if (std::fabs(truck_sl.l()) <= scenario_config_->emergency_stop_config()
                                    .center_line_offset_threshold()) {
    ADEBUG << "ego_l[" << truck_sl.l() << "] <= center_line_offset_threshold["
           << scenario_config_->emergency_stop_config()
                  .center_line_offset_threshold()
           << "], recenter stage finished";

    return FinishStage();
  }

  return Stage::Status::PROCESSING;
}

Stage::Status EmergencyStopStageRecenter::FinishStage() {
  next_stage_type_ = pnc::StageType::EMERGENCY_STOP_APPROACH;
  return Stage::Status::FINISHED;
}

void EmergencyStopStageRecenter::UpdateStatus(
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