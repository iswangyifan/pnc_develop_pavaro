/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "scenarios/emergency_stop/stage_recenter.h"

#include "common/time/time.h"
#include "common/logger.h"
#include "common/truck_state/truck_state_provider.h"
#include "platoon/lead_vehicle.h"
#include "platoon/target_vehicle.h"
#include "common/planning_gflags/planning_gflags.h"

namespace deepway {
namespace planning {

EmergencyStopStageRecenter::EmergencyStopStageRecenter(
    const pnc::StageConfig& config, std::shared_ptr<PlanningInternal>& internal)
    : Stage(config, internal) {}

Stage::Status EmergencyStopStageRecenter::Process(
    Frame* frame, DiscretizedTrajectory* const adc_trajectory) {
  Stage::Process(frame, adc_trajectory);
  
  auto reference_line_info = frame->GetCurrentReferenceLineInfo();
  if (!IsCurReferenceLineUsable(frame)) {
    if (LeadVehicle::Instance()->is_valided() &&
        frame->GetPlatoonLeaderReferenceLineInfo()) {
      reference_line_info = frame->GetPlatoonLeaderReferenceLineInfo();
    } else if (FLAGS_enable_vehicle_follow_scenario &&
               TargetVehicle::Instance()->has_target_vehicle() &&
               frame->GetSocialTargetVehicleReferenceLineInfo()) {
      reference_line_info = frame->GetSocialTargetVehicleReferenceLineInfo();
    } else {
      AERROR << "not has usable reference line";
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

  const double ego_speed =
      reference_line_info->truck_state().tractor_state().linear_velocity();
  if (ego_speed <= pnc::TruckConfigProvider::GetConfig()
                            .tractor_config().max_abs_speed_when_stopped()) {
    ADEBUG << "ego_speed[" << ego_speed << "] <= max_abs_speed_when_stopped["
           << pnc::TruckConfigProvider::GetConfig()
                            .tractor_config().max_abs_speed_when_stopped()
           << "], go to final stage";
    return GoToFinalStage();
  }

  return Stage::Status::PROCESSING;
}

Stage::Status EmergencyStopStageRecenter::FinishStage() {
  next_stage_type_ = pnc::StageType::EMERGENCY_STOP_APPROACH;
  return Stage::Status::FINISHED;
}

Stage::Status EmergencyStopStageRecenter::GoToFinalStage() {
  next_stage_type_ = pnc::StageType::EMERGENCY_STOP_STANDBY;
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

bool EmergencyStopStageRecenter::IsCurReferenceLineUsable(Frame* const frame) {
  auto planning_start_point = frame->planning_start_point();
  auto cur_ref_line_info = frame->GetCurrentReferenceLineInfo();
  if (!cur_ref_line_info) {
    return false;
  }
  pnc::SLPoint start_sl;
  cur_ref_line_info->reference_line().XYToSL(
      pnc::Vec2d(planning_start_point.path_point().x(),
                 planning_start_point.path_point().y()),
      &start_sl);

  constexpr double front_length_thres = 10.0;
  double front_length =
      cur_ref_line_info->reference_line().reference_points().back().s() -
      start_sl.s();
  if (front_length < front_length_thres) {
    ADEBUG << "Cur ref line is short, front_length is " << front_length
           << ", shorter than " << front_length_thres;
    return false;
  }

constexpr double lateral_offset_thres = 3.5;
  if (std::fabs(start_sl.l()) > lateral_offset_thres) {
    ADEBUG << "Lateral offset to cur ref line is " << start_sl.l()
           << ", larger than " << lateral_offset_thres;
    return false;
  }
  constexpr double longi_offset_thres = 5.0;
  if (start_sl.s() < cur_ref_line_info->reference_line()
                       .reference_points().front().s() - longi_offset_thres ||
      start_sl.s() > cur_ref_line_info->reference_line()
                       .reference_points().back().s() + longi_offset_thres) {
    ADEBUG << "Longi offset to cur ref line is larger than "
           << longi_offset_thres;
    return false;
  }

  return true;
}

} // namespace planning
} // namespace deepway