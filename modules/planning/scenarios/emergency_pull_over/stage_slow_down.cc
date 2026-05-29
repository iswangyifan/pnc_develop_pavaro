/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "scenarios/emergency_pull_over/stage_slow_down.h"

#include "common/time/time.h"
#include "common/logger.h"
#include "common/planning_gflags/planning_gflags.h"
#include "platoon/lead_vehicle.h"
#include "platoon/target_vehicle.h"

namespace deepway {
namespace planning {

constexpr double kSpeedTolarence = 1.0;

EmergencyPullOverStageSlowDown::EmergencyPullOverStageSlowDown(
    const pnc::StageConfig& config, std::shared_ptr<PlanningInternal>& internal)
    : Stage(config, internal) {
  lane_break_decider_ptr_.reset(new LaneBreakDecider(internal_));
}

Stage::Status EmergencyPullOverStageSlowDown::Process(
    Frame* frame, DiscretizedTrajectory* const adc_trajectory) {
  Stage::Process(frame, adc_trajectory);
  auto reference_line_info = frame->GetCurrentReferenceLineInfo();
  if (reference_line_info == nullptr) {
    if (LeadVehicle::Instance()->is_valided() &&
        frame->GetPlatoonLeaderReferenceLineInfo()) {
      reference_line_info = frame->GetPlatoonLeaderReferenceLineInfo();
    } else if (FLAGS_enable_vehicle_follow_scenario &&
               TargetVehicle::Instance()->has_target_vehicle() &&
               frame->GetSocialTargetVehicleReferenceLineInfo()) {
      reference_line_info = frame->GetSocialTargetVehicleReferenceLineInfo();
    } else {
      AERROR << "Current ref line is nullptr";
      return Stage::Status::ERROR;
    }
  }

  const double target_slow_down_speed =
      scenario_config_->emergency_pull_over_config().target_slow_down_speed();
  reference_line_info->set_cruise_speed(target_slow_down_speed);

  bool status = ProcessTaskOnReferenceLine(reference_line_info, frame);
  if (!status) {
    AERROR << "EmergencyPullOverStageSlowDown planning error";
  }

  if (!SelectPlannedTrajectory(frame, adc_trajectory)) {
    AERROR << "Counld not get planned trajectory";
    return Stage::Status::ERROR;
  }

  if (status) {
    bool lane_break_decider_status = lane_break_decider_ptr_->Process(frame);
    if (!lane_break_decider_status) {
      return Stage::Status::ERROR;
    }
  }

  const double ego_speed =
      reference_line_info->truck_state().tractor_state().linear_velocity();
  if (ego_speed - target_slow_down_speed <= kSpeedTolarence) {
    ADEBUG << "ego_speed[" << ego_speed << "] <= target_slow_down_speed["
           << target_slow_down_speed << "] + kSpeedTolarence["
           << kSpeedTolarence << "], slow down stage finished";
    return FinishStage();
  }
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

Stage::Status EmergencyPullOverStageSlowDown::FinishStage() {
  auto* pull_over_status = internal_->mutable_planning_status()
                               ->mutable_emergency_pull_over_status();
  pull_over_status->set_plan_pull_over_path(true);

  next_stage_type_ = pnc::StageType::EMERGENCY_PULL_OVER_APPROACH;
  return Stage::Status::FINISHED;
}

Stage::Status EmergencyPullOverStageSlowDown::GoToFinalStage() {
  next_stage_type_ = pnc::StageType::EMERGENCY_PULL_OVER_STANDBY;
  return Stage::Status::FINISHED;
}


} // namespace planning
} // namespace deepway