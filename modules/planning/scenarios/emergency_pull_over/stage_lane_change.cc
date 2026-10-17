/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "scenarios/emergency_pull_over/stage_lane_change.h"
#include "scenarios/emergency_pull_over/emergency_pull_over_scenario.h"

#include "common/time/time.h"
#include "common/logger.h"
#include "common/truck_state/truck_state_provider.h"
#include "platoon/lead_vehicle.h"
#include "platoon/target_vehicle.h"
#include "common/planning_gflags/planning_gflags.h"

namespace deepway {
namespace planning {

constexpr double kInLaneOffset = 0.8;

EmergencyPullOverStageLaneChange::EmergencyPullOverStageLaneChange(
    const pnc::StageConfig& config, std::shared_ptr<PlanningInternal>& internal)
    : Stage(config, internal) {
  if (config.has_lane_decider_config()) {
    lane_decider_ptr_.reset(
        new LaneDecider(config_.lane_decider_config(), internal_));
  } else {
    lane_decider_ptr_.reset(new LaneDecider(internal_));
  }
  lane_break_decider_ptr_.reset(new LaneBreakDecider(internal_));
}

Stage::Status EmergencyPullOverStageLaneChange::Process(
    Frame* frame, DiscretizedTrajectory* const adc_trajectory) {
  Stage::Process(frame, adc_trajectory);
  auto* pull_over_status = internal_->mutable_planning_status()
                               ->mutable_emergency_pull_over_status();
  pull_over_status->set_lane_change_right(true);

  // 自车已驶出当前车道或道路（如跟领航车转弯），直接沿领航车线停车
  auto cur_reference_line_info = frame->GetCurrentReferenceLineInfo();
  auto leader_reference_line_info = frame->GetPlatoonLeaderReferenceLineInfo();
  bool lane_decider_status = false;
  if (cur_reference_line_info && leader_reference_line_info &&
      LeadVehicle::Instance()->is_valided() &&
      EmergencyPullOverScenario::IsEgoOffReferenceLine(
          *cur_reference_line_info, *frame)) {
    frame->SetPrioritizedReferenceLineInfos({leader_reference_line_info});
    UpdateStatus(LaneChangeStatus::LANE_FOLLOW,
                 frame->planning_start_time(),
                 leader_reference_line_info->path_id());
    lane_decider_status = true;
  } else {
    lane_decider_status = lane_decider_ptr_->Process(frame);
  }
  if (!lane_decider_status && LeadVehicle::Instance()->is_valided()) {
    lane_decider_status = lane_decider_ptr_->PlatooningProcess(frame);
  } else if (!lane_decider_status &&
             TargetVehicle::Instance()->has_target_vehicle() &&
             FLAGS_enable_vehicle_follow_scenario) {
    lane_decider_status = lane_decider_ptr_->VehicleFollowProcess(frame);
  }
  if (!lane_decider_status) {
      return Stage::Status::ERROR;
  }
  const double target_slow_down_speed =
      scenario_config_->emergency_pull_over_config().target_slow_down_speed();

  auto reference_line_infos = frame->GetPrioritizedReferenceLineInfos();
  const double now_time = frame->planning_start_time();
  for (auto& reference_line_info : reference_line_infos) {
    reference_line_info->set_cruise_speed(target_slow_down_speed);
    bool status = ProcessTaskOnReferenceLine(reference_line_info, frame);

    if (!status) {
      AERROR << "EmergencyPullOverStageLaneChange planning error";
    }

    if (internal_->planning_status().lane_change_status().status() ==
            LaneChangeStatus::LANE_CHANGE && !status) {
      ADEBUG << "update status lane_change to lane_follow";
      UpdateStatus(LaneChangeStatus::LANE_FOLLOW, now_time,
                   reference_line_info->path_id());
      continue;
    }

    if (status) {
      bool lane_break_decider_status = lane_break_decider_ptr_->Process(frame);
      if (!lane_break_decider_status) {
        return Stage::Status::ERROR;
      }
    }

    if (!SelectPlannedTrajectory(frame, adc_trajectory)) {
      AERROR << "Counld not get planned trajectory";
      continue;
    }
    
    auto right_ref_line_info = frame->GetRightReferenceLineInfo();
    auto lane_order = reference_line_info->reference_line().lane_order();
    if ((reference_line_info->path_id() == frame->ego_lane_id() ||
         reference_line_info->path_id() == "9999" ||
         reference_line_info->path_id() == "9998") &&
        (lane_order == pnc::LaneOrder::FIRST_LANE || !right_ref_line_info ||
         (lane_order == pnc::LaneOrder::SECOND_LANE &&
          right_ref_line_info->reference_line().is_emergency_lane()))) {
      pnc::SLPoint truck_sl;
      reference_line_info->reference_line().XYToSL(
          {frame->planning_start_point().path_point().x(),
           frame->planning_start_point().path_point().y()},
          &truck_sl);
      if (std::fabs(truck_sl.l()) <= kInLaneOffset) {
        ADEBUG << "ego_l[" << truck_sl.l() << "] <= kInLaneOffset["
           << kInLaneOffset << "], lane change stage finished";
        UpdateStatus(LaneChangeStatus::LANE_FOLLOW, now_time,
                     reference_line_info->path_id());
        return FinishStage();
      }
    }

    const double ego_speed =
      reference_line_info->truck_state().tractor_state().linear_velocity();
    if (ego_speed <= pnc::TruckConfigProvider::GetConfig()
                            .tractor_config().max_abs_speed_when_stopped()) {
      ADEBUG << "ego_speed[" << ego_speed
             << "] <= max_abs_speed_when_stopped["
             << pnc::TruckConfigProvider::GetConfig()
                            .tractor_config().max_abs_speed_when_stopped()
             << "], go to final stage";
      return GoToFinalStage();
    }

    if (status) {
      return Stage::Status::PROCESSING;
    } else {
      UpdateStatus(LaneChangeStatus::LANE_FOLLOW, now_time,
                   reference_line_info->path_id());
      return Stage::Status::ERROR;
    }
  }

  return Stage::Status::ERROR;
}

Stage::Status EmergencyPullOverStageLaneChange::FinishStage() {
  auto* pull_over_status = internal_->mutable_planning_status()
                               ->mutable_emergency_pull_over_status();
  pull_over_status->set_lane_change_right(false);
  next_stage_type_ = pnc::StageType::EMERGENCY_PULL_OVER_SLOW_DOWN;
  return Stage::Status::FINISHED;
}

Stage::Status EmergencyPullOverStageLaneChange::GoToFinalStage() {
  auto* pull_over_status = internal_->mutable_planning_status()
                               ->mutable_emergency_pull_over_status();
  pull_over_status->set_lane_change_right(false);
  next_stage_type_ = pnc::StageType::EMERGENCY_PULL_OVER_STANDBY;
  return Stage::Status::FINISHED;
}

void EmergencyPullOverStageLaneChange::UpdateStatus(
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