/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "scenarios/emergency_pull_over/stage_approach.h"

#include "common/time/time.h"
#include "common/logger.h"
#include "common/util/coordinate.h"
#include "common/truck_state/truck_state_provider.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/util/util.h"
#include "common/planning_gflags/planning_gflags.h"
#include "platoon/lead_vehicle.h"
#include "platoon/target_vehicle.h"

namespace deepway {
namespace planning {

constexpr double kStopDistanceTolerance = 5.0;
constexpr double kStopDistanceBuffer = 6.0;

EmergencyPullOverStageApproach::EmergencyPullOverStageApproach(
    const pnc::StageConfig& config, std::shared_ptr<PlanningInternal>& internal)
    : Stage(config, internal) {
  lane_break_decider_ptr_.reset(new LaneBreakDecider(internal_));
}

Stage::Status EmergencyPullOverStageApproach::Process(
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

  // TODO(wsy) turn on vehile right turn signal

  double stop_line_s = 0.0;
  const auto& emergency_pull_over_status =
      internal_->planning_status().emergency_pull_over_status();
  // auto localize_pose = pnc::TruckStateProvider::localize_pose();
  auto tractor_config = pnc::TruckConfigProvider::GetConfig().tractor_config();
  if (emergency_pull_over_status.has_position() &&
      emergency_pull_over_status.position().has_x() &&
      emergency_pull_over_status.position().has_y()) {
    const auto& reference_line = reference_line_info->reference_line();
    double pull_over_position_x = emergency_pull_over_status.position().x();
    double pull_over_position_y = emergency_pull_over_status.position().y();
    if (!FLAGS_use_utm_coordinate) {
      // transform pull over position from local to vehicle coordinate
      auto localize_pose = pnc::TruckStateProvider::localize_pose();
      pnc::TransformLocalToVehicleCoord(
          localize_pose.x, localize_pose.y, localize_pose.heading,
          &pull_over_position_x, &pull_over_position_y);
    }
    pnc::Vec2d pull_over_xy(pull_over_position_x, pull_over_position_y);
    ADEBUG << "Pull over position in vehicle coord.: (" << pull_over_position_x
           << ", " << pull_over_position_y << "), in local coord.: ("
           << emergency_pull_over_status.position().x() << ", "
           << emergency_pull_over_status.position().y() << ")";
    pnc::SLPoint pull_over_sl;
    reference_line.XYToSL(pull_over_xy, &pull_over_sl);
    const double stop_distance =
        scenario_config_->emergency_pull_over_config().stop_distance();
    stop_line_s = pull_over_sl.s() + stop_distance + kStopDistanceBuffer +
                  tractor_config.front_edge_to_center() +
                  tractor_config.rear_axle_to_center();
    ADEBUG << "stop_distance: " << stop_distance
           << ", pull_over_s: " << pull_over_sl.s()
           << ", stop_line_s: " << stop_line_s
           << ", pull_over_l: " << pull_over_sl.l();

    const std::string virtual_obstacle_id = "8400000" + reference_line.id();
    int ret = planning::util::BuildStopDecision(virtual_obstacle_id,
                                                stop_line_s, stop_distance,
                                                frame, reference_line_info);
    if (ret == -1) {
      return Stage::Status::ERROR;
    }
    
    ADEBUG << "Build a stop fence for emergency_pull_over: id ["
           << virtual_obstacle_id << "], s [" << stop_line_s << "]";
  }

  bool status = ProcessTaskOnReferenceLine(reference_line_info, frame);
  if (!status) {
    AERROR << "EmergencyPullOverStageApproach planning error";
  }

  if (status) {
    bool lane_break_decider_status = lane_break_decider_ptr_->Process(frame);
    if (!lane_break_decider_status) {
      return Stage::Status::ERROR;
    }
  }

  if (!SelectPlannedTrajectory(frame, adc_trajectory)) {
    AERROR << "Counld not get planned trajectory";
    return Stage::Status::ERROR;
  }

  const double ego_speed =
      reference_line_info->truck_state().tractor_state().linear_velocity();
  if (stop_line_s > 0.0) {
    const double ego_front_edge_s =
        reference_line_info->tractor_sl_boundary().end_s();
    double distance =
        stop_line_s - ego_front_edge_s -
        scenario_config_->emergency_pull_over_config().stop_distance() -
        kStopDistanceBuffer;
    ADEBUG << "ego_speed: " << ego_speed << ", distance: " << distance;
    if (ego_speed <= tractor_config.max_abs_speed_when_stopped() &&
        std::fabs(distance) <= kStopDistanceTolerance) {
      return FinishStage();
    }
  }

  if (ego_speed <= tractor_config.max_abs_speed_when_stopped()) {
    ADEBUG << "ego_speed[" << ego_speed << "] <= max_abs_speed_when_stopped["
           << tractor_config.max_abs_speed_when_stopped()
           << "], go to final stage";
    return GoToFinalStage();
  }

  return Stage::Status::PROCESSING;
}

Stage::Status EmergencyPullOverStageApproach::FinishStage() {
  next_stage_type_ = pnc::StageType::EMERGENCY_PULL_OVER_STANDBY;
  return Stage::Status::FINISHED;
}

Stage::Status EmergencyPullOverStageApproach::GoToFinalStage() {
  next_stage_type_ = pnc::StageType::EMERGENCY_PULL_OVER_STANDBY;
  return Stage::Status::FINISHED;
}


} // namespace planning
} // namespace deepway