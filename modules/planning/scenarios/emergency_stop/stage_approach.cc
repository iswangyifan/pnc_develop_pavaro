/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "scenarios/emergency_stop/stage_approach.h"

#include "common/time/time.h"
#include "common/logger.h"
#include "common/util/coordinate.h"
#include "common/truck_state/truck_state_provider.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/util/util.h"
#include "common/planning_gflags/planning_gflags.h"
#include "platoon/lead_vehicle.h"
#include "platoon/target_vehicle.h"
#include "platoon/platoon_instruction.h"

namespace deepway {
namespace planning {

constexpr double kDistanceBuffer = 10.0;
// 缓冲按 1 s 车程算，低速时别把停车点放到 10 m 外
constexpr double kDistanceBufferTime = 1.0;

EmergencyStopStageApproach::EmergencyStopStageApproach(
    const pnc::StageConfig& config, std::shared_ptr<PlanningInternal>& internal)
    : Stage(config, internal) {}

Stage::Status EmergencyStopStageApproach::Process(
    Frame* frame, DiscretizedTrajectory* const adc_trajectory) {
  Stage::Process(frame, adc_trajectory);
  auto reference_line_info = frame->GetCurrentReferenceLineInfo();
  const bool keep_leader_reference_line =
      internal_->planning_status().lane_change_status().path_id() == "9999";
  if (keep_leader_reference_line && LeadVehicle::Instance()->is_valided() &&
      frame->GetPlatoonLeaderReferenceLineInfo()) {
    reference_line_info = frame->GetPlatoonLeaderReferenceLineInfo();
  }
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
  if (keep_leader_reference_line &&
      reference_line_info->reference_line().id() != "9999") {
    internal_->mutable_planning_status()
        ->mutable_lane_change_status()
        ->set_path_id(reference_line_info->path_id());
  }
  ADEBUG << "Current ref line id:" << reference_line_info->path_id();
  const auto& reference_line = reference_line_info->reference_line();
  const double ego_speed =
      reference_line_info->truck_state().tractor_state().linear_velocity();
  const double ego_front_edge_s =
      reference_line_info->tractor_sl_boundary().end_s();
  const double stop_distance =
      scenario_config_->emergency_stop_config().stop_distance();

  bool stop_fence_exist = false;
  double stop_line_s;
  const auto& emergency_stop_status =
      internal_->planning_status().emergency_stop_status();
  auto localize_pose = pnc::TruckStateProvider::localize_pose();

  if (emergency_stop_status.has_local_stop_fence_point()) {
    double stop_point_x = emergency_stop_status.local_stop_fence_point().x();
    double stop_point_y = emergency_stop_status.local_stop_fence_point().y();
    
    if (!FLAGS_use_utm_coordinate) {
      // transform stop fence point from local to vehicle coordinate 
      pnc::TransformLocalToVehicleCoord(localize_pose.x, localize_pose.y,
                                        localize_pose.heading, &stop_point_x,
                                        &stop_point_y);
    }

    pnc::Vec2d veh_stop_fence_point(stop_point_x, stop_point_y);
    ADEBUG << "Stop fence point in vehicle coord.: (" << stop_point_x << ", "
           << stop_point_y << "), in local coord.: ("
           << emergency_stop_status.local_stop_fence_point().x() << ", "
           << emergency_stop_status.local_stop_fence_point().y() << ")";

    pnc::SLPoint stop_fence_sl;
    reference_line.XYToSL(veh_stop_fence_point, &stop_fence_sl);
    if (stop_fence_sl.s() > ego_front_edge_s &&
        stop_fence_sl.s() <= reference_line.length()) {
      stop_fence_exist = true;
      stop_line_s = stop_fence_sl.s();
    }
  }

  const bool manual_brake =
      PlatoonInstruction::Instance()->command().manual_emergency_brake() ||
      frame->GetManualEmergencyBrakeStatus();

  if (!stop_fence_exist) {
    const double deceleration =
        manual_brake
            ? scenario_config_->emergency_stop_config()
                  .max_emergency_stop_deceleration()
            : scenario_config_->emergency_stop_config().max_stop_deceleration();

    double travel_distance = ego_speed * ego_speed / 2 / deceleration;
    const double ego_accel = reference_line_info->truck_state()
                                 .tractor_state()
                                 .linear_acceleration();
    if (ego_accel > (-deceleration)) {
      double time_temp = (ego_accel - (-deceleration)) /
                         (-FLAGS_longitudinal_jerk_lower_bound);
      double v_temp =
          ego_speed + ego_accel * time_temp +
          0.5 * FLAGS_longitudinal_jerk_lower_bound * std::pow(time_temp, 2);
      v_temp = std::max(v_temp, 0.0);
      travel_distance =
          ego_speed * time_temp + 0.5 * ego_accel * std::pow(time_temp, 2) +
          FLAGS_longitudinal_jerk_lower_bound * std::pow(time_temp, 3) / 6 +
          std::pow(v_temp, 2) / 2 / deceleration;
    }
    stop_line_s =
        ego_front_edge_s + travel_distance +
        std::min(kDistanceBuffer, ego_speed * kDistanceBufferTime) +
        stop_distance;
    ADEBUG << "stop_distance: " << stop_distance
           << ", max_stop_deceleration: " << deceleration
           << ", ego_speed: " << ego_speed << ", ego_accel: " << ego_accel
           << ", travel_distance: " << travel_distance
           << ", ego_front_edge_s: " << ego_front_edge_s
           << ", stop_line_s: " << stop_line_s;
    const double max_stop_line_s =
        reference_line.length() - FLAGS_virtual_stop_wall_length;
    if (stop_line_s > max_stop_line_s) {
      AWARN << "stop_line_s[" << stop_line_s << "] exceeds ref line, clamp to ["
            << max_stop_line_s << "], ref line length: "
            << reference_line.length();
      stop_line_s = std::max(max_stop_line_s, ego_front_edge_s);
    }
    const auto& stop_fence_point =
        reference_line.GetReferencePoint(stop_line_s);
    double stop_point_x = stop_fence_point.x();
    double stop_point_y = stop_fence_point.y();
    if (!FLAGS_use_utm_coordinate) {
      // transform stop fence point from vehicle to localize coordinate
      pnc::TransformVehicleToLocalCoord(localize_pose.x, localize_pose.y,
                                        localize_pose.heading, &stop_point_x,
                                        &stop_point_y);
    }
    ADEBUG << "Stop fence point in vehicle coord.: (" << stop_fence_point.x()
           << ", " << stop_fence_point.y() << "), in local coord.: ("
           << stop_point_x << ", " << stop_point_y << ")";

    auto* emergency_stop_fence_point = internal_->mutable_planning_status()
                                           ->mutable_emergency_stop_status()
                                           ->mutable_local_stop_fence_point();
    emergency_stop_fence_point->set_x(stop_point_x);
    emergency_stop_fence_point->set_y(stop_point_y);
  }

  const std::string virtual_obstacle_id = "8400000" + reference_line.id();
  int ret = planning::util::BuildStopDecision(virtual_obstacle_id, stop_line_s,
                                              stop_distance, frame,
                                              reference_line_info);
  if (ret == -1) {
    return Stage::Status::ERROR;
  }

  ADEBUG << "Build a stop fence for emergency_stop: id [" << virtual_obstacle_id
         << "], s [" << stop_line_s << "]";

  bool status = ProcessTaskOnReferenceLine(reference_line_info, frame);
  if (!status) {
    AERROR << "EmergencyStopStageApproach planning error";
  }
  
  if (!SelectPlannedTrajectory(frame, adc_trajectory)) {
    AERROR << "Counld not get planned trajectory";
    return Stage::Status::ERROR;
  }

  double standstill_speed = pnc::TruckConfigProvider::GetConfig()
                            .tractor_config().max_abs_speed_when_stopped();
  if (ego_speed <= standstill_speed) {
    ADEBUG << "ego_speed[" << ego_speed << "] <= standstill_speed["
           << standstill_speed << "], approach stage finished";
    return FinishStage();
  }

  return Stage::Status::PROCESSING;
}

Stage::Status EmergencyStopStageApproach::FinishStage() {
  next_stage_type_ = pnc::StageType::EMERGENCY_STOP_STANDBY;
  return Stage::Status::FINISHED;
}

} // namespace planning
} // namespace deepway
