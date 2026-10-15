/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "scenarios/emergency_stop/stage_recenter.h"

#include <cmath>

#include "common/time/time.h"
#include "common/logger.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/truck_state/truck_state_provider.h"
#include "platoon/lead_vehicle.h"
#include "platoon/target_vehicle.h"
#include "common/planning_gflags/planning_gflags.h"
#include "platoon/platoon_instruction.h"
#include "common/util/coordinate.h"
#include "common/util/util.h"
#include "common/math/math_utils.h"

namespace deepway {
namespace planning {

constexpr double kDistanceBuffer = 10.0;
// 缓冲按 1 s 车程算，低速时别把停车点放到 10 m 外
constexpr double kDistanceBufferTime = 1.0;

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

  const double ego_speed =
      reference_line_info->truck_state().tractor_state().linear_velocity();
  const auto& reference_line = reference_line_info->reference_line();
  const bool manual_brake =
      PlatoonInstruction::Instance()->command().manual_emergency_brake() ||
      frame->GetManualEmergencyBrakeStatus();
  if (manual_brake) {
  const double ego_front_edge_s =
      reference_line_info->tractor_sl_boundary().end_s();
  const double stop_distance =
      scenario_config_->emergency_stop_config().stop_distance();
    ADEBUG << "Manual emergency brake is triggered.";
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

    if (!stop_fence_exist) {
      const double deceleration = scenario_config_->emergency_stop_config()
                                      .max_emergency_stop_deceleration();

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
    int ret = planning::util::BuildStopDecision(virtual_obstacle_id,
                                                stop_line_s, stop_distance,
                                                frame, reference_line_info);
    if (ret == -1) {
      return Stage::Status::ERROR;
    }

    ADEBUG << "Build a stop fence for emergency_stop: id ["
           << virtual_obstacle_id << "], s [" << stop_line_s << "]";
  }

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
  constexpr double kEgoTurnKappaThreshold = 0.027;
  const double start_kappa = frame->planning_start_point().path_point().kappa();
  const double wheel_base = pnc::TruckConfigProvider::GetConfig()
                                .tractor_config().wheel_base();
  const double front_wheel_angle = pnc::TruckStateProvider::front_wheel_angle();
  const double steer_kappa =
      std::isfinite(front_wheel_angle) && wheel_base > pnc::kMathEpsilon
          ? std::tan(front_wheel_angle) / wheel_base
          : 0.0;
  const bool is_turning =
      (std::isfinite(start_kappa) &&
       std::fabs(start_kappa) > kEgoTurnKappaThreshold) ||
      (std::isfinite(steer_kappa) &&
       std::fabs(steer_kappa) > kEgoTurnKappaThreshold);
  const auto leader_reference_line_info =
      frame->GetPlatoonLeaderReferenceLineInfo();
  if (is_turning && LeadVehicle::Instance()->is_valided() &&
      leader_reference_line_info &&
      leader_reference_line_info->reference_line().id() == "9999") {
    ADEBUG << "Cur ref line is unsuitable for recentering on a turn; "
              "use leader reference line 9999, start_kappa=" << start_kappa
           << ", steer_kappa=" << steer_kappa;
    ADEBUG << "start_kappa=" << start_kappa << ", steer_kappa=" << steer_kappa;
    return false;
  }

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

  constexpr double heading_offset_thres = M_PI / 6.0;
  const double ref_heading =
      cur_ref_line_info->reference_line().GetReferencePoint(start_sl.s())
          .theta();
  const double heading_offset = std::fabs(
      pnc::AngleDiff(planning_start_point.path_point().theta(), ref_heading));
  if (heading_offset > heading_offset_thres) {
    ADEBUG << "Heading offset to cur ref line is " << heading_offset
           << ", larger than " << heading_offset_thres;
    return false;
  }

  return true;
}

} // namespace planning
} // namespace deepway
