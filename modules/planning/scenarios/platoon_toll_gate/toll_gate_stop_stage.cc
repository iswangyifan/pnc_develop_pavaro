/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "scenarios/platoon_toll_gate/toll_gate_stop_stage.h"

#include "common/time/time.h"
#include "common/logger/logger.h"
#include "common/util/coordinate.h"
#include "common/truck_state/truck_state_provider.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/util/util.h"
#include "common/planning_gflags/planning_gflags.h"
#include "platoon/platoon_instruction.h"

namespace deepway {
namespace planning {

constexpr double kDistanceBuffer = 5.0;

TollGateStopStage::TollGateStopStage(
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

Stage::Status TollGateStopStage::Process(
    Frame* frame, DiscretizedTrajectory* const adc_trajectory) {
  Stage::Process(frame, adc_trajectory);
  bool lane_decider_status = lane_decider_ptr_->PlatooningProcess(frame);
  if (!lane_decider_status) {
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

  // Build Stop decision
  ADEBUG << "Current ref line id:" << reference_line_info->path_id();
  const auto& reference_line = reference_line_info->reference_line();
  const double ego_speed =
      reference_line_info->truck_state().tractor_state().linear_velocity();
  const double ego_front_edge_s =
      reference_line_info->tractor_sl_boundary().end_s();
  const double stop_distance =
      scenario_config_->platoon_toll_gate_scenario_config().stop_distance();

  bool stop_fence_exist = false;
  double stop_line_s;
  const auto& platoon_toll_gate_status =
      internal_->planning_status().platoon_toll_gate_status();
  
  auto localize_pose = pnc::TruckStateProvider::localize_pose();

  if (platoon_toll_gate_status.has_local_stop_fence_point()) {
    double stop_point_x = platoon_toll_gate_status.local_stop_fence_point().x();
    double stop_point_y = platoon_toll_gate_status.local_stop_fence_point().y();
    
    if (!FLAGS_use_utm_coordinate) {
      // transform stop fence point from local to vehicle coordinate 
      pnc::TransformLocalToVehicleCoord(localize_pose.x, localize_pose.y,
                                        localize_pose.heading, &stop_point_x,
                                        &stop_point_y);
    }

    pnc::Vec2d veh_stop_fence_point(stop_point_x, stop_point_y);
    ADEBUG << "Stop fence point in vehicle coord.: (" << stop_point_x << ", "
           << stop_point_y << "), in local coord.: ("
           << platoon_toll_gate_status.local_stop_fence_point().x() << ", "
           << platoon_toll_gate_status.local_stop_fence_point().y() << ")";

    pnc::SLPoint stop_fence_sl;
    reference_line.XYToSL(veh_stop_fence_point, &stop_fence_sl);
    if (stop_fence_sl.s() > ego_front_edge_s) {
      stop_fence_exist = true;
      stop_line_s = stop_fence_sl.s();
    }
  }

  if (!stop_fence_exist) {
    const double deceleration =
        scenario_config_->platoon_toll_gate_scenario_config().max_stop_deceleration();
    double travel_distance = ego_speed * ego_speed / 2 / deceleration;
    const double ego_accel = reference_line_info->truck_state()
                                 .tractor_state()
                                 .linear_acceleration();
    if (ego_accel > (-deceleration)) {
      double time_temp =
         (ego_accel - (-deceleration)) / (-FLAGS_longitudinal_jerk_lower_bound);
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
        ego_front_edge_s + travel_distance + kDistanceBuffer + stop_distance;
    ADEBUG << "stop_distance: " << stop_distance
           << ", max_stop_deceleration: " << deceleration
           << ", ego_speed: " << ego_speed
           << ", ego_accel: " << ego_accel
           << ", travel_distance: " << travel_distance
           << ", ego_front_edge_s: " << ego_front_edge_s
           << ", stop_line_s: " << stop_line_s;
    const auto& stop_fence_point = reference_line.GetReferencePoint(stop_line_s);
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

    auto* toll_gate_stop_fence_point = internal_->mutable_planning_status()
                                           ->mutable_platoon_toll_gate_status()
                                           ->mutable_local_stop_fence_point();
    toll_gate_stop_fence_point->set_x(stop_point_x);
    toll_gate_stop_fence_point->set_y(stop_point_y);
  }
  
  const std::string virtual_obstacle_id = "8400000" + reference_line.id();
  int ret = planning::util::BuildStopDecision(virtual_obstacle_id,
                                                 stop_line_s, stop_distance,
                                                 frame, reference_line_info);
  if (ret == -1) {
    return Stage::Status::ERROR;
  }
  
  ADEBUG << "Build a stop fence for toll gatestop: id [" << virtual_obstacle_id
         << "], s [" << stop_line_s << "]";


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

    if (IsCurrentStageFinished(frame)) {
      return FinishStage();
    }

    return Stage::Status::PROCESSING;
  } else {
    return Stage::Status::ERROR;
  }

  return Stage::Status::ERROR;
}

void TollGateStopStage::UpdateStatus(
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

bool TollGateStopStage::IsCurrentStageFinished(Frame* const frame) {
  (void)frame;
  // check platoon control command

  auto command = PlatoonInstruction::Instance()->command();
  if (command.toll_gate_control_req() ==
      planning::PlatoonCommand::TOLL_GATE_CONTROL_STOP) {
    return false;
  }

  return true;
}

Stage::Status TollGateStopStage::FinishStage() {
  ADEBUG << "TollGateStopStage --> TollGateCreepStage";
  next_stage_type_ = pnc::StageType::TOLL_GATE_CREEP_STAGE;
  return Stage::Status::FINISHED;
}

} // namespace planning
} // namespace deepway