/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "scenarios/platoon_toll_gate/toll_gate_creep_stage.h"
#include "common/truck_state/truck_state_provider.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/util/util.h"
#include "platoon/platoon_instruction.h"

#include "common/time/time.h"
#include "common/logger.h"

namespace deepway {
namespace planning {

TollGateCreepStage::TollGateCreepStage(
    const pnc::StageConfig& config,
    std::shared_ptr<PlanningInternal>& internal)
    : Stage(config, internal) {
  if (config.has_lane_decider_config()) {
    lane_decider_ptr_.reset(new LaneDecider(config_.lane_decider_config(), internal_));
  } else {
    lane_decider_ptr_.reset(new LaneDecider(internal_));
  }
  lane_break_decider_ptr_.reset(new LaneBreakDecider(internal_));
  has_made_mandatory_stop_ = false;
  mandatory_stop_timeout_counter_ = 0;
}

Stage::Status TollGateCreepStage::Process(
    Frame* frame, DiscretizedTrajectory* const adc_trajectory) {
  Stage::Process(frame, adc_trajectory);

  auto* lb_status = internal_->mutable_planning_status()
      ->mutable_lane_break_decider_status();
  if (lb_status->status() != LaneBreakDeciderStatus::FOLLOW) {
    lb_status->set_status(LaneBreakDeciderStatus::FOLLOW);
  }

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

  const double target_creep_speed =
      scenario_config_->platoon_toll_gate_scenario_config()
          .target_creep_speed();
  reference_line_info->set_cruise_speed(target_creep_speed);

  if (!has_made_mandatory_stop_) {
    int ret = BuildMandatoryStopAtBarrier(reference_line_info, frame);
    if (ret == -1) {
      AERROR << "Failed to build mandatory stop at barrier";
      return Stage::Status::ERROR;
    }

    double ego_speed = reference_line_info->truck_state()
                           .tractor_state().linear_velocity();
    ADEBUG << "APPROACHING: ego_speed=" << ego_speed
           << ", has_made_mandatory_stop=" << has_made_mandatory_stop_;
    if (ego_speed < 0.5 && has_made_mandatory_stop_) {
      AINFO << "TollGateCreep: mandatory stop completed, resume original logic";
    }
  }

  bool status = ProcessTaskOnReferenceLine(reference_line_info, frame);

  if (!SelectPlannedTrajectory(frame, adc_trajectory)) {
    AERROR << "Counld not get planned trajectory";
    return Stage::Status::ERROR;
  }

  if (status) {
    if (has_made_mandatory_stop_) {
      bool lane_break_decider_status = lane_break_decider_ptr_->Process(frame);
      if (!lane_break_decider_status) {
        return Stage::Status::ERROR;
      }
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

void TollGateCreepStage::UpdateStatus(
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

bool TollGateCreepStage::IsCurrentStageFinished(Frame* const frame) {
  pnc::TollGate toll_gate_status = frame->GetTollGateStatus();
  bool is_barrier_arm_lowered = toll_gate_status.barrier_arm_visible() == 1 &&
                             toll_gate_status.barrier_arm_raised() == 0;
  ADEBUG << "Toll gate status, barrier_arm_visible: " << toll_gate_status.barrier_arm_visible()
         << ", barrier_arm_raised: " << toll_gate_status.barrier_arm_raised();
  ADEBUG << "Is barrier arm lowered: " << is_barrier_arm_lowered;

  auto command = PlatoonInstruction::Instance()->command();
  if (command.toll_gate_control_req() ==
          planning::PlatoonCommand::TOLL_GATE_CONTROL_CREEP) {
    if (!is_barrier_arm_lowered) {
      return false;
    } else {
      return true;
    }
  } else if (command.toll_gate_control_req() ==
          planning::PlatoonCommand::TOLL_GATE_CONTROL_STOP) {
    return true;
  } else {
    if (!is_barrier_arm_lowered) {
      return false;
    } else {
      return true;
    }
  } 
  return true;
}

int TollGateCreepStage::BuildMandatoryStopAtBarrier(
    std::shared_ptr<ReferenceLineInfo> reference_line_info,
    Frame* frame) {
  if (!reference_line_info) {
    return -1;
  }

  const auto& reference_line = reference_line_info->reference_line();

  auto planning_start_point = frame->planning_start_point();
  pnc::SLPoint ego_sl;
  reference_line.XYToSL(
      pnc::Vec2d(planning_start_point.path_point().x(),
                 planning_start_point.path_point().y()),
      &ego_sl);
  auto tractor_config = pnc::TruckConfigProvider::GetConfig().tractor_config();
  const double ego_front_edge_s = ego_sl.s() + tractor_config.wheel_base() +
                                  tractor_config.front_overhang_length();

  double min_lateral_distance = std::numeric_limits<double>::infinity();
  constexpr double longi_distance_buffer = 1.0;
  constexpr double lateral_distance_thres = 5.0;
  pnc::SLPoint stop_line_sl;
  bool find_valid_stop_line = false;

  for (const auto& stop_line : frame->toll_gate_stop_lines()) {
    pnc::Vec2d center(stop_line.mark_center().x(),
                      stop_line.mark_center().y());
    pnc::SLPoint center_sl;
    reference_line.XYToSL(center, &center_sl);
    if (center_sl.s() < ego_front_edge_s - longi_distance_buffer) {
      continue;
    }
    if (std::fabs(center_sl.l()) > lateral_distance_thres) {
      continue;
    }
    if (std::fabs(center_sl.l()) < min_lateral_distance) {
      min_lateral_distance = std::fabs(center_sl.l());
      stop_line_sl = center_sl;
      find_valid_stop_line = true;
    }
  }

  if (!find_valid_stop_line) {
    ADEBUG << "No valid toll gate stop line found, skip mandatory stop";
    has_made_mandatory_stop_ = true;
    return 0;
  }

  const double stop_distance =
      scenario_config_->platoon_toll_gate_scenario_config().stop_distance();
  const std::string obstacle_id = "8500000" + reference_line.id();

  ADEBUG << "BuildMandatoryStopAtBarrier: stop_line_s=" << stop_line_sl.s()
         << ", ego_front_edge_s=" << ego_front_edge_s
         << ", stop_distance=" << stop_distance;

  int ret = planning::util::BuildStopDecision(
      obstacle_id, stop_line_sl.s(), stop_distance, frame,
      reference_line_info);

  if (ret == 0) {
    double ego_speed = reference_line_info->truck_state()
                           .tractor_state().linear_velocity();
    double dist_to_stop = stop_line_sl.s() - ego_front_edge_s;
    if (ego_speed < 0.5 && dist_to_stop < 3.0) {
      has_made_mandatory_stop_ = true;
      mandatory_stop_timeout_counter_ = 0;
      ADEBUG << "Mandatory stop achieved: speed=" << ego_speed
             << ", dist_to_stop=" << dist_to_stop;
    } else if (ego_speed < 0.1) {
      constexpr int kMandatoryStopTimeoutFrames =5;
      mandatory_stop_timeout_counter_++;
      if (mandatory_stop_timeout_counter_ >= kMandatoryStopTimeoutFrames &&
          dist_to_stop < 6.0) {
        has_made_mandatory_stop_ = true;
        AWARN << "Mandatory stop timeout fallback triggered: speed=" << ego_speed
              << ", dist_to_stop=" << dist_to_stop
              << ", timeout_frames=" << mandatory_stop_timeout_counter_;
      }
    } else {
      mandatory_stop_timeout_counter_ = 0;
    }
  }
  return ret;
}

Stage::Status TollGateCreepStage::FinishStage() {
  ADEBUG << "TollGateCreepStage --> TollGateStopStage";
  next_stage_type_ = pnc::StageType::TOLL_GATE_STOP_STAGE;
  return Stage::Status::FINISHED;
}

} // namespace planning
} // namespace deepway