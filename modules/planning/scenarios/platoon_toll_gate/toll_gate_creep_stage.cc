/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "scenarios/platoon_toll_gate/toll_gate_creep_stage.h"
#include "common/truck_state/truck_state_provider.h"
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
}

Stage::Status TollGateCreepStage::Process(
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

  // Set target cruise speed
  const double targte_creep_speed =
      scenario_config_->platoon_toll_gate_scenario_config()
          .target_creep_speed();
  reference_line_info->set_cruise_speed(targte_creep_speed);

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

Stage::Status TollGateCreepStage::FinishStage() {
  ADEBUG << "TollGateCreepStage --> TollGateStopStage";
  next_stage_type_ = pnc::StageType::TOLL_GATE_STOP_STAGE;
  return Stage::Status::FINISHED;
}

} // namespace planning
} // namespace deepway