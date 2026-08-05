/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "scenarios/platoon_toll_gate/toll_gate_creep_stage.h"
#include "common/truck_state/truck_state_provider.h"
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

  const auto toll_gate_context = toll_gate::BuildTollGateContext(
      reference_line_info, frame, *scenario_config_);

  reference_line_info->set_cruise_speed(toll_gate::UpdateEtcPassCreepSpeed(
      toll_gate_context, *scenario_config_,
      internal_->mutable_planning_status()->mutable_platoon_toll_gate_status()));

  need_stop_at_stop_line_ = toll_gate::UpdateTollGateStopDecision(
      toll_gate_context, *scenario_config_,
      internal_->mutable_planning_status()->mutable_platoon_toll_gate_status());
  if (need_stop_at_stop_line_) {
    const std::string stop_wall_id =
        "8500000" + reference_line_info->reference_line().id();
    if (toll_gate::BuildStopDecisionAtStopLine(toll_gate_context, stop_wall_id,
                                               frame, reference_line_info) ==
        -1) {
      AERROR << "Failed to build stop decision at toll gate stop line";
      return Stage::Status::ERROR;
    }
  }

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
    if (IsCurrentStageFinished(toll_gate_context)) {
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

bool TollGateCreepStage::IsCurrentStageFinished(
    const toll_gate::TollGateContext& context) {
  // 头车下发缓行指令时强制放行，不切到停车阶段
  if (context.force_creep) {
    return false;
  }
  if (PlatoonInstruction::Instance()->command().toll_gate_control_req() ==
      planning::PlatoonCommand::TOLL_GATE_CONTROL_STOP) {
    return true;
  }
  // 需要在停止线处停车则交由停车阶段执行
  return need_stop_at_stop_line_;
}

Stage::Status TollGateCreepStage::FinishStage() {
  ADEBUG << "TollGateCreepStage --> TollGateStopStage";
  next_stage_type_ = pnc::StageType::TOLL_GATE_STOP_STAGE;
  return Stage::Status::FINISHED;
}

} // namespace planning
} // namespace deepway
