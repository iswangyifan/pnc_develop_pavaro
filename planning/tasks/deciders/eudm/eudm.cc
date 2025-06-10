/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/time/time.h"
#include "tasks/deciders/eudm/eudm.h"
#include "tasks/deciders/eudm/dcp_tree/lane_follow_dcp_tree.h"
#include "tasks/deciders/eudm/key_scenarios/lane_follow_key_scenarios.h"
#include "tasks/deciders/eudm/evaluation/lane_follow_evaluation.h"

namespace deepway {
namespace planning {

EUDM::EUDM(
    const pnc::TaskConfig& config,
    const std::shared_ptr<PlanningInternal>& internal) 
    : Task(config, internal) {
  task_config_ = config_.eudm_config();
}

void EUDM::Init(const pnc::TaskConfig& config) {
  config_ = config;
  task_config_ = config_.eudm_config();
  
  forward_simulation_.reset(new ForwardSimulation(
      task_config_.forward_simulation_config(), internal_));
  switch (internal_->planning_status().scenario_status().scenario_type()) {
    case pnc::ScenarioType::LANE_FOLLOW:
    case pnc::ScenarioType::PLATOON:
    case pnc::ScenarioType::RAMP:
    case pnc::ScenarioType::EMERGENCY_PULL_OVER:
    case pnc::ScenarioType::EMERGENCY_STOP:
    case pnc::ScenarioType::INTERACTIVE:
      dcp_tree_.reset(new LaneFollowDcpTree(task_config_.dcp_tree_config(), internal_));
      key_scenarios_.reset(new LaneFollowKeyScenarios(task_config_.key_scenarios_config(), internal_));
      evaluation_.reset(new LaneFollowEvaluation(task_config_.evaluation_config(), internal_));
      break;
    default:
      AERROR << "Planning scenario type error";
      break;
  }
}

void EUDM::Reset() {

}

bool EUDM::Process(Frame* const frame) {
  Task::Process(frame);
  ADEBUG << "EUDM::Process: " << task_config_.enabled();

  // 1. Guided Action Branching: generate dcp tree according to current planning
  // scenario
  dcp_tree_->Generate(frame_);

  // 2. Guided Observation Branching: conditioning on ego policy, pick out
  // relevant obstacles, and generate critical scenarios for forward simulation
  key_scenarios_->Generate(frame_);

  // 3. Multi-agent Forward Simulation: closed-loop forward simulation to
  // realize each critical scenario
  int n_sequence = frame_->eudm_data()->action_sequences_size();
  for (int i = 0; i < n_sequence; ++i) {
    forward_simulation_->ClosedLoopSimulate(
        i, frame_->mutable_eudm_data()->action_sequences(i), frame_);

    evaluation_->CalculateCost(i, frame);



  }

  // 4. Polocy Evaluation: Evaluate the cost of each policiy weighted by
  // critical scenarios, and select the best action sequence
  evaluation_->Evaluate(frame_);



  internal_->mutable_planning_status()
      ->mutable_eudm_action_sequence()
      ->CopyFrom(frame_->eudm_data()->opt_future().action_sequence());

  return true;
}

}  // namespace planning
}  // namespace deepway