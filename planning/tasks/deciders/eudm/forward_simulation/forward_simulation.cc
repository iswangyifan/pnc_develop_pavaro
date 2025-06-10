/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/deciders/eudm/forward_simulation/forward_simulation.h"

namespace deepway {
namespace planning{

ForwardSimulation::ForwardSimulation(
    const ForwardSimulationConfig& config, 
    const std::shared_ptr<PlanningInternal>& internal)
    : config_(config), internal_(internal) {}

bool ForwardSimulation::ClosedLoopSimulate(
    const int& sequence_id, const ActionSequence& action_sequence,
    Frame* const frame) {
  (void)sequence_id;
  (void)action_sequence;

  // simulate a action sequence in each key scenario
  Future simulated_future;



  

  frame->mutable_eudm_data()->add_simulated_futures()->CopyFrom(
      simulated_future);
  return true;
}

} // namespace planning
} // namespace deepway
