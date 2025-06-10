/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#ifndef PLANNING_TASKS_DECIDERS_EUDM_FORWARD_SIMULATION_FORWARD_SIMULATION_H_
#define PLANNING_TASKS_DECIDERS_EUDM_FORWARD_SIMULATION_FORWARD_SIMULATION_H_

#include "common/frame/frame.h"
#include "common/planning_internal/planning_internal.h"
#include "eudm.pb.h"
#include "planning_task_config.pb.h"

namespace deepway {
namespace planning {

class ForwardSimulation {
 public:
  ForwardSimulation(
      const ForwardSimulationConfig& config,
      const std::shared_ptr<PlanningInternal>& internal);
  ~ForwardSimulation() = default;

  bool ClosedLoopSimulate(
      const int& sequence_id,
      const ActionSequence& action_sequence,
      Frame* const frame);


 private:
  ForwardSimulationConfig config_;
  std::shared_ptr<PlanningInternal> internal_;

};

} // namespace planning
} // namespace deepway

#endif // PLANNING_TASKS_DECIDERS_EUDM_FORWARD_SIMULATION_FORWARD_SIMULATION_H_