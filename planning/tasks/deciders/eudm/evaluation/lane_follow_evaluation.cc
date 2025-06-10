/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/logger/logger.h"
#include "tasks/deciders/eudm/evaluation/lane_follow_evaluation.h"

namespace deepway {
namespace planning {

LaneFollowEvaluation::LaneFollowEvaluation(
    const EvaluationConfig& config, 
    const std::shared_ptr<PlanningInternal>& internal)
    : Evaluation(config, internal) {}

bool LaneFollowEvaluation::Evaluate(Frame* const frame) {

  SortSimulatedFutures();

  SelectOptimalFuture(frame);

  return true;
}

bool LaneFollowEvaluation::CalculateCost(
    const int& sequence_id, Frame* const frame) {
  double cost = 0;

  // calculate cost for this action sequence




  frame->mutable_eudm_data()
      ->mutable_simulated_futures(sequence_id)
      ->set_cost(cost);

  return true;
}


} // namespace planning
} // namespace deepway