/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/deciders/eudm/evaluation/evaluation.h"

namespace deepway {
namespace planning {

Evaluation::Evaluation(
    const EvaluationConfig& config,
    const std::shared_ptr<PlanningInternal>& internal)
    : config_(config), internal_(internal) {}

void Evaluation::SortSimulatedFutures() {

}

void Evaluation::SelectOptimalFuture(Frame* const frame) {
  (void)frame;

}

} // namespace planning   
} // namespace deepway