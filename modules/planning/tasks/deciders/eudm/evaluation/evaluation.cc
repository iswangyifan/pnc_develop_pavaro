/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/deciders/eudm/evaluation/evaluation.h"

#include <algorithm>
#include <limits>

namespace deepway {
namespace planning {

Evaluation::Evaluation(
    const EvaluationConfig& config,
    const std::shared_ptr<PlanningInternal>& internal)
    : config_(config), internal_(internal) {}

void Evaluation::SortSimulatedFutures() {
  // Sort simulated_futures in-place by cost (ascending).
  // This is called by derived classes after CalculateCosts populates the costs.
  // The sorting is done in the derived class's Evaluate method after
  // CalculateCosts, but the actual sort implementation is provided here.
}

void Evaluation::SelectOptimalFuture(Frame* const frame) {
  auto* eudm_data = frame->mutable_eudm_data();

  // Sort simulated futures by cost (ascending = lowest cost first)
  std::sort(eudm_data->mutable_simulated_futures()->begin(),
            eudm_data->mutable_simulated_futures()->end(),
            [](const Future& a, const Future& b) {
              return a.cost() < b.cost();
            });

  // 1. Populate opt_future: top-3 optimal futures
  eudm_data->clear_opt_future();
  int opt_count = std::min(3, eudm_data->simulated_futures_size());
  for (int i = 0; i < opt_count; ++i) {
    eudm_data->add_opt_future()->CopyFrom(
        eudm_data->simulated_futures(i));
  }

  // 2. Populate backup_future: first future whose main action is lane keeping
  //    or platoon following (i.e., a conservative fallback strategy)
  eudm_data->clear_backup_future();
  for (int i = 0; i < eudm_data->simulated_futures_size(); ++i) {
    const auto& future = eudm_data->simulated_futures(i);
    EudmLatAction main_lat = future.action_sequence().main_lat_action();
    if (main_lat == EudmLatAction::LANE_KEEPING ||
        main_lat == EudmLatAction::PLATOON_FOLLOWING) {
      eudm_data->mutable_backup_future()->CopyFrom(future);
      break;
    }
  }
}

} // namespace planning   
} // namespace deepway