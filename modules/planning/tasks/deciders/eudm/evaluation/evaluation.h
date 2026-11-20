/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#ifndef PLANNING_TASKS_DECIDERS_EUDM_EVALUATION_EVALUATION_H_
#define PLANNING_TASKS_DECIDERS_EUDM_EVALUATION_EVALUATION_H_

#include "common/frame/frame.h"
#include "common/planning_internal/planning_internal.h"
#include "eudm.pb.h"
#include "planning_task_config.pb.h"

namespace deepway {
namespace planning {

class Evaluation {
 public:
  Evaluation(const EvaluationConfig& config,
             const std::shared_ptr<PlanningInternal>& internal);
  virtual ~Evaluation() = default;

  virtual bool Evaluate(Frame* const frame) = 0;

  virtual bool CalculateCosts(Frame* const frame) = 0;

  void SortSimulatedFutures(Frame* const frame);

  void SelectOptimalFuture(Frame* const frame);

 protected:
  std::shared_ptr<PlanningInternal> internal_;

 private:
  EvaluationConfig config_;
};

} // namespace planning
} // namespace deepway

#endif // PLANNING_TASKS_DECIDERS_EUDM_EVALUATION_EVALUATION_H_