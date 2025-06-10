/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_DECIDERS_EUDM_EVALUATION_LANE_FOLLOW_EVALUATION_H_
#define PLANNING_TASKS_DECIDERS_EUDM_EVALUATION_LANE_FOLLOW_EVALUATION_H_

#include "tasks/deciders/eudm/evaluation/evaluation.h"

namespace deepway {
namespace planning {

class LaneFollowEvaluation : public Evaluation {
 public:
  LaneFollowEvaluation(
      const EvaluationConfig& config,
      const std::shared_ptr<PlanningInternal>& internal);

  bool Evaluate(Frame* const frame) override;

  bool CalculateCost(const int& sequence_id, Frame* const frame) override;


 private:


};
  
} // namespace planning
} // namespace deepway 

#endif // PLANNING_TASKS_DECIDERS_EUDM_EVALUATION_LANE_FOLLOW_EVALUATION_H_