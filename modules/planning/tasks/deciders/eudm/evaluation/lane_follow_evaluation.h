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

  bool CalculateCosts(Frame* const frame) override;

 private:
  bool CalculateOneScenarioCost(const EudmScenario& scenario,
                                const ActionSequence& action_sequence,
                                double* const cost,
                                Frame* const frame,
                                double* efficiency_cost = nullptr,
                                double* safety_cost = nullptr,
                                double* navigation_cost = nullptr,
                                double* platoon_cost = nullptr,
                                double* behavior_cost = nullptr);

  bool CalculateEfficiencyCost(const EudmScenario& scenario,
                               std::vector<double> layer_time,
                               double* const efficiency_cost);

  bool CalculateSafetyCost(const EudmScenario& scenario,
                           std::vector<double> layer_time,
                           double* const safety_cost);

      void GetActionLayerTime(const ActionSequence& action_sequence,
                              std::vector<double>* const layer_time);

  bool CalculateNavigationCost(const ActionSequence& action_sequence,
                               std::vector<double> layer_time,
                               double* const navigation_cost);

  bool CalculatePlatoonCost(const EudmScenario& scenario,
                            const ActionSequence& action_sequence,
                            std::vector<double> layer_time,
                            double* const platoon_cost,
                            Frame* const frame);

  bool CalculateBehaviorCost(const EudmScenario& scenario,
                             const ActionSequence& action_sequence,
                             std::vector<double> layer_time,
                             double* const behavior_cost);
};
  
} // namespace planning
} // namespace deepway 

#endif // PLANNING_TASKS_DECIDERS_EUDM_EVALUATION_LANE_FOLLOW_EVALUATION_H_