/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_TRAJECTORY_EVALUATOR_H_
#define PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_TRAJECTORY_EVALUATOR_H_

#include <memory>

#include "tasks/task.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/types.h"
#include "common/obstacle/obstacle.h"
#include "common/truck_config/truck_config_provider.h"

namespace deepway {
namespace planning {

class TrajectoryEvaluator {
 public:
  TrajectoryEvaluator() = default;
  ~TrajectoryEvaluator() = default;

  void Init(const MultiCandiTrajOptimizerConfig& task_config);

  // Returns the index of the best trajectory. Returns -1 if no valid trajectory
  // found.
  int Evaluate(Frame* const frame,
               std::shared_ptr<ReferenceLineInfo> const reference_line_info,
               const std::vector<const Obstacle*>& obstacles,
               const std::string& last_best_lane_id, double target_speed,
               std::vector<EvaluatorCandidate>* const candidates);

 private:
  double EvaluateSingleTrajectory(
      Frame* const frame,
      std::shared_ptr<ReferenceLineInfo> const reference_line_info,
      const std::vector<const Obstacle*>& obstacles,
      const std::string& last_best_lane_id, double target_speed,
      EvaluatorCandidate* const candidate);

  double ComputeSafetyCost(const std::vector<State>& states,
                           const std::vector<const Obstacle*>& obstacles);

  double ComputeProgressCost(const std::vector<State>& states,
                             double target_speed);

  double ComputeComfortCost(const std::vector<Control>& controls);

  double ComputeConsistencyCost(Frame* const frame,
                                const std::string& candi_lane_id,
                                const std::string& last_best_lane_id);

  double ComputeReferenceCost(
      Frame* const frame, const std::string& candi_lane_id,
      std::shared_ptr<ReferenceLineInfo> const reference_line_info);

  double ComputeTrajectoryDeviationCost(
      Frame* const frame, const std::string& candi_lane_id,
      const std::vector<State>& states);

    double ComputeIllegalLaneChangeCost(
      Frame* const frame, const std::string& candi_lane_id,
      std::shared_ptr<ReferenceLineInfo> const cur_reference_line_info);

  bool CheckCollision(const std::vector<State>& states,
                      const std::vector<const Obstacle*>& obstacles);

  bool CheckTrajectoryValid(const std::vector<State>& states);

  std::vector<const Obstacle*> FilterObstacles(
      Frame* const frame,
      const std::vector<const Obstacle*>& obstacles);

 private:
  MultiCandiTrajOptimizerConfig task_config_;
  EvaluateWeights weights_;
  pnc::TruckConfig truck_config_;

  double truck_length_ = 0.0;
  double truck_width_ = 0.0;
};

}  // namespace planning
}  // namespace deepway

#endif // PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_TRAJECTORY_EVALUATOR_H_