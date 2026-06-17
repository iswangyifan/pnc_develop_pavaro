/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_CONSTRAINT_PROJECTION_H_
#define PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_CONSTRAINT_PROJECTION_H_

#include "tasks/optimizers/multi_candi_traj_optimizer/types.h"
#include "planning_task_config.pb.h"
#include "truck_config.pb.h"
#include "common/frame/frame.h"

#include <unordered_map>

namespace deepway {
namespace planning {

class ConstraintProjection {
 public:
  ConstraintProjection() = default;
  ~ConstraintProjection() = default;

  void Init(const std::shared_ptr<PlanningInternal>& internal,
            const MultiCandiTrajOptimizerConfig& config);

  bool GenerateObstacleEllipse(
      Frame* const frame,
      std::shared_ptr<ReferenceLineInfo> const reference_line_info);

  bool GenerateObstacleEllipsePlatoon(
      Frame* const frame,
      std::shared_ptr<ReferenceLineInfo> const reference_line_info);

  bool ProjectControl(const std::vector<Control>& U_traj,
                      AdmmData* const admm_data);

  bool ProjectState(
      Frame* const frame,
      std::shared_ptr<ReferenceLineInfo> const reference_line_info,
      const std::vector<State>& X_traj, const std::vector<State>& X_ref,
      AdmmData* const admm_data);

 private:
  void ProjectRoadBound(
      Frame* const frame,
      std::shared_ptr<ReferenceLineInfo> const reference_line_info,
      AdmmData* const admm_data);

  bool ProjectObstacles(
      std::shared_ptr<ReferenceLineInfo> const reference_line_info,
      const std::vector<State>& X_ref, const std::vector<Position>& X_targets,
      AdmmData* const admm_data);

  void ProjectThetaAndVelocity(
      const std::vector<State>& X_ref,
      AdmmData* const admm_data);

  void DetermineObstaclePassDirection(
      std::shared_ptr<ReferenceLineInfo> const reference_line_info,
      const ObstacleEllipse& obs, const std::vector<State>& X_ref,
      const Eigen::MatrixXd& tx_ref, const Eigen::MatrixXd& ty_ref,
      double truck_width_half);

 private:
  std::shared_ptr<PlanningInternal> internal_;
  MultiCandiTrajOptimizerConfig config_;
  pnc::TruckConfig truck_config_;
  Control u_min_;
  Control u_max_;
  int horizon_;
  double dt_;
  
  std::vector<ObstacleEllipse> obstacle_ellipses_;
  // Persistent state for topological decisions (1: Left, -1： Right)
  std::unordered_map<std::string, double> target_directions_;
};

}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TASKS_OPTIMIZERS_MULTI_CANDI_TRAJ_OPTIMIZER_CONSTRAINT_PROJECTION_H_
