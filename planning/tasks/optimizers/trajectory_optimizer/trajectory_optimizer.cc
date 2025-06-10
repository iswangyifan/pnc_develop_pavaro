/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/optimizers/trajectory_optimizer/trajectory_optimizer.h"

#include "common/logger/logger.h"
#include "common/truck_config/truck_config_provider.h"

namespace deepway {
namespace planning {

TrajectoryOptimizer::TrajectoryOptimizer(
    const pnc::TaskConfig& config,
    const std::shared_ptr<PlanningInternal>& internal) 
    : Task(config, internal) {
  task_config_ = config_.trajectory_optimizer_config();
  Init(config);
}

void TrajectoryOptimizer::Init(const pnc::TaskConfig& config) {
  task_config_ = config.trajectory_optimizer_config();
  truck_config_ = pnc::TruckConfigProvider::GetConfig();
  disc_radius_ = CalculateDiscRadius();

  bool handle_lane_constraints = false;
  if (task_config_.has_handle_lane_constraints()) {
    handle_lane_constraints = task_config_.handle_lane_constraints();
  } else {
    AWARN << "Trajectory Optimizer Config do Not have handle_lane_constraints config, set False.";
  }

  if (task_config_.has_corridor_config()) {
    
    double safe_margin = 0.2;
    if (task_config_.has_safe_margin()) {
      safe_margin = task_config_.safe_margin();
    } else {
      AWARN << "Trajectory Optimizer Config do Not have safe_margin config, set 0.2m.";
    }
    corridor_.Init(internal_, 
                   task_config_.corridor_config(), 
                   disc_radius_, 
                   safe_margin, 
                   handle_lane_constraints,
                   task_config_.dt(),
                   task_config_.horizon());
  } else {
    AERROR << "Trajectory Optimizer Config do Not have Corridor Config.";
  }

  if (!task_config_.has_ilqr_slover_config()) {
    AERROR << "Trajectory Optimizer Config do Not Ilqr Config.";
  } else {
    ilqr_.Init(task_config_.ilqr_slover_config(), 
               task_config_.num_of_disc(),
               task_config_.dt(),
               task_config_.horizon(),
               handle_lane_constraints);
  }
  
}
  
void TrajectoryOptimizer::Reset() {

}

bool TrajectoryOptimizer::Process(
    std::shared_ptr<ReferenceLineInfo> const reference_line_info, 
    Frame* const frame) {
  (void)reference_line_info;
  return Process(frame);
}

bool TrajectoryOptimizer::Process(Frame* const frame) {
  Task::Process(frame);
  if (!GetCoarseTrajectory(frame)) {
    AERROR << "Get Coarse Trajectory Failed.";
    return false;
  }
  if (!corridor_.Process(
           frame, 
           coarse_trajectory_,
           &corridor_constraints_, 
           &left_lane_constraints_, 
           &right_lane_constraints_)) {
    AERROR << "Corridor Process Failed.";
    return false;
  }
  
  //TODO(mpt): update weights
  ilqr_.UpdateWeight(task_config_.lqr_weight(), task_config_.ilqr_weight());

  const pnc::TrajectoryPoint& start_point = frame->planning_start_point();
  std::vector<pnc::TrajectoryPoint> opt_trajectory;
  if (!ilqr_.Optimize(
           start_point, 
           coarse_trajectory_, 
           corridor_constraints_, 
           left_lane_constraints_, 
           right_lane_constraints_, 
           &opt_trajectory)) {
    AERROR << "Ilqr Solver Optimize Fialed.";
    return false;
  }
  return true;
}

double TrajectoryOptimizer::CalculateDiscRadius() {
  auto tractor_params = truck_config_.tractor_config();
  int num_of_disc = task_config_.num_of_disc();
  double length = tractor_params.length();
  double width = tractor_params.width();

  double disc_radius = std::hypot(width / 2.0, length / 2.0 / num_of_disc);
  return disc_radius;
}

bool TrajectoryOptimizer::GetCoarseTrajectory(
    Frame* const frame) {
  const EudmData* euda_data_ptr = frame->eudm_data();
  if (euda_data_ptr == nullptr) {
    AERROR << "Eudm Data in nullptr.";
    return false;
  }
  if (!euda_data_ptr->has_opt_future()) {
    AERROR << "Eudm Data do not have opt_future.";
    return false;
  }
  if (euda_data_ptr->opt_future().realized_scenarios_size() == 0) {
    AERROR << "Eudm Data do not have realized_scenarios.";
    return false;
  }
  auto& future = euda_data_ptr->opt_future();
  if (future.ego_trajectory_size() == 0) {
    AERROR << "Eudm Data do not have trajectory_points.";
    return false;
  }
  coarse_trajectory_.clear();
  for (const auto& pt : future.ego_trajectory()) {
    coarse_trajectory_.push_back(pt);
  }
  return true;
}

}  // namespace planning
}  // namespace deepway