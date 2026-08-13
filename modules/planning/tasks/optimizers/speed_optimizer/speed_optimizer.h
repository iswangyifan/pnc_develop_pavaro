/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_OPTIMIZERS_SPEED_OPTIMIER_SPEED_OPTIMIZER_H_
#define PLANNING_TASKS_OPTIMIZERS_SPEED_OPTIMIER_SPEED_OPTIMIZER_H_

#include <memory>
#include <unordered_map>
#include "common/math/interpolation_2d.h"
#include "tasks/optimizers/speed_optimizer/kinematic_limit.h"
#include "tasks/task.h"
#include "planning_task_config.pb.h"
#include "common/obstacle/obstacle.h"
#include "tasks/optimizers/speed_optimizer/piecewise_jerk_speed_optimizer.h"

namespace deepway {
namespace planning {

class SpeedOptimizer : public Task {
 public:
  SpeedOptimizer(const pnc::TaskConfig& config,
                 const std::shared_ptr<PlanningInternal>& internal);
  void Init(const pnc::TaskConfig& config) override;
  void Reset() override;
  bool Process(std::shared_ptr<ReferenceLineInfo> const reference_line_info,
               Frame* const frame) override;
  std::string DebugString() const;
  void DrawDebugInfo(const bool res);

 private:
  double MinVelocity(const double t, const double init_v, const double init_a);
  bool OptimizationWeightsSchedulerInit();
  SpeedOptimizerWeights LookupOptimizerWights();
  bool FindTargetObstacle();
  void GetTargetObstacleAcc();
  double GetObsTime(std::string obs_id);

  void CreateLogFile(std::fstream& log_file, const std::string& name);
  bool AddEndConstraints(double* const end_s, double* const end_v);
  const Obstacle* FindCrossingObstacleInTurn(Frame* const frame);

 private:
  // Crossing obstacle memory: keep crossing identity for 1 second
  std::string prev_crossing_obs_id_ = "";
  double crossing_obs_first_detect_time_ = 0.0;

  std::vector<std::pair<double, double>> ds_bounds_;
  std::vector<std::pair<double, double>> s_bounds_;

  std::vector<KinematicState> lower_kine_state_;
  std::vector<KinematicState> upper_kine_state_;

  pnc::Interpolation2D s_ref_weights_scheduler_;
  pnc::Interpolation2D ds_ref_weights_scheduler_;
  pnc::Interpolation2D dds_weights_scheduler_;
  pnc::Interpolation2D ddds_weights_scheduler_;
  Obstacle* target_obstacle_ = nullptr;
  bool has_stop_obstacle_ = false;
  Obstacle* stop_obstacle_ = nullptr;
  KinematicLimit kine_limit_;

  std::string pre_obs_id_ = "";
  double obs_start_time_ = 0.0;

  double pre_obs_v_ = 0.0;
  double target_obstacle_acceleration_ = 0.0;
  pnc::MeanFilter acc_mean_filter_ = pnc::MeanFilter(5);

  double pre_a_obs_ = 0.0;

  std::shared_ptr<PiecewiseJerkSpeedOptimizer> piecewise_jerk_speed_optimizer;

};

}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TASKS_OPTIMIZERS_SPEED_OPTIMIER_SPEED_OPTIMIZER_H_
