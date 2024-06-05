/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_OPTIMIZERS_PATH_OPTIMIER_PATH_OPTIMIZER_H_
#define PLANNING_TASKS_OPTIMIZERS_PATH_OPTIMIER_PATH_OPTIMIZER_H_

#include "planning/tasks/task.h"
#include "planning/tasks/optimizers/path_optimizer/truck_model_optimizer.h"
#include "planning/tasks/optimizers/path_optimizer/mass_point_model_optimizer.h"
#include "planning/tasks/optimizers/path_optimizer/truck_model_optimizer_osqp.h"

namespace deepway {
namespace planning {

class PathOptimizer : public Task {
 public:
  PathOptimizer(const pnc::TaskConfig& config, 
                const std::shared_ptr<PlanningInternal>& internal);
  void Init(const pnc::TaskConfig& config) override;
  void Reset() override;
  bool Process(std::shared_ptr<ReferenceLineInfo> const reference_line_info, 
               Frame* const frame) override;

 private:
  bool OptimizeMultiThread();
  bool OptimizeSequence();
  void DrawSLDebugInfo();
  void DrawCartesianDebugInfo();
  void LogPlannedPath();
  void CreateLogFile(std::fstream& log_file, std::string name);
  void LogInfoToFile();
  bool LookupOptimizerWights(const double speed, PathOptimizerWeights* const weights);
  PathOptimizerWeights InterpolateWeights(
      const PathOptimizerWeightsScheduler& ws_0,
      const PathOptimizerWeightsScheduler& ws_1, 
      const double v);

 private:
  TruckModelOptimizer truck_model_optimizer_;
  // MassPointModelOptimizer truck_model_optimizer_;
  std::vector<TruckModelOptimizer> 
      truck_model_optimizers_{TruckModelOptimizer(), TruckModelOptimizer()};

  // std::vector<TruckModelOptimizerOSQP> 
  //     truck_model_optimizers_{TruckModelOptimizerOSQP(), TruckModelOptimizerOSQP()};
  std::vector<std::pair<double, double>> smooth_kappas_;
  std::vector<double> target_l_;
};

} // namespace planning
} // namespace deepway

#endif // PLANNING_TASKS_OPTIMIZERS_PATH_OPTIMIER_PATH_OPTIMIZER_H_
