/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_OPTIMIZERS_SPEED_OPTIMIER_SPEED_OPTIMIZER_H_
#define PLANNING_TASKS_OPTIMIZERS_SPEED_OPTIMIER_SPEED_OPTIMIZER_H_

#include "planning/tasks/task.h"
#include "planning/tasks/optimizers/speed_optimizer/kinematic_limit.h"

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
  void CreateLogFile(std::fstream& log_file, const std::string& name);

 private:
  std::vector<std::pair<double, double>> ds_bounds_;
  std::vector<std::pair<double, double>> s_bounds_;

  std::vector<KinematicState> lower_kine_state_;
};

}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TASKS_OPTIMIZERS_SPEED_OPTIMIER_SPEED_OPTIMIZER_H_
