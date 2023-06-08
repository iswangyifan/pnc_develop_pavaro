/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef CONTROL_TASKS_STEER_ANGLE_OPTIMIZER_H_
#define CONTROL_TASKS_STEER_ANGLE_OPTIMIZER_H_

#include "common/truck_config/truck_config_provider.h"
#include "control/tasks/task.h"

namespace deepway {
namespace control {
class SteerAngleOptimizer : public Task {
 public:
  SteerAngleOptimizer(const pnc::TaskConfig &config,
                      const std::shared_ptr<DependencyInjector> &injector);
  ~SteerAngleOptimizer();
  bool Execute(const LocalView &local_view, ControlCommand *cmd) override;

  bool Init(const pnc::TaskConfig &config) override;
  void Reset() override;
  const std::string& Name() const override { return name_; }

 private:
  std::string name_;
  SteerAngleOptimizerConfig control_config_;


};

}  // namespace control
}  // namespace deepway

#endif  // CONTROL_TASKS_STEER_ANGLE_OPTIMIZER_H_