/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef CONTROL_TASKS_MPC_OPTIMIZER_H_
#define CONTROL_TASKS_MPC_OPTIMIZER_H_

#include <memory>

#include "control/common/mpc_solver.h"
#include "control/tasks/task.h"

namespace deepway {
namespace control {

class MpcOptimizer : public Task {
 public:
  MpcOptimizer(const pnc::TaskConfig &config,
               const std::shared_ptr<DependencyInjector> &injector);
  ~MpcOptimizer();

  bool Execute(const LocalView &local_view, ControlCommand *cmd) override;

  bool Init(const pnc::TaskConfig &config) override;
  void Reset() override;

 private:
  bool Init();
  bool LoadMpcConfig();
  bool ComputeControlCommand(const LocalView &local_view, ControlCommand *cmd);

 private:
  pnc::TaskConfig task_conf_;
  std::shared_ptr<DependencyInjector> injector_;
  
};

}  // namespace control
}  // namespace deepway

#endif  // CONTROL_TASKS_MPC_OPTIMIZER_H_