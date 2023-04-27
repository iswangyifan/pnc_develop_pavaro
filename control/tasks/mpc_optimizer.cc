/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "control/tasks/mpc_optimizer.h"

namespace deepway {
namespace control {

MpcOptimizer::MpcOptimizer(const pnc::TaskConfig &config,
                           const std::shared_ptr<DependencyInjector> &injector)
    : Task(config, injector) {
  injector_ = injector;
}

MpcOptimizer::~MpcOptimizer() {}

bool MpcOptimizer::LoadMpcConfig() {
  // load mpc configs...
  return true;
}

bool MpcOptimizer::Init() {
  // mpc controller init.
  // InitFilers();
  // LoadMpcGainScheduler();

  return true;
}

bool MpcOptimizer::Init(const pnc::TaskConfig &config) {
  task_conf_ = config;
  // AINFO <<"task config: "<< task_conf_.ShortDebugString();
  Init();

  return true;
}

bool MpcOptimizer::Execute(const LocalView &local_view, ControlCommand *cmd) {
  Task::Execute(local_view, cmd);

  // auto status = ComputeControlCommand(local_view, cmd);

  // return status;
  AINFO << "MpcOptimizer::Execute Success! ";
  return true;
}

bool MpcOptimizer::ComputeControlCommand(const LocalView &local_view,
                                         ControlCommand *cmd) {
  return true;
}

void MpcOptimizer::Reset() {}

}  // namespace control
}  // namespace deepway