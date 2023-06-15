/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "control/tasks/steer_angle_optimizer.h"

namespace deepway {
namespace control {

SteerAngleOptimizer::SteerAngleOptimizer(
    const pnc::TaskConfig &config,
    const std::shared_ptr<DependencyInjector> &injector)
    : Task(config, injector) {
  injector_ = injector;
  name_ = "STEER_ANGLE_OPTIMIZER";
}

SteerAngleOptimizer::~SteerAngleOptimizer() {}

bool SteerAngleOptimizer::Init(const pnc::TaskConfig &config) {
  control_config_ = config.steer_angle_optimizer_config();
  AINFO << "[MpcOptimizer] task config: " << control_config_.ShortDebugString();

  ts_ = control_config_.ts();

  // init leadlag controller
  leadlag_controller_.Init(control_config_.leadlag_config(), ts_);

  AINFO << "[SteerAngleOptimizer] Execute success";
  return true;
}

bool SteerAngleOptimizer::Execute(const LocalView &local_view,
                                  ControlCommand *cmd) {

  double steer_angle = cmd->raw_steering();
  


  // limit the steering command at curent speed 

  // cmd->set_
  AINFO << "[SteerAngleOptimizer] Execute success";
  return true;
}


void SteerAngleOptimizer::Reset() {}

}  // namespace control

}  // namespace deepway