/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "control/processors/post_processor.h"

namespace deepway {
namespace control {

bool PostProcessor::Init(const PostProcessorConfig& control_conf) {
  control_conf_ = control_conf;
  AINFO << "PostProcessor::Init Success.";
  return true;
}

bool PostProcessor::Init(const PostProcessorConfig& control_conf,
                         const std::shared_ptr<DependencyInjector>& injector) {
  injector_ = injector;
  return Init(control_conf);
  return true;
}

bool PostProcessor::Proc(ControlCommand* control_command) {
  if (injector_->estop()) {
    AERROR << "estop control command !";
    // // set Estop command
    // control_command->set_speed(0);
    // control_command->set_throttle(0);
    // control_command->set_brake(control_conf_.soft_estop_brake());
    // control_command->set_gear_location(Chassis::GEAR_DRIVE);
    // //
    // control_command.mutable_header()->mutable_status()->set_msg(injector_->estop_reason());
  }

  // // set headers...

  return true;
}

}  // namespace control
}  // namespace deepway