/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "control/processors/post_processor.h"

#include <iomanip>

#include "common/time/time.h"
#include "math.h"

namespace deepway {
namespace control {

bool PostProcessor::Init(const PostProcessorConfig& control_conf) {
  control_conf_ = control_conf;
  ADEBUG << "[PostProcessor] PostProcessorConfig: "
         << control_conf.ShortDebugString();
  ADEBUG << "[PostProcessor] PostProcessor::Init Success.";
  return true;
}

bool PostProcessor::Init(const PostProcessorConfig& control_conf,
                         const std::shared_ptr<DependencyInjector>& injector) {
  injector_ = injector;
  ADEBUG << "[MassIdentification] load vehicle config.";
  truck_param_ = pnc::TruckConfigProvider::GetConfig();
  return Init(control_conf);
}

bool PostProcessor::Proc(ControlCommand* control_command) {
  const double task_start_time = pnc::Time::NowInMilliSeconds();

  auto debug = control_command->mutable_debug()->mutable_post_debug();
  debug->Clear();

  if (first_frame_) {
    first_frame_ = false;
  }
  if (injector_->estop()) {
    AERROR << "[PostProcessor] estop control command !";
    // set emergency stop command
    control_command->set_wheel_torque(0.0);
    if (!first_frame_) {
      control_command->set_steering(pre_steering_target_);
    } else {
      control_command->set_steering(
          pnc::TruckStateProvider::front_wheel_angle() *
          truck_param_.tractor_config().steer_ratio() * 180 / M_PI);
    }

    control_command->set_decelerate(control_conf_.soft_estop_brake());
    control_command->set_gear(pnc::GearPosition::DRIVE);

    control_command->set_acceleration(control_conf_.soft_estop_brake());
  }
  pre_steering_target_ = control_command->steering();
  const double curent_time = pnc::Time::NowInSeconds();

  // ADEBUG << "[PostProcessor] set headers for control command.";
  control_command->mutable_header()->set_timestamp_sec(curent_time);
  control_command->mutable_header()->set_module_name("control");
  control_command->mutable_header()->set_sequence_num(++control_count_);
  ADEBUG << "[PostProcessor] control_count:" << control_count_;

  const double task_end_time = pnc::Time::NowInMilliSeconds();
  debug->set_cost_time(task_end_time - task_start_time);

  return true;
}

}  // namespace control
}  // namespace deepway