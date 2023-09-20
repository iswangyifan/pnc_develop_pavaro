/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "control/processors/post_processor.h"

#include <iomanip>

#include "common/math/math_utils.h"
#include "common/math/math_utils.h"
#include "common/time/time.h"
#include "math.h"

namespace deepway {
namespace control {

bool PostProcessor::Init(const PostProcessorConfig &control_conf) {
bool PostProcessor::Init(const PostProcessorConfig &control_conf) {
  control_conf_ = control_conf;
  ADEBUG << "[PostProcessor] PostProcessorConfig: "
         << control_conf.ShortDebugString();
  ADEBUG << "[PostProcessor] PostProcessor::Init Success.";
  return true;
}

bool PostProcessor::Init(const PostProcessorConfig &control_conf,
                         const std::shared_ptr<DependencyInjector> &injector) {
bool PostProcessor::Init(const PostProcessorConfig &control_conf,
                         const std::shared_ptr<DependencyInjector> &injector) {
  injector_ = injector;
  ADEBUG << "[MassIdentification] load vehicle config.";
  truck_param_ = pnc::TruckConfigProvider::GetConfig();
  return Init(control_conf);
}

bool PostProcessor::Proc(ControlCommand *control_command) {
bool PostProcessor::Proc(ControlCommand *control_command) {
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
    control_command->set_gear(pnc::GearPosition::GEAR_D);

    control_command->set_acceleration(control_conf_.soft_estop_brake());
  }
  pre_steering_target_ = control_command->steering();
  const double curent_time = pnc::Time::NowInSeconds();

  // for control interface test
  if (FLAGS_real_vehicle_control_interface_test) {
    pnc::GearPosition gear_position;
    // lateral control
    control_command->set_steering_isvalid(true);

    if (control_count_ < control_conf_.time_count()) {
      control_command->set_steering(control_command->speed() * 180 / 3.14);

      switch (control_conf_.gear_before()) {
        case 0:
          gear_position = pnc::GearPosition::GEAR_N;
          break;
        case 1:
          gear_position = pnc::GearPosition::GEAR_D;
          break;
        case 2:
          gear_position = pnc::GearPosition::GEAR_R;
          break;
        case 3:
          gear_position = pnc::GearPosition::GEAR_P;
          break;
        default:
          gear_position = pnc::GearPosition::GEAR_UNKNOWN;
          break;
      }
      control_command->set_gear(gear_position);

      control_command->set_wheel_torque(control_conf_.wheel_torque_before());
      control_command->set_decelerate(control_conf_.decelerate_before());
      control_command->set_parking_brake(control_conf_.parking_brake_before());
    } else {
      double steer_second = pre_steering_target_ + 10;

      steer_second =
          pnc::Clamp(steer_second, control_command->speed() * 180 / 3.14 - 5,
                     control_command->speed() * 180 / 3.14 + 5);

      ADEBUG << "11: " << control_command->speed() * 180 / 3.14;
      if (std::fabs(steer_second) > 800) {
        steer_second = 800;
      }

      control_command->set_steering(steer_second);

      switch (control_conf_.gear_after()) {
        case 0:
          gear_position = pnc::GearPosition::GEAR_N;
          break;
        case 1:
          gear_position = pnc::GearPosition::GEAR_D;
          break;
        case 2:
          gear_position = pnc::GearPosition::GEAR_R;
          break;
        case 3:
          gear_position = pnc::GearPosition::GEAR_P;
          break;
        default:
          gear_position = pnc::GearPosition::GEAR_UNKNOWN;
          break;
      }
      control_command->set_gear(gear_position);

      control_command->set_wheel_torque(control_conf_.wheel_torque_after());
      control_command->set_decelerate(control_conf_.decelerate_after());
      control_command->set_parking_brake(control_conf_.parking_brake_after());
    }

    control_command->set_steering_rate(control_conf_.steering_rate());

    pre_steering_target_ = control_command->steering();

    ADEBUG << "[PostProcessor] steer_angle command: "
           << control_command->steering() << " deg.";
    ADEBUG << "[PostProcessor] steer_angle rate command: "
           << control_command->steering_rate() << " deg/s";
    // longituidal control
    control_command->set_wheel_torque_isvalid(true);
    control_command->set_decelerate_isvalid(true);

    ADEBUG << "[PostProcessor] wheel_torque_cmd: "
           << control_command->wheel_torque();
    ADEBUG << "[PostProcessor] brake_acceleration_cmd: "
           << control_command->decelerate();
    ADEBUG << "[PostProcessor] gear position: " << control_command->gear();
  }

  // control_command->set_wheel_torque(control_conf_.wheel_torque_after());
  // control_command->set_decelerate(control_conf_.decelerate_after());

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