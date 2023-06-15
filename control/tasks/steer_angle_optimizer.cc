/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "control/tasks/steer_angle_optimizer.h"

#include "control/common/control_gflags.h"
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

  truck_param_ = pnc::TruckConfigProvider::GetConfig();
  steer_ratio_ = truck_param_.tractor_config().steer_ratio();
  steer_single_direction_max_degree_ =
      truck_param_.tractor_config().max_steer_angle() / 180.0 *
      M_PI;  // 850 to rads
  max_steer_degree_ = steer_single_direction_max_degree_ / steer_ratio_;
  AINFO << "[SteerAngleOptimizer] max_steer_degree: " << max_steer_degree_;  //
  max_steer_rate_ = truck_param_.tractor_config().max_steer_angle_rate() /
                    steer_ratio_ / 180.0 * M_PI;
  AINFO << "[SteerAngleOptimizer] max_steer_rate: "
        << max_steer_rate_;  // 400deg/s

  // load steer limit table
  if (!LoadSteerLimitTable()) {
    return false;
  }

  // init low pass filer
  if (FLAGS_enable_Steer_angle_digital_filter) {
    digital_filter_steer_angle_ = pnc::FirstOrderLowPassFilter(
        ts_, control_config_.digital_filter_cutoff_freq());
  }

  // init leadlag controller
  leadlag_controller_.Init(control_config_.leadlag_config(), ts_);

  AINFO << "[SteerAngleOptimizer] Init success";
  return true;
}

bool SteerAngleOptimizer::LoadSteerLimitTable() {
  const auto &steer_scheduler = control_config_.steer_gain_scheduler();
  pnc::Interpolation1D::DataType xy;
  for (const auto &scheduler : steer_scheduler.scheduler()) {
    xy.push_back(std::make_pair(scheduler.speed(), scheduler.ratio()));
  }
  steer_angle_limit_table_.reset(new pnc::Interpolation1D);
  if (!steer_angle_limit_table_->Init(xy)) {
    AERROR << "[MpcOptimizer] steer_angle_limit_table_ Fail to load gain "
              "scheduler.";
    return false;
  }
  return true;
}

bool SteerAngleOptimizer::Execute(const LocalView &local_view,
                                  ControlCommand *cmd) {
  chassis_ = local_view.chassis.get();
  auto process_info =
      cmd->mutable_control_process_info()->mutable_lateral_process_info();
  process_info->Clear();

  double steer_angle = cmd->raw_steering();
  AINFO << "[SteerAngleOptimizer] raw steer_angle: " << steer_angle;

  // 1. leadlag controller for actuator compensation
  if (FLAGS_enable_leadlag_controller) {
    steer_angle = leadlag_controller_.Control(steer_angle, ts_);
    AINFO << "[SteerAngleOptimizer] steer_angle after leadlag controller: "
          << steer_angle;
  }

  // 2. limit steer angle by current vehicle speed
  double steer_limited_by_speed =
      max_steer_degree_ *
      steer_angle_limit_table_->Interpolate_x(pnc::TruckStateProvider::speed());
  steer_angle = pnc::Clamp(steer_angle, -1 * steer_limited_by_speed,
                           steer_limited_by_speed);
  AINFO << "[SteerAngleOptimizer] steer_angle after limit by vehicle speed: "
        << steer_angle;

  // 3. digital filter
  if (FLAGS_enable_Steer_angle_digital_filter) {
    steer_angle = digital_filter_steer_angle_.Filter(steer_angle);
    AINFO << "[SteerAngleOptimizer] steer_angle after filter: " << steer_angle;
  }

  // 3.5 zero position compensation

  // 4. if vehicle standstill, steering wheel not permited to turn
  AINFO << "[SteerAngleOptimizer] vehicle speed: "
        << pnc::TruckStateProvider::speed();
  if (std::fabs(pnc::TruckStateProvider::speed()) <
          control_config_.steer_angle_not_move_threshold() &&
      (chassis_->gear_position() == pnc::GearPosition::DRIVE ||
       chassis_->gear_position() == pnc::GearPosition::REVERSE)) {
    steer_angle = pre_steering_angle_;
    AINFO << "[SteerAngleOptimizer] steer_angle in standstill: " << steer_angle;
  }

  // 5.  steering wheel rate limit
  steer_angle =
      pnc::Clamp(steer_angle, pre_steering_angle_ - max_steer_rate_ * ts_,
                 pre_steering_angle_ + max_steer_rate_ * ts_);
  AINFO << "[SteerAngleOptimizer] steer_angle after rate limit: "
        << steer_angle;

  // 5.5 clamp the steer angle based on chassis real steer angle
  double real_steer_angel_limit =
      chassis_->steering_angle();  // wheel angle, rad
  AINFO << "[SteerAngleOptimizer] real steer wheel angle: "
        << real_steer_angel_limit << " rad.";
  process_info->set_real_steer_wheel_angle(real_steer_angel_limit);

  steer_angle = pnc::Clamp(
      steer_angle, real_steer_angel_limit - control_config_.real_steer_limit(),
      real_steer_angel_limit + control_config_.real_steer_limit());

  // 6. steering wheel physic limit
  steer_angle = pnc::Clamp(steer_angle, -1 * max_steer_degree_,
                           max_steer_degree_);  // rad
  AINFO << "[SteerAngleOptimizer] steer_angle after physics limit: "
        << steer_angle << " rad.";
  double steering_angle_rate =
      (steer_angle - pre_steering_angle_) / ts_;  // rad/s
  pre_steering_angle_ = steer_angle;

  // 7. final steer command
  double steering_angle_command =
      steer_angle * steer_ratio_ * 180 / M_PI;  // deg
  double steering_angle_rate_command =
      steering_angle_rate * steer_ratio_ * 180 / M_PI;  // deg/s

  cmd->set_steering_target(steering_angle_command);
  cmd->set_steering_rate(steering_angle_rate_command);
  AINFO << "[SteerAngleOptimizer] steer_angle command: "
        << cmd->steering_target() << " deg.";
  AINFO << "[SteerAngleOptimizer] steer_angle rate command: "
        << cmd->steering_rate() << " deg/s";

  AINFO << "[SteerAngleOptimizer] Execute success";
  return true;
}

void SteerAngleOptimizer::Reset() {}

}  // namespace control

}  // namespace deepway