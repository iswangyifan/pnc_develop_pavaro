/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "control/tasks/steer_angle_optimizer.h"

#include "control/common/control_gflags.h"

namespace deepway {
namespace control {

SteerAngleOptimizer::SteerAngleOptimizer(
    const pnc::TaskConfig& config,
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(config, injector) {}

SteerAngleOptimizer::~SteerAngleOptimizer() {}

bool SteerAngleOptimizer::Init(const pnc::TaskConfig& config) {
  config_ = config.steer_angle_optimizer_config();
  // ADEBUG << "[SteerAngleOptimizer] SteerAngleOptimizerConfig: "
  //        << config_.ShortDebugString();
  enable_steering_offset_ = config_.enable_steering_offset();

  truck_param_ = pnc::TruckConfigProvider::GetConfig();
  steer_ratio_ = truck_param_.tractor_config().steer_ratio();
  steer_single_direction_max_degree_ =
      truck_param_.tractor_config().max_steer_angle() / 180.0 * M_PI;
  max_steer_degree_ = steer_single_direction_max_degree_ / steer_ratio_;
  ADEBUG << "max_steer_degree: " << max_steer_degree_;
  // //
  max_steer_rate_ = truck_param_.tractor_config().max_steer_angle_rate() /
                    steer_ratio_ / 180.0 * M_PI;
  ADEBUG << "max_steer_rate: " << max_steer_rate_;  // 400deg/s

  // load steer limit table
  if (!LoadSteerLimitTable()) {
    return false;
  }

  // init low pass filer
  if (config_.enable_steer_angle_filter()) {
    steer_angle_filter_ = pnc::FirstOrderLowPassFilter(
        FLAGS_control_period, config_.angle_filter_cutoff_freq());
  }

  // init leadlag controller, // TODO: config change with vehicle mass
  leadlag_controller_.Init(config_.leadlag_config(), FLAGS_control_period);

  if (enable_steering_offset_) {
    const double wheel_base = 5.00;
    const double num = 1000;
    const double vel_thres = 5.56;
    const double steer_thres = 0.02;  // steering wheel angle 28 deg
    const double limit = 0.01;        // steering wheel angle 14 deg
    steering_offset_estimator_ = std::make_shared<SteeringOffsetEstimator>(
        wheel_base, num, vel_thres, steer_thres, limit);
  }

  // ADEBUG << "[SteerAngleOptimizer] Init success";
  return true;
}

bool SteerAngleOptimizer::LoadSteerLimitTable() {
  const auto& steer_scheduler = config_.steer_gain_scheduler();
  pnc::Interpolation1DLinear::DataType xy;
  for (const auto& scheduler : steer_scheduler.scheduler()) {
    xy.push_back(std::make_pair(scheduler.speed(), scheduler.ratio()));
  }
  steer_angle_limit_table_.reset(new pnc::Interpolation1DLinear);
  if (!steer_angle_limit_table_->Init(xy)) {
    AERROR << "steer_angle_limit_table_ Fail to load gain "
              "scheduler.";
    return false;
  }

  const auto& steer_rate_scheduler = config_.steer_rate_gain_scheduler();
  pnc::Interpolation1DLinear::DataType xy1;
  for (const auto& scheduler : steer_rate_scheduler.scheduler()) {
    xy1.push_back(std::make_pair(scheduler.speed(), scheduler.ratio()));
  }
  steer_rate_limit_table_.reset(new pnc::Interpolation1DLinear);
  if (!steer_rate_limit_table_->Init(xy1)) {
    AERROR << "steer_angle_rate_limit_table_ Fail to load gain "
              "scheduler.";
    return false;
  }

  return true;
}

bool SteerAngleOptimizer::Execute(const LocalView& local_view,
                                  ControlCommand* const cmd) {
  const double task_start_time = pnc::Time::NowInMilliSeconds();

  auto debug = cmd->mutable_debug()->mutable_lateral_debug();
  debug->Clear();

  double steer_angle = injector_->steering();
  ADEBUG << "raw steer_angle: " << steer_angle;

  double real_steering_angle =
      local_view.chassis_info->steer_info().steer_angle_actual();
  if (enable_steering_offset_) {
    // real_steering_angle =
    //     local_view.chassis_info->steer_info().steer_angle_actual() -
    //     steering_offset_estimator_->SteeringOffset() * steer_ratio_;
    debug->set_real_steer_wheel_angle_after_offset(
        local_view.chassis_info->steer_info().steer_angle_actual() -
        steering_offset_estimator_->SteeringOffset() *
            steer_ratio_);  // real angle after offset
  }

  // 1. leadlag controller for actuator compensation
  if (config_.enable_leadlag_controller()) {
    steer_angle =
        leadlag_controller_.Control(steer_angle, FLAGS_control_period);
    ADEBUG << "steer_angle after leadlag: " << steer_angle;
  }

  // 2. limit steer angle by current vehicle speed
  const double steer_limited_by_speed =
      max_steer_degree_ *
      steer_angle_limit_table_->Interpolate(pnc::TruckStateProvider::speed());
  steer_angle = pnc::Clamp(steer_angle, -1 * steer_limited_by_speed,
                           steer_limited_by_speed);
  ADEBUG << "steer_angle after limit by vehicle speed: " << steer_angle;

  // 3. digital filter
  if (config_.enable_steer_angle_filter()) {
    steer_angle = steer_angle_filter_.Filter(steer_angle);
    ADEBUG << "steer_angle after filter: " << steer_angle;
  }

  // 3.5 zero position compensation

  // 4. if vehicle standstill, steering wheel not permited to turn
  if (first_frame_) {
    first_frame_ = false;
  }
  double real_steer_angel_limit =
      real_steering_angle / steer_ratio_;  // wheel angle, rad
  ADEBUG << "real steer wheel angle: " << real_steer_angel_limit << " rad.";
  debug->set_real_steer_wheel_angle(real_steer_angel_limit);
  ADEBUG << "vehicle speed: " << pnc::TruckStateProvider::speed();

  if (std::fabs(pnc::TruckStateProvider::speed()) <
          config_.steer_angle_not_move_threshold() &&
      (local_view.chassis_info->gear_info().gearbox_actual() ==
           pnc::GearPosition::GEAR_D ||
       local_view.chassis_info->gear_info().gearbox_actual() ==
           pnc::GearPosition::GEAR_R)) {
    // how to judge the first frame
    if (!first_frame_) {
      steer_angle = pre_steering_angle_;
    } else {
      steer_angle = real_steer_angel_limit;
    }

    ADEBUG << "steer_angle in standstill: " << steer_angle;
  }

  // 4.5 steering offset compensation
  if (enable_steering_offset_) {
    steering_offset_estimator_->UpdateSteeringOffset(
        local_view.localization,
        local_view.chassis_info->steer_info().steer_angle_actual() /
            steer_ratio_);
    ADEBUG << "steering offset of steering wheel: "
           << steering_offset_estimator_->SteeringOffset() * 180 / M_PI *
                  steer_ratio_
           << " deg.";
    // steer_angle += steering_offset_estimator_->SteeringOffset();
    debug->set_steering_offset(
        steering_offset_estimator_->SteeringOffset());  // steering offset
    debug->set_steer_angle_after_offset(
        steer_angle + steering_offset_estimator_->SteeringOffset());  //
  }

  // 5.  steering wheel rate limit
  const double steer_rate_limited_by_speed =
      max_steer_rate_ *
      steer_rate_limit_table_->Interpolate(pnc::TruckStateProvider::speed());
  steer_angle = pnc::Clamp(
      steer_angle,
      pre_steering_angle_ - steer_rate_limited_by_speed * FLAGS_control_period,
      pre_steering_angle_ + steer_rate_limited_by_speed * FLAGS_control_period);
  ADEBUG << "steer_angle after rate limit: " << steer_angle;

  // 5.5 clamp the steer angle based on chassis real steer angle
  steer_angle = pnc::Clamp(steer_angle,
                           real_steer_angel_limit - config_.real_steer_limit(),
                           real_steer_angel_limit + config_.real_steer_limit());

  // 6. steering wheel physic limit
  steer_angle = pnc::Clamp(steer_angle, -1 * max_steer_degree_,
                           max_steer_degree_);  // rad
  ADEBUG << "steer_angle after physics limit: " << steer_angle << " rad.";
  double steering_angle_rate =
      (steer_angle - pre_steering_angle_) / FLAGS_control_period;  // rad/s

  if (local_view.hnp_status->status() != pnc::HNPStatus::HNP_CONTROL &&
      local_view.hnp_status->status() != pnc::HNPStatus::HNP_MRM_1) {
    steer_angle = real_steer_angel_limit;
  }

  // 7. final steer command
  double steering_angle_command =
      steer_angle * steer_ratio_ * 180 / M_PI;  // deg
  double steering_angle_rate_command =
      steering_angle_rate * steer_ratio_ * 180 / M_PI;  // deg/s
  pre_steering_angle_ = steer_angle;

  ADEBUG << "steer_angle command before offset: " << steering_angle_command
         << " deg.";
  steering_angle_command +=
      config_.angle_filter_cutoff_freq();  // used temporarily for vehicle steer
                                           // wheel offset, remove later

  cmd->set_steering(steering_angle_command);
  // for simulation
  if (FLAGS_enable_control_test) {
    cmd->set_steering(injector_->steering() * steer_ratio_ * 180 / M_PI);
  }
  cmd->set_steering_rate(495.0);

  ADEBUG << "steer_angle command: " << cmd->steering() << " deg.";

  const double task_end_time = pnc::Time::NowInMilliSeconds();
  debug->set_cost_time(task_end_time - task_start_time);
  return true;
}

void SteerAngleOptimizer::Reset() {}

}  // namespace control

}  // namespace deepway
