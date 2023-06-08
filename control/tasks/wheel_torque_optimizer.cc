/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "control/tasks/wheel_torque_optimizer.h"

#include "common/math/math_utils.h"
#include "common/truck_state/truck_state_provider.h"
#include "math.h"

namespace deepway {
namespace control {

constexpr double GRA_ACC = 9.8;

WheelTorqueOptimizer::WheelTorqueOptimizer(
    const pnc::TaskConfig &config,
    const std::shared_ptr<DependencyInjector> &injector)
    : Task(config, injector) {
  injector_ = injector;
  name_ = "WHEEL_TORQUE_OPTIMIZER";
}

WheelTorqueOptimizer::~WheelTorqueOptimizer() {}

bool WheelTorqueOptimizer::Init(const pnc::TaskConfig &config) {

  control_config_ = config.wheel_torque_optimizer_config();
  AINFO << "[MpcOptimizer] task config: " << control_config_.ShortDebugString();
  ts_ = control_config_.ts();
  wheel_rolling_radius_ = 0.525;  // read from vehicle config

  // init filers
  digital_filter_wheel_torque_ = pnc::FirstOrderLowPassFilter(
      ts_, control_config_.wheel_torque_filter_cutoff_freq());
  digital_filter_acceleration_ = pnc::FirstOrderLowPassFilter(
      ts_, control_config_.acceleration_filter_cutoff_freq());
  digital_filter_brake_ = pnc::FirstOrderLowPassFilter(
      ts_, control_config_.break_filter_cutoff_freq());
  digital_filter_pitch_angle_ = pnc::FirstOrderLowPassFilter(
      ts_, control_config_.pitch_angle_filter_cutoff_freq());
      
  AINFO << "[WheelTorqueOptimizer] init success";
  return true;
}

void WheelTorqueOptimizer::GetPathRemain(
    LongitudinalProcessInfo *process_info) {
  int stop_index = 0;
  static constexpr double kSpeedThreshold = 1e-3;
  static constexpr double kForwardAccThreshold = -1e-2;
  static constexpr double kBackWardAccThreshold = 1e-1;
  static constexpr double kParkingSpeed = 0.1;
  if (trajectory_message_->direction() == pnc::Direction::FORWARD) {
    while (stop_index < trajectory_message_->trajectory_point_size()) {
      auto &current_trajectory_point =
          trajectory_message_->trajectory_point(stop_index);
      if (std::fabs(current_trajectory_point.v()) < kSpeedThreshold &&
          current_trajectory_point.a() > kForwardAccThreshold &&
          current_trajectory_point.a() < 0.0) {
        break;
      }
      stop_index++;
    }
  } else  // backward
  {
    while (stop_index < trajectory_message_->trajectory_point_size()) {
      auto &current_trajectory_point =
          trajectory_message_->trajectory_point(stop_index);
      if (current_trajectory_point.v() < kSpeedThreshold &&
          current_trajectory_point.a() < kBackWardAccThreshold &&
          current_trajectory_point.a() > 0.0) {
        break;
      }
      stop_index++;
    }
  }

  if (stop_index == trajectory_message_->trajectory_point_size()) {
    stop_index--;
    if (std::fabs(trajectory_message_->trajectory_point(stop_index).v()) <
        kParkingSpeed) {
      ADEBUG << "[WheelTorqueOptimizer] the last point is selected as parking "
                "point.";
    } else {
      ADEBUG << "[WheelTorqueOptimizer] the last point found in path and speed "
                "> speed deadzone.";
    }

    double s_matched = 0.0;  // TODO: need fix
    process_info->set_path_remain(
        trajectory_message_->trajectory_point(stop_index).path_point().s() -
        s_matched);
  }
}

bool WheelTorqueOptimizer::Execute(const LocalView &local_view,
                                   ControlCommand *cmd) {
  AINFO << "[WheelTorqueOptimizer] Execute success";
  return true;
  trajectory_message_ = local_view.trajectory.get();
  auto chassis = local_view.chassis;
  auto *process_info =
      cmd->mutable_control_process_info()->mutable_longitudinal_process_info();
  process_info->Clear();

  double acceleration_cmd = cmd->raw_acceleration();
  process_info->set_is_full_stop(false);

  // path remain calculation
  GetPathRemain(process_info);

  if (std::fabs(process_info->path_remain()) <
      control_config_.max_path_when_stopped()) {
    acceleration_cmd =
        (chassis->gear_position() == pnc::GearPosition::REVERSE)
            ? std::max(acceleration_cmd,
                       -control_config_.standstill_acceleration())
            : std::min(acceleration_cmd,
                       control_config_.standstill_acceleration());
    ADEBUG << "[WheelTorqueOptimizer] stop location reached";
    process_info->set_is_full_stop(true);
  }

  // acceleration rate limit
  acceleration_cmd = pnc::Clamp(acceleration_cmd,
                                previous_acceleration_cmd_ - cmd->jerk_limit(),
                                previous_acceleration_cmd_ + cmd->jerk_limit());
  previous_acceleration_cmd_ = acceleration_cmd;

  // acceleration physics limit
  acceleration_cmd = pnc::Clamp(acceleration_cmd, cmd->max_deceleration(),
                                cmd->max_acceleration());

  // vice longitudinal dynamics
  // vehicle mass need changed by time
  const double vehicle_mass = 22360;  // 11446 22360 kg
  double force_rolling_resistance =
      vehicle_mass * GRA_ACC * control_config_.coefficient_rolling_resistance();
  double force_air_resistance =
      0.5 * control_config_.coefficient_air_resistance() *
      control_config_.frontal_area() * control_config_.air_density() *
      pnc::TruckStateProvider::speed() * pnc::TruckStateProvider::speed();

  // slope calculation
  double force_grade_resistance = 0.0;
  double vehicle_pitch_angle =
      digital_filter_pitch_angle_.Filter(pnc::TruckStateProvider::pitch());
  if (std::fabs(vehicle_pitch_angle) >
      control_config_.pitch_angle_filter_threshold()) {
    force_grade_resistance =
        vehicle_mass * GRA_ACC * std::sin(vehicle_pitch_angle);
  }

  double force_resistance =
      force_rolling_resistance + force_air_resistance + force_grade_resistance;

  double force_inertial = vehicle_mass * acceleration_cmd;

  double wheel_torque =
      (force_resistance + force_inertial) * wheel_rolling_radius_;

  // wheel torque rate limit
  wheel_torque = pnc::Clamp(
      wheel_torque,
      previous_wheel_torque_ - control_config_.wheel_torque_rate_limit(),
      previous_wheel_torque_ - control_config_.wheel_torque_rate_limit());
  previous_wheel_torque_ = wheel_torque;  // ??

  // wheel torque filter
  wheel_torque = digital_filter_wheel_torque_.Filter(wheel_torque);

  // wheel torque physics limit
  wheel_torque =
      pnc::Clamp(wheel_torque, control_config_.wheel_torque_max_limit(),
                 control_config_.wheel_torque_min_limit());

  cmd->set_wheel_torque(wheel_torque);

  // set gear location, need add more algorithm in L4 project
  if (std::fabs(pnc::TruckStateProvider::speed()) <
          control_config_.max_abs_speed_when_stopped() ||
      chassis->gear_position() == pnc::GearPosition::NEUTRAL) {
    if (trajectory_message_->direction() == pnc::Direction::FORWARD) {
      cmd->set_gear_position(pnc::GearPosition::DRIVE);
    } else {
      cmd->set_gear_position(pnc::GearPosition::REVERSE);
    }

  } else {
    cmd->set_gear_position(chassis->gear_position());
  }

  // return true;
}

void WheelTorqueOptimizer::Reset() {}

}  // namespace control

}  // namespace deepway