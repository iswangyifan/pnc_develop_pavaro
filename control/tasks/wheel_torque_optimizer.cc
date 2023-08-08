/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "control/tasks/wheel_torque_optimizer.h"

#include "common/math/math_utils.h"
#include "common/truck_state/truck_state_provider.h"
#include "control/common/control_gflags.h"
#include "math.h"
#include <iomanip>

namespace deepway {
namespace control {

constexpr double GRA_ACC = 9.8;

WheelTorqueOptimizer::WheelTorqueOptimizer(
    const pnc::TaskConfig &config,
    const std::shared_ptr<DependencyInjector> &injector)
    : Task(config, injector) {}

WheelTorqueOptimizer::~WheelTorqueOptimizer() {}

bool WheelTorqueOptimizer::Init(const pnc::TaskConfig &config) {
  config_ = config.wheel_torque_optimizer_config();
  ADEBUG << "[WheelTorqueOptimizer] WheelTorqueOptimizerConfig: "
         << config_.ShortDebugString();

  truck_param_ = pnc::TruckConfigProvider::GetConfig();

  // init filers
  InitFilters();

  // ADEBUG << "[WheelTorqueOptimizer] init success";
  return true;
}

void WheelTorqueOptimizer::InitFilters() {
  // low pass filter
  if (config_.enable_wheel_torque_filter()) {
    wheel_torque_filter_ = pnc::FirstOrderLowPassFilter(
        FLAGS_control_period, config_.wheel_torque_filter_cutoff_freq());
  }

  if (config_.enable_acceleration_filter()) {
    acceleration_filter_ = pnc::FirstOrderLowPassFilter(
        FLAGS_control_period, config_.acceleration_filter_cutoff_freq());
  }

  if (config_.enable_brake_filter()) {
    brake_filter_ = pnc::FirstOrderLowPassFilter(
        FLAGS_control_period, config_.break_filter_cutoff_freq());
  }

  if (config_.enable_pitch_angle_filter()) {
    pitch_angle_filter_ = pnc::FirstOrderLowPassFilter(
        FLAGS_control_period, config_.pitch_angle_filter_cutoff_freq());
  }
}

bool WheelTorqueOptimizer::Execute(const LocalView &local_view,
                                   ControlCommand *const cmd) {
  const double task_start_time = pnc::Time::NowInMilliSeconds();

  trajectory_message_ = local_view.trajectory.get();
  trajectory_analyzer_ = TrajectoryAnalyzer(trajectory_message_);
  auto debug = cmd->mutable_debug()->mutable_longitudinal_debug();
  debug->Clear();

  // calculate preview point
  double current_control_time = pnc::Time::NowInSeconds();

  if (std::fabs(current_control_time - pre_current_control_time_) < 0.025) {
    current_control_time = pre_current_control_time_ + 0.0200;
  } else {
    ADEBUG << "[WheelTorqueOptimizer]  111111111111111111111111111";
  }
    ADEBUG << "[WheelTorqueOptimizer]  matched point time11: = "
           << std::fixed << std::setprecision(10) << current_control_time
           << " s. ";
  double preview_control_time =
      current_control_time + config_.preview_window() * FLAGS_control_period;

  pnc::TrajectoryPoint preview_point =
      trajectory_analyzer_.QueryNearestPointByAbsoluteTime(
          current_control_time);
  ADEBUG << "[WheelTorqueOptimizer] preview_point: "
         << preview_point.ShortDebugString();
  debug->mutable_preview_point()->CopyFrom(preview_point);
  pre_current_control_time_ = current_control_time;

  preview_speed_reference_ = preview_point.v();
  preview_acceleration_reference_ = preview_point.a();
  // 1. get raw acceleration
  double brake_acceleration_cmd = injector_->acceleration();
  // ADEBUG << "[WheelTorqueOptimizer] raw cmd after PathRemain: "
  //  << brake_acceleration_cmd;

  // 2. judge enter full stop or not
  CalculateCommandByPathRemain(debug, &brake_acceleration_cmd);
  // ADEBUG << "[WheelTorqueOptimizer] after PathRemain:"
  //        << brake_acceleration_cmd;

  // 3. acceleration physics limit
  brake_acceleration_cmd =
      pnc::Clamp(brake_acceleration_cmd,
                 -1 * truck_param_.tractor_config().max_deceleration(),
                 truck_param_.tractor_config().max_acceleration());
  // ADEBUG << "[WheelTorqueOptimizer] cmd after physics limit: "
  //        << brake_acceleration_cmd;

  // 4. vehicle stop logic
  acceleration_cmd_kinematic_ =
      -std::abs(injector_->s_dot_matched() * injector_->s_dot_matched() /
                (2 * std::max(path_remain_, 0.1)));
  acceleration_cmd_kinematic_ =
      pnc::Clamp(acceleration_cmd_kinematic_, -2.0, 0.0);

  if (path_remain_ < 5.0) {
    brake_acceleration_cmd =
        std::max(brake_acceleration_cmd, acceleration_cmd_kinematic_);
    if (path_remain_ < 1.0 && preview_acceleration_reference_ < 0.01) {
      brake_acceleration_cmd = -1.0;
    }
    // if the vehicle pass stop point, take more brake
    if (path_remain_ < -1.0) {
      brake_acceleration_cmd = -2.0;
    }
  }
  if (path_remain_ <= 2.0 && pnc::TruckStateProvider::speed() <= 0.01 &&
      preview_acceleration_reference_ < 0.01) {
    brake_acceleration_cmd = -1.0;
  }

  // 5. acceleration rate limit
  brake_acceleration_cmd =
      pnc::Clamp(brake_acceleration_cmd,
                 previous_acceleration_cmd_ - config_.vehicle_jerk_limit(),
                 previous_acceleration_cmd_ + config_.vehicle_jerk_limit());
  previous_acceleration_cmd_ = brake_acceleration_cmd;
  // ADEBUG << "[WheelTorqueOptimizer] cmd after rate limit: "
  //        << brake_acceleration_cmd;

  if (config_.enable_acceleration_filter()) {
    brake_acceleration_cmd =
        acceleration_filter_.Filter(brake_acceleration_cmd);
  }

  // 6. vice longitudinal dynamics
  double wheel_torque_cmd =
      InverseLongitudinalModel(debug, brake_acceleration_cmd);
  // ADEBUG  << "[WheelTorqueOptimizer] wheel_torque_cmd after "
  // "InverseLongitudinalModel: " << wheel_torque_cmd;

  // 7. acceleration and deceleration exchange strategy
  if (brake_acceleration_cmd >= -0.2) {
    ++vehicle_acceleration_count_;
    vehicle_deceleration_count_ = 0;
  } else {
    vehicle_acceleration_count_ = 0;
    ++vehicle_deceleration_count_;
  }

  const int control_command_switch_count = 5;
  vehicle_acceleration_count_ = pnc::Clamp(vehicle_acceleration_count_, 0,
                                           2 * control_command_switch_count);
  vehicle_deceleration_count_ = pnc::Clamp(vehicle_deceleration_count_, 0,
                                           2 * control_command_switch_count);

  // max motor torque is 500Nm
  bool use_ebs_brake;
  if (vehicle_acceleration_count_ >= control_command_switch_count) {
    brake_acceleration_cmd = 0.0;
    use_ebs_brake = false;
  } else if (vehicle_deceleration_count_ >= control_command_switch_count) {
    wheel_torque_cmd = 0.0;
    brake_acceleration_cmd = pnc::Clamp(brake_acceleration_cmd, -3.0, -1.0);
    use_ebs_brake = true;
  }

  if (pnc::TruckStateProvider::speed() <= 25 / 3.6 && wheel_torque_cmd <= 0) {
    wheel_torque_cmd = 0.0;
    use_ebs_brake = true;
  }

  // 10. wheel torque rate limit
  wheel_torque_cmd = pnc::Clamp(
      wheel_torque_cmd,
      previous_wheel_torque_cmd_ - config_.wheel_torque_rate_limit(),
      previous_wheel_torque_cmd_ + config_.wheel_torque_rate_limit());
  previous_wheel_torque_cmd_ = wheel_torque_cmd;  // ??
  // ADEBUG << "[WheelTorqueOptimizer] cmd after rate limit: " <<
  // wheel_torque_cmd;

  // 11. wheel torque filter
  if (config_.enable_wheel_torque_filter()) {
    wheel_torque_cmd = wheel_torque_filter_.Filter(wheel_torque_cmd);
    // ADEBUG << "[WheelTorqueOptimizer] cmd after filter: " <<
    // wheel_torque_cmd;
  }

  // 12. wheel torque physics limit
  wheel_torque_cmd =
      pnc::Clamp(wheel_torque_cmd, config_.wheel_torque_max_limit(),
                 config_.wheel_torque_min_limit());
  // ADEBUG << "[WheelTorqueOptimizer] cmd after physics limit: "
  //        << wheel_torque_cmd;

  // 13. set control command for real vehicle
  use_ebs_brake = 1;  // this meaning ?
  if (use_ebs_brake &&
      vehicle_deceleration_count_ >= control_command_switch_count) {
    cmd->set_decelerate(brake_acceleration_cmd);
    cmd->set_wheel_torque(0);
  } else {
    cmd->set_decelerate(0.0);
    cmd->set_wheel_torque(wheel_torque_cmd);
  }
  // ADEBUG << "[WheelTorqueOptimizer] wheel_torque_cmd: " <<
  // cmd->wheel_torque(); ADEBUG << "[WheelTorqueOptimizer]
  // brake_acceleration_cmd: "
  //        << cmd->decelerate();

  // accelerate_for_sim for simulation
  cmd->set_speed(pnc::TruckStateProvider::speed());
  // cmd->set_acceleration(brake_acceleration_cmd);
  double sim_acc = injector_->acceleration();
  // sim_acc =
  //     pnc::Clamp(sim_acc, previous_sim_acc_ - config_.vehicle_jerk_limit() /
  //     50,
  //                previous_sim_acc_ + config_.vehicle_jerk_limit() / 50);
  // previous_sim_acc_ = sim_acc;

  cmd->set_acceleration(sim_acc);

  // ADEBUG << "[WheelTorqueOptimizer] acceleration for simulation: "
  //        << cmd->acceleration();

  // 14. set gear location, need add more algorithms in L4 project
  CalculateGearPositionCommand(local_view.chassis->gear_position(), cmd);

  const double task_end_time = pnc::Time::NowInMilliSeconds();
  debug->set_cost_time(task_end_time - task_start_time);
  return true;
}

void WheelTorqueOptimizer::CalculateCommandByPathRemain(
    LongitudinalDebug *const debug, double *const brake_acceleration_cmd) {
  // path remain calculation
  GetPathRemain(debug);

  if (full_stop_) {
    *brake_acceleration_cmd = config_.standstill_acceleration();
    // ADEBUG << "[WheelTorqueOptimizer] stop position reached";
    debug->set_is_full_stop(true);

    if (((std::fabs(preview_acceleration_reference_) >
              config_.max_abs_acceleration_when_stopped() ||
          std::fabs(preview_speed_reference_) >
              config_.max_abs_speed_when_stopped()) &&
         std::abs(path_remain_) > config_.max_path_length_when_stopped())) {
      ++quit_full_stop_count_;
    } else {
      quit_full_stop_count_ = 0;
    }
    if (quit_full_stop_count_ > config_.quit_full_stop_threshold()) {
      full_stop_ = false;
      quit_full_stop_count_ = 0;
    }

  } else {
    debug->set_is_full_stop(false);

    if (((std::fabs(preview_acceleration_reference_) <=
              config_.max_abs_acceleration_when_stopped() &&
          std::fabs(preview_speed_reference_) <=
              config_.max_abs_speed_when_stopped()) ||
         std::abs(path_remain_) < config_.max_path_length_when_stopped())) {
      ++enter_full_stop_count_;
    } else {
      enter_full_stop_count_ = 0;
    }
    if (enter_full_stop_count_ > config_.enter_full_stop_threshold()) {
      full_stop_ = true;
      enter_full_stop_count_ = 0;
    }
  }
}

void WheelTorqueOptimizer::GetPathRemain(LongitudinalDebug *const debug) {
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
  } else {  // backward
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
      // ADEBUG << "[WheelTorqueOptimizer] the point as parking point.";
    } else {
      // ADEBUG << "[WheelTorqueOptimizer] the point by speed condition.";
    }

    double s_matched = injector_->s_matched();
    debug->set_path_remain(
        trajectory_message_->trajectory_point(stop_index).path_point().s() -
        s_matched);
    path_remain_ =
        trajectory_message_->trajectory_point(stop_index).path_point().s() -
        s_matched;
    // ADEBUG << "[WheelTorqueOptimizer] path remain: " << path_remain_;
  }
}

double WheelTorqueOptimizer::InverseLongitudinalModel(
    LongitudinalDebug *const debug, const double &acceleration_cmd) {
  // vehicle mass need changed by time
  const double vehicle_mass = injector_->vehicle_mass();  // 11446 22360 kg
  // ADEBUG << "[WheelTorqueOptimizer] vehicle_mass: " << vehicle_mass;
  debug->set_vehicle_mass(vehicle_mass);
  double force_rolling_resistance =
      vehicle_mass * GRA_ACC * config_.rolling_coefficient();
  // ADEBUG << "[WheelTorqueOptimizer] force_rolling_resistance: "
  //        << force_rolling_resistance;

  double force_air_resistance = 0.5 * config_.aero_coefficient() *
                                config_.frontal_area() * config_.air_density() *
                                pnc::TruckStateProvider::speed() *
                                pnc::TruckStateProvider::speed();
  // ADEBUG << "[WheelTorqueOptimizer] force_air_resistance: "
  //        << force_air_resistance;

  // slope calculation
  double vehicle_pitch_angle = 0.0;
  if (config_.enable_pitch_angle_filter()) {
    vehicle_pitch_angle =
        pitch_angle_filter_.Filter(pnc::TruckStateProvider::pitch());
  } else {
    vehicle_pitch_angle = pnc::TruckStateProvider::pitch();
  }

  double force_grade_resistance = 0.0;
  if (std::fabs(vehicle_pitch_angle) > config_.pitch_angle_filter_threshold()) {
    force_grade_resistance =
        vehicle_mass * GRA_ACC * std::sin(vehicle_pitch_angle);
  }
  // ADEBUG << "[WheelTorqueOptimizer] force_grade_resistance: "
  //        << force_grade_resistance;

  double force_resistance =
      force_rolling_resistance + force_air_resistance + force_grade_resistance;

  double force_inertial = vehicle_mass * acceleration_cmd;
  // ADEBUG << "[WheelTorqueOptimizer] force_inertial: " << force_inertial;
  double wheel_torque =
      (force_resistance + force_inertial) * truck_param_.wheel_rolling_radius();
  return wheel_torque;
}

void WheelTorqueOptimizer::CalculateGearPositionCommand(
    const pnc::GearPosition &gear_position, ControlCommand *const cmd) {
  if (std::fabs(pnc::TruckStateProvider::speed()) <
          config_.max_abs_speed_when_stopped() ||
      gear_position == pnc::GearPosition::NEUTRAL) {
    if (trajectory_message_->direction() == pnc::Direction::FORWARD) {
      cmd->set_gear(pnc::GearPosition::DRIVE);
    } else {
      cmd->set_gear(pnc::GearPosition::REVERSE);
    }
  } else {
    cmd->set_gear(gear_position);
  }
  // ADEBUG << "[WheelTorqueOptimizer] gear_position: " << cmd->gear();
}

void WheelTorqueOptimizer::Reset() {}

}  // namespace control

}  // namespace deepway