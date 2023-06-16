/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "control/tasks/wheel_torque_optimizer.h"

#include "common/math/math_utils.h"
#include "common/truck_state/truck_state_provider.h"
#include "control/common/control_gflags.h"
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
  preview_time_ = control_config_.preview_window() * ts_;
  vehicle_jerk_limit_ = control_config_.vehicle_jerk_limit();

  AINFO << "[MpcOptimizer] load vehicle config";
  truck_param_ = pnc::TruckConfigProvider::GetConfig();
  wheel_rolling_radius_ = truck_param_.wheel_rolling_radius();  // 0.525m
  max_acceleration_ =
      truck_param_.tractor_config().max_acceleration();  // 2m/s^2
  max_deceleration_ =
      truck_param_.tractor_config().max_deceleration();  // 5m/s^2
  tractor_mass_min_limit_ = truck_param_.tractor_config()
                                .tractor_mass_min_limit();  // tractor min mass
  tractor_mass_max_limit_ = truck_param_.tractor_config()
                                .tractor_mass_max_limit();  // tractor max mass
  tractor_trailer_mass_min_limit_ =
      truck_param_.trailer_config()
          .tractor_trailer_mass_min_limit();  // tractor + empty trailer
  tractor_trailer_mass_max_limit_ =
      truck_param_.trailer_config().tractor_trailer_mass_max_limit();  //

  // init filers
  InitFilters();

  AINFO << "[WheelTorqueOptimizer] init success";
  return true;
}

void WheelTorqueOptimizer::InitFilters() {
  // low pass filter
  if (FLAGS_enable_digital_filter_wheel_torque) {
    digital_filter_wheel_torque_ = pnc::FirstOrderLowPassFilter(
        ts_, control_config_.wheel_torque_filter_cutoff_freq());
  }

  if (FLAGS_enable_digital_filter_acceleration) {
    digital_filter_acceleration_ = pnc::FirstOrderLowPassFilter(
        ts_, control_config_.acceleration_filter_cutoff_freq());
  }

  if (FLAGS_enable_digital_filter_brake) {
    digital_filter_brake_ = pnc::FirstOrderLowPassFilter(
        ts_, control_config_.break_filter_cutoff_freq());
  }

  if (FLAGS_enable_digital_filter_pitch_angle) {
    digital_filter_pitch_angle_ = pnc::FirstOrderLowPassFilter(
        ts_, control_config_.pitch_angle_filter_cutoff_freq());
  }
  // mean filter
  if (FLAGS_enable_mean_filter_vehicle_mass) {
    mean_filter_vehicle_mass_ =
        pnc::MeanFilter(control_config_.vehicle_mass_filter_window_size());
  }
}

bool WheelTorqueOptimizer::Execute(const LocalView &local_view,
                                   ControlCommand *const cmd) {
  AINFO << "[WheelTorqueOptimizer] enter Execute. ";
  // // for steer angle optimizer debug----------------------------------------
  // return true;
  // // for steer angle optimizer debug----------------------------------------
  trajectory_message_ = local_view.trajectory.get();
  chassis_ = local_view.chassis.get();
  trajectory_analyzer_ = TrajectoryAnalyzer(trajectory_message_);
  auto process_info =
      cmd->mutable_control_process_info()->mutable_longitudinal_process_info();
  process_info->Clear();

  // calculate preview point
  double current_control_time = pnc::Time::NowInSeconds();
  double preview_control_time = current_control_time + preview_time_;
  pnc::TrajectoryPoint preview_point =
      trajectory_analyzer_.QueryNearestPointByAbsoluteTime(
          preview_control_time);

  injector_->set_preview_speed_reference(preview_point.v());
  injector_->set_preview_acceleration_reference(preview_point.a());

  // 1. get raw acceleration
  double brake_acceleration_cmd = cmd->raw_acceleration();
  AINFO << "[WheelTorqueOptimizer] brake_acceleration_cmd after PathRemain: "
        << brake_acceleration_cmd;

  // 2. judge enter full stop or not
  CalculateCommandByPathRemain(process_info, &brake_acceleration_cmd);
  AINFO << "[WheelTorqueOptimizer] brake_acceleration_cmd after PathRemain: "
        << brake_acceleration_cmd;

  // 3. acceleration physics limit
  brake_acceleration_cmd = pnc::Clamp(
      brake_acceleration_cmd, -1 * max_deceleration_, max_acceleration_);
  AINFO << "[WheelTorqueOptimizer] brake_acceleration_cmd after physics limit: "
        << brake_acceleration_cmd;

  // 4. vehicle stop logic
  acceleration_cmd_kinematic_ =
      -std::abs(injector_->speed_reference() * injector_->speed_reference() /
                (2 * std::max(injector_->path_remain(), 0.1)));
  acceleration_cmd_kinematic_ =
      pnc::Clamp(acceleration_cmd_kinematic_, -2.0, 0.0);
  // 溜车 + 刹停逻辑
  if (injector_->path_remain() < 5.0) {
    brake_acceleration_cmd =
        std::max(brake_acceleration_cmd, acceleration_cmd_kinematic_);
    if (injector_->path_remain() < 1.0 &&
        injector_->preview_acceleration_reference() < 0.01) {
      brake_acceleration_cmd = -1.0;
    }
    // 超越停车点，更大的制动
    if (injector_->path_remain() < -1.0) {
      brake_acceleration_cmd = -2.0;
    }
  }
  if (injector_->path_remain() <= 2.0 &&
      pnc::TruckStateProvider::speed() <= 0.01 &&
      injector_->preview_acceleration_reference() < 0.01) {
    brake_acceleration_cmd = -1.0;
  }

  // 5. acceleration rate limit
  brake_acceleration_cmd = pnc::Clamp(
      brake_acceleration_cmd, previous_acceleration_cmd_ - vehicle_jerk_limit_,
      previous_acceleration_cmd_ + vehicle_jerk_limit_);
  previous_acceleration_cmd_ = brake_acceleration_cmd;
  AINFO << "[WheelTorqueOptimizer] brake_acceleration_cmd after rate limit: "
        << brake_acceleration_cmd;

  if (FLAGS_enable_digital_filter_acceleration) {
    brake_acceleration_cmd =
        digital_filter_acceleration_.Filter(brake_acceleration_cmd);
  }

  // 6. vice longitudinal dynamics
  double wheel_torque_cmd =
      InverseLongitudinalModel(process_info, brake_acceleration_cmd);
  AINFO << "[WheelTorqueOptimizer] wheel_torque_cmd after "
           "InverseLongitudinalModel: "
        << wheel_torque_cmd;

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

  // wheel torque rate limit
  wheel_torque_cmd = pnc::Clamp(
      wheel_torque_cmd,
      previous_wheel_torque_cmd_ - control_config_.wheel_torque_rate_limit(),
      previous_wheel_torque_cmd_ + control_config_.wheel_torque_rate_limit());
  previous_wheel_torque_cmd_ = wheel_torque_cmd;  // ??
  AINFO << "[WheelTorqueOptimizer] wheel_torque_cmd after rate limit: "
        << wheel_torque_cmd;

  // wheel torque filter
  if (FLAGS_enable_digital_filter_wheel_torque) {
    wheel_torque_cmd = digital_filter_wheel_torque_.Filter(wheel_torque_cmd);
    AINFO << "[WheelTorqueOptimizer] wheel_torque_cmd after filter: "
          << wheel_torque_cmd;
  }

  // wheel torque physics limit
  wheel_torque_cmd =
      pnc::Clamp(wheel_torque_cmd, control_config_.wheel_torque_max_limit(),
                 control_config_.wheel_torque_min_limit());
  AINFO << "[WheelTorqueOptimizer] wheel_torque_cmd after physics limit: "
        << wheel_torque_cmd;

  use_ebs_brake = 1;  // this meaning ?
  if (use_ebs_brake &&
      vehicle_deceleration_count_ >= control_command_switch_count) {
    cmd->set_decelerate(brake_acceleration_cmd);
    cmd->set_wheel_torque(0);
  } else {
    cmd->set_decelerate(brake_acceleration_cmd);
    cmd->set_wheel_torque(wheel_torque_cmd);
  }

  AINFO << "[WheelTorqueOptimizer] wheel_torque_cmd: " << wheel_torque_cmd;
  AINFO << "[WheelTorqueOptimizer] brake_acceleration_cmd: "
        << brake_acceleration_cmd;

  // set gear location, need add more algorithm in L4 project
  CalculateGearPositionCommand(cmd);

  AINFO << "[WheelTorqueOptimizer] Execute success";
  return true;
}

void WheelTorqueOptimizer::CalculateCommandByPathRemain(
    LongitudinalProcessInfo *const process_info,
    double *const brake_acceleration_cmd) {
  // path remain calculation
  GetPathRemain(process_info);

  if (full_stop_) {
    *brake_acceleration_cmd = control_config_.standstill_acceleration();
    ADEBUG << "[WheelTorqueOptimizer] stop position reached";
    process_info->set_is_full_stop(true);

    if (((std::fabs(injector_->preview_acceleration_reference()) >
              control_config_.max_abs_acceleration_when_stopped() ||
          std::fabs(injector_->preview_speed_reference()) >
              control_config_.max_abs_speed_when_stopped()) &&
         std::abs(injector_->path_remain()) >
             control_config_.max_path_when_stopped())) {
      ++quit_full_stop_count_;
    } else {
      quit_full_stop_count_ = 0;
    }
    if (quit_full_stop_count_ > control_config_.quit_full_stop_threshold()) {
      full_stop_ = false;
      quit_full_stop_count_ = 0;
    }

  } else {
    process_info->set_is_full_stop(false);

    if (((std::fabs(injector_->preview_acceleration_reference()) <=
              control_config_.max_abs_acceleration_when_stopped() &&
          std::fabs(injector_->preview_speed_reference()) <=
              control_config_.max_abs_speed_when_stopped()) ||
         std::abs(injector_->path_remain()) <
             control_config_.max_path_when_stopped())) {
      ++enter_full_stop_count_;
    } else {
      enter_full_stop_count_ = 0;
    }
    if (enter_full_stop_count_ > control_config_.enter_full_stop_threshold()) {
      full_stop_ = true;
      enter_full_stop_count_ = 0;
    }
  }
}

void WheelTorqueOptimizer::GetPathRemain(
    LongitudinalProcessInfo *const process_info) {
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
      ADEBUG << "[WheelTorqueOptimizer] the last point is selected as parking "
                "point.";
    } else {
      ADEBUG << "[WheelTorqueOptimizer] the last point found in path and speed "
                "> speed deadzone.";
    }

    double s_matched = injector_->s_matched();
    process_info->set_path_remain(
        trajectory_message_->trajectory_point(stop_index).path_point().s() -
        s_matched);
    injector_->set_path_remain(
        trajectory_message_->trajectory_point(stop_index).path_point().s() -
        s_matched);
    AINFO << "[WheelTorqueOptimizer]  path remain: "
          << injector_->path_remain();
  }
}

double WheelTorqueOptimizer::InverseLongitudinalModel(
    LongitudinalProcessInfo *const process_info,
    const double &acceleration_cmd) {
  // vehicle mass need changed by time
  const double vehicle_mass = CalculateVehicleMass();  // 11446 22360 kg
  process_info->set_vehicle_mass(vehicle_mass);
  double force_rolling_resistance =
      vehicle_mass * GRA_ACC * control_config_.coefficient_rolling_resistance();
  AINFO << "[WheelTorqueOptimizer] force_rolling_resistance: "
        << force_rolling_resistance;

  double force_air_resistance =
      0.5 * control_config_.coefficient_air_resistance() *
      control_config_.frontal_area() * control_config_.air_density() *
      pnc::TruckStateProvider::speed() * pnc::TruckStateProvider::speed();
  AINFO << "[WheelTorqueOptimizer] force_air_resistance: "
        << force_air_resistance;

  // slope calculation
  double vehicle_pitch_angle = 0.0;
  if (FLAGS_enable_digital_filter_pitch_angle) {
    vehicle_pitch_angle =
        digital_filter_pitch_angle_.Filter(pnc::TruckStateProvider::pitch());
  } else {
    vehicle_pitch_angle = pnc::TruckStateProvider::pitch();
  }

  double force_grade_resistance = 0.0;
  if (std::fabs(vehicle_pitch_angle) >
      control_config_.pitch_angle_filter_threshold()) {
    force_grade_resistance =
        vehicle_mass * GRA_ACC * std::sin(vehicle_pitch_angle);
  }
  AINFO << "[WheelTorqueOptimizer] force_grade_resistance: "
        << force_grade_resistance;

  double force_resistance =
      force_rolling_resistance + force_air_resistance + force_grade_resistance;

  double force_inertial = vehicle_mass * acceleration_cmd;
  AINFO << "[WheelTorqueOptimizer] force_inertial: " << force_inertial;
  double wheel_torque =
      (force_resistance + force_inertial) * wheel_rolling_radius_;
  return wheel_torque;
}

// vehicle mass need changed by time, this function may be abstract to a single
// class
const double WheelTorqueOptimizer::CalculateVehicleMass() {
  double vehicle_mass = 22360;  // get from chassis?
  if (FLAGS_enable_mean_filter_vehicle_mass) {
    vehicle_mass = mean_filter_vehicle_mass_.Update(vehicle_mass);
  }

  if (pnc::TruckStateProvider::is_trailer_jointed()) {
    vehicle_mass = pnc::Clamp(vehicle_mass, tractor_trailer_mass_min_limit_,
                              tractor_trailer_mass_max_limit_);
    AINFO << "[WheelTorqueOptimizer] tractor and tailer. ";
  } else {
    vehicle_mass = pnc::Clamp(vehicle_mass, tractor_mass_min_limit_,
                              tractor_mass_max_limit_);
    AINFO << "[WheelTorqueOptimizer] only tractor. ";
  }
  AINFO << "[WheelTorqueOptimizer] vehicle_mass: " << vehicle_mass;
  return vehicle_mass;
}

void WheelTorqueOptimizer::CalculateGearPositionCommand(
    ControlCommand *const cmd) {
  if (std::fabs(pnc::TruckStateProvider::speed()) <
          control_config_.max_abs_speed_when_stopped() ||
      chassis_->gear_position() == pnc::GearPosition::NEUTRAL) {
    if (trajectory_message_->direction() == pnc::Direction::FORWARD) {
      cmd->set_gear_position(pnc::GearPosition::DRIVE);
    } else {
      cmd->set_gear_position(pnc::GearPosition::REVERSE);
    }
  } else {
    cmd->set_gear_position(chassis_->gear_position());
  }
  AINFO << "[WheelTorqueOptimizer] gear_position: " << cmd->gear_position();
}

void WheelTorqueOptimizer::Reset() {}

}  // namespace control

}  // namespace deepway