/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/wheel_torque_optimizer.h"

#include <iomanip>

#include "common/control_gflags.h"
#include "common/math/math_utils.h"
#include "common/truck_state/truck_state_provider.h"
#include "math.h"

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
  // ADEBUG << "WheelTorqueOptimizerConfig: " << config_.ShortDebugString();

  truck_param_ = pnc::TruckConfigProvider::GetConfig();

  // init filers
  InitFilters();
  InitKalmanFilter();
  if (!LoadScheduler()) {
    return false;
  }

  // ADEBUG << "init success";
  return true;
}

bool WheelTorqueOptimizer::LoadScheduler() {
  const auto &resistance_force_table = config_.resistance_force_table();
  pnc::Interpolation2D::DataType xyz1;
  for (const auto &scheduler : resistance_force_table.scheduler()) {
    xyz1.push_back(std::make_tuple(scheduler.speed_kph(), scheduler.mass_kg(),
                                   scheduler.force_n()));
  }
  resistance_force_interpolation_.reset(new pnc::Interpolation2D);
  if (!resistance_force_interpolation_->Init(xyz1)) {
    AERROR << "Fail to load resistance force table";
    return false;
  }
  return true;
}

void WheelTorqueOptimizer::InitFilters() {
  // low pass filter
  if (config_.enable_wheel_torque_filter()) {
    wheel_torque_filter_ = pnc::SecondOrderLowPassFilter(
        FLAGS_control_period, config_.wheel_torque_filter_cutoff_freq());
  }

  if (config_.enable_acceleration_filter()) {
    acceleration_filter_ = pnc::SecondOrderLowPassFilter(
        FLAGS_control_period, config_.acceleration_filter_cutoff_freq());
  }

  if (config_.enable_acceleration_mean_filter()) {
    acceleration_mean_filter_ = pnc::MeanFilter(static_cast<std::uint_fast8_t>(
        config_.acceleration_mean_filter_window()));
  }

  if (config_.enable_brake_filter()) {
    brake_filter_ = pnc::SecondOrderLowPassFilter(
        FLAGS_control_period, config_.break_filter_cutoff_freq());
  }

  if (config_.enable_pitch_angle_filter()) {
    pitch_angle_filter_ = pnc::SecondOrderLowPassFilter(
        FLAGS_control_period, config_.pitch_angle_filter_cutoff_freq());
  }
}

void WheelTorqueOptimizer::InitKalmanFilter() {
  // kalman filter
  int n = 1;  // Number of states
  int m = 1;  // Number of measurements
  double dt = FLAGS_control_period;  // Time step, 0.02s
  double gamma = 1.0; // error covariance value
  double x0 = 0;
  MatrixXd A(n, n);          // System dynamics matrix
  MatrixXd B(n, 1);          // System dynamics matrix
  MatrixXd C(m, n);          // Output matrix
  MatrixXd D(m, 1);          // Output matrix
  MatrixXd Q(n + 1, n + 1);  // Process noise covariance
  MatrixXd R(m, m);          // Measurement noise covariance
  MatrixXd P(n + 1, n + 1);  // Estimate error covariance
  A << 0;
  B << 1;
  C << 1;
  D << 0;
  Q << 5e-2, 0, 0, 2e-2;
  R << 1e-1;
  P << gamma, 0, 0, gamma;
  acceleration_kalman_filter_.Init(x0, dt, A, B, C, D, Q, R, P);
}


bool WheelTorqueOptimizer::Execute(const LocalView &local_view,
                                   ControlCommand *const cmd) {
  const double task_start_time = pnc::Time::NowInMilliSeconds();

  trajectory_message_ = local_view.trajectory.get();
  trajectory_analyzer_.Update(trajectory_message_);
  auto debug = cmd->mutable_debug()->mutable_longitudinal_debug();
  debug->Clear();

  // calculate preview point
  double current_control_time = pnc::Time::NowInSeconds();
  // ADEBUG << " matched point time11: = " << std::fixed
  //        << std::setprecision(10) << current_control_time << " s. ";
  double preview_control_time =
      current_control_time + config_.preview_window() * FLAGS_control_period;
  preview_point_ =
      trajectory_analyzer_.QueryNearestPointByAbsoluteTime(preview_control_time)
          .second;
  // ADEBUG << "preview_point_: " << preview_point_.ShortDebugString();
  debug->mutable_preview_point()->CopyFrom(preview_point_);
  // pre_current_control_time_ = current_control_time;

  preview_speed_reference_ = preview_point_.v();
  preview_acceleration_reference_ = preview_point_.a();
  const double kEmergencyBrake = -4.0;
  bool is_emergency_brake = false;
  if (preview_acceleration_reference_ < kEmergencyBrake) {
    is_emergency_brake = true;
  }
  ADEBUG << "preview(v, a): " << preview_speed_reference_ << ", "
         << preview_acceleration_reference_;
  ADEBUG << "is_emergency_brake: " << is_emergency_brake;

  // 1. get raw acceleration
  double acceleration_cmd = injector_->acceleration();
  ADEBUG << "raw cmd after lon_controller: " << acceleration_cmd;

  // 2. judge enter full stop or not
  CalculateCommandByPathRemain(debug, &acceleration_cmd);
  // ADEBUG << "after PathRemain:"
  //        << acceleration_cmd;
  debug->set_acc_after_path_remain(acceleration_cmd);

  // 3. acceleration physics limit
  acceleration_cmd = pnc::Clamp(
      acceleration_cmd, pnc::TruckStateProvider::GetMaxDeceleration(),
      pnc::TruckStateProvider::GetMaxAcceleration());
  ADEBUG << "max acc limit: " << pnc::TruckStateProvider::GetMaxAcceleration();
  ADEBUG << "cmd after physics limit: " << acceleration_cmd;
  debug->set_acc_after_clamp(acceleration_cmd);

  // 4. vehicle stop logic
  acceleration_cmd_kinematic_ = -std::fabs(pnc::TruckStateProvider::speed() *
                                           pnc::TruckStateProvider::speed() /
                                           (2 * std::max(path_remain_, 1.0)));
  debug->set_acc_kinematic(acceleration_cmd_kinematic_);

  acceleration_cmd_kinematic_ =
      pnc::Clamp(acceleration_cmd_kinematic_, -2.5, 0.0);
  ADEBUG << "acceleration_cmd_kinematic_: " << acceleration_cmd_kinematic_
         << ", path_remain_: " << path_remain_;
  debug->set_acc_kinematic_after_clamp(acceleration_cmd_kinematic_);

  const double veh_mass = injector_->vehicle_mass();
  ADEBUG << "veh_mass: " << veh_mass;
  double phase_one_path_threshold = 0.0;
  double phase_two_path_threshold = 0.0;
  double phase_three_path_threshold = 0.0;
  double phase_one_decelerate = 0.0;
  double phase_two_decelerate = 0.0;
  double phase_three_decelerate = 0.0;
  if (veh_mass > 12000 && veh_mass < 19500) {
    phase_one_path_threshold = config_.phase_one_path_threshold();
    phase_two_path_threshold = config_.phase_two_path_threshold();
    phase_three_path_threshold = config_.phase_three_path_threshold();
    phase_one_decelerate = config_.phase_one_decelerate();
    phase_two_decelerate = config_.phase_two_decelerate();
    phase_three_decelerate = config_.phase_three_decelerate();
  } else if (veh_mass > 33000) {
    phase_one_path_threshold = config_.phase_one_path_threshold_for_full();
    phase_two_path_threshold = config_.phase_two_path_threshold_for_full();
    phase_three_path_threshold = config_.phase_three_path_threshold_for_full();
    phase_one_decelerate = config_.phase_one_dec_for_full();
    phase_two_decelerate = config_.phase_two_dec_for_full();
    phase_three_decelerate = config_.phase_three_dec_for_full();
  }

  // 蠕行会下发-0.2，顿挫
  // if (pnc::TruckStateProvider::speed() > 0.01 &&
  //     path_remain_ < phase_one_path_threshold) {
  //   acceleration_cmd = std::min(acceleration_cmd, acceleration_cmd_kinematic_);
  //   debug->set_acc_after_phase_one(acceleration_cmd);
  //   ADEBUG << "enter phase_one_path_threshold, acc: " << acceleration_cmd;
  //   if (acceleration_cmd > -0.01) {
  //     acceleration_cmd = -0.2;
  //   }
  // }

  // 蠕行下发-1，顿挫
  // if (path_remain_ < phase_two_path_threshold) {
  //   acceleration_cmd = std::min(phase_two_decelerate, acceleration_cmd);
  //   debug->set_acc_after_phase_two(acceleration_cmd);
  //   ADEBUG << "enter phase_two_path_threshold, acc: " << acceleration_cmd;
  // }

  // 蠕行下发-1.6，顿挫
  // // if the vehicle pass stop point, take more brake
  // if (path_remain_ < phase_three_path_threshold) {
  //   acceleration_cmd = std::min(acceleration_cmd, phase_three_decelerate);
  //   debug->set_acc_after_phase_three(acceleration_cmd);
  //   ADEBUG << "enter phase_three_path_threshold, acc: " << acceleration_cmd;
  // }
  
  // !!!Maintain a safe distance to the leader vehicle
  ADEBUG << "scenario_type: "
         << trajectory_message_->scenario_status().scenario_type()
         << ", preview_acceleration_reference_: " << preview_acceleration_reference_
         << ", preview_speed_reference_: " << preview_speed_reference_
         << ", speed_difference: " 
         << trajectory_message_->platooning_status()
                .join_platoon_status()
                .speed_difference()
         << ", front_bumper_distance: "
         << trajectory_message_->platooning_status()
                .join_platoon_status()
                .front_bumper_distance();
  if (trajectory_message_->scenario_status().scenario_type() ==
      pnc::ScenarioType::PLATOON) {
    if (preview_acceleration_reference_ < 0.0 &&
        preview_speed_reference_ < 8.0 / 3.6 &&
        pnc::TruckStateProvider::speed() > 0.5 &&
        trajectory_message_->has_platooning_status() &&
        trajectory_message_->platooning_status()
                .join_platoon_status()
                .front_bumper_distance() < 6.0 && 
        trajectory_message_->platooning_status()
                .join_platoon_status()
                .speed_difference() <= -2.0) {
      ADEBUG << "Too close to leader vehicle";
      acceleration_cmd = std::min(-1.6, acceleration_cmd);
    }
  }

  // 5. acceleration rate limit
  if (!is_emergency_brake) {
    if (previous_acceleration_cmd_ > 0.0) {
      acceleration_cmd = pnc::Clamp(
          acceleration_cmd,
          previous_acceleration_cmd_ -
              config_.vehicle_jerk_limit() * FLAGS_control_period,
          previous_acceleration_cmd_ +
              config_.vehicle_jerk_limit() * FLAGS_control_period);
    } else {
      pnc::Clamp(acceleration_cmd,
                 previous_acceleration_cmd_ -
                     config_.vehicle_jerk_limit() * FLAGS_control_period,
                 previous_acceleration_cmd_ +
                     config_.vehicle_jerk_limit() * FLAGS_control_period);
    }
  } else {
    const double kEmergencyJerk = 10.0;
    acceleration_cmd = pnc::Clamp(
        acceleration_cmd,
        previous_acceleration_cmd_ - kEmergencyJerk * FLAGS_control_period,
        previous_acceleration_cmd_ + 0.5 * kEmergencyJerk * FLAGS_control_period);
  }

  ADEBUG << "cmd after rate limit: " << acceleration_cmd
         << ", previous_acceleration_cmd_: " << previous_acceleration_cmd_;
  previous_acceleration_cmd_ = acceleration_cmd;
  debug->set_acc_after_limited_rate(acceleration_cmd);

  if (config_.enable_acceleration_filter()) {
    acceleration_cmd = acceleration_filter_.Filter(acceleration_cmd);
    debug->set_acc_after_low_pass_filter(acceleration_cmd);
    ADEBUG << "cmd after second low pass filter: " << acceleration_cmd;
  }

  if (config_.enable_acceleration_mean_filter()) {
    acceleration_cmd = acceleration_mean_filter_.Update(acceleration_cmd);
    debug->set_acc_after_mean_filter(acceleration_cmd);
    ADEBUG << "cmd after mean filter: " << acceleration_cmd;
  }
  
  // limit second start
  double limit_second_start = 6.0;
  const int stop_index = trajectory_message_->trajectory_point_size() - 1;
  bool standstill_brake =
      trajectory_message_->vehicle_body_control().temporary_stop_request();
  limit_second_start = std::min(
      config_.limit_second_start_threshold(),
      std::fabs(trajectory_message_->trajectory_point(stop_index).v()) * 2 +
          8.0);
  // if (trajectory_message_->trajectory_point(stop_index).v() < 1.2) {
  //   if (path_remain_ <= limit_second_start &&
  //   pnc::TruckStateProvider::speed() < 0.1 && previous_acceleration_cmd_ <
  //   0.01) {
  //     acceleration_cmd = -1.0;
  //     // debug->set_acc_after_phase_two(acceleration_cmd);
  //     // ADEBUG << "enter phase_two_path_threshold, acc: " <<
  //     acceleration_cmd;
  //   }
  // }
  // if ((path_remain_ <= limit_second_start &&
  //      pnc::TruckStateProvider::speed() < 0.5 &&
  //      previous_acceleration_cmd_ < 0.01) ||
  //     (pnc::TruckStateProvider::speed() < 0.2 &&
  //      trajectory_message_->trajectory_point(stop_index).v() < 0.2) ||
  //     (pnc::TruckStateProvider::speed() < 0.5 && standstill_brake)) {
  //   acceleration_cmd = -1.0;
  //   // debug->set_acc_after_phase_two(acceleration_cmd);
  //   // ADEBUG << "enter phase_two_path_threshold, acc: " << acceleration_cmd;
  // }
  // ADEBUG << "stop_index v: "
  //        << trajectory_message_->trajectory_point(stop_index).v();
  // ADEBUG << "standstill_brake: " << standstill_brake;
  // ADEBUG << "limit_second_start: " << limit_second_start;
  // ADEBUG << "path_remain_: " << path_remain_;

  if (trajectory_message_->replan_reason() == "lane_break" &&
       trajectory_message_->is_replan()) {
        if (pnc::TruckStateProvider::speed() < 0.3) {
          acceleration_cmd = -2.0;
        } else if (pnc::TruckStateProvider::speed() < 0.5) {
          acceleration_cmd = -1.0;
        }   
    // debug->set_acc_after_phase_two(acceleration_cmd);
    // ADEBUG << "enter phase_two_path_threshold, acc: " << acceleration_cmd;
  }

  ADEBUG << "replan_reason: "
         << trajectory_message_->replan_reason();
  ADEBUG << "is_replan: " << trajectory_message_->is_replan();
  ADEBUG << "speed: " << pnc::TruckStateProvider::speed();

  //   if (path_remain_ < -1.5) {
  //     acceleration_cmd = std::min(acceleration_cmd, -2.0);
  //     debug->set_acc_after_min_fixed_value(acceleration_cmd);
  //     ADEBUG << "path_remain_ < -1 acc: " << acceleration_cmd;
  //   }

  // 6. vice longitudinal dynamics
  double wheel_torque_cmd = InverseLongitudinalModel(debug, local_view, acceleration_cmd);
  
  // 扭矩补偿
  if (pnc::TruckStateProvider::speed() <= 2.0) {
    wheel_torque_cmd = 1.0 * wheel_torque_cmd;
  } else {
    wheel_torque_cmd = 1.4 * wheel_torque_cmd;
  }

  ADEBUG << "wheel_torque_cmd after "
            "InverseLongitudinalModel: "
         << wheel_torque_cmd << ", real wheel torque: "
         << local_view.chassis_info->throttle_info().motor_torque_actual();

  // 7. acceleration and deceleration exchange strategy
  // if (acceleration_cmd >= -0.2) {
  //     ++vehicle_acceleration_count_;
  //     vehicle_deceleration_count_ = 0;
  // } else {
  //     vehicle_acceleration_count_ = 0;
  //     ++vehicle_deceleration_count_;
  // }

  if (config_.enable_slope_compensation()) {
    double vehicle_pitch_angle = 0.0;
    vehicle_pitch_angle =
        pnc::Clamp(pnc::TruckStateProvider::pitch(), -0.05, 0.05);
    if (config_.enable_pitch_angle_filter()) {
      vehicle_pitch_angle = pitch_angle_filter_.Filter(vehicle_pitch_angle);
    }
    acceleration_cmd += (-0.5 * GRA_ACC * vehicle_pitch_angle);
    debug->set_acc_after_slope_compensation(acceleration_cmd);
    ADEBUG << "torque_cmd after slope compensation: " << acceleration_cmd;
  }

  // previous_acceleration_cmd_ = acceleration_cmd;

  double critical_acc_using_negative_torque = 0.0;
  if (veh_mass > 12000 && veh_mass < 19500) {
    critical_acc_using_negative_torque =
        FLAGS_ctrl_critical_acc_using_negative_torque_for_empty;
  } else if (veh_mass > 33000) {
    critical_acc_using_negative_torque =
        FLAGS_ctrl_critical_acc_using_negative_torque_for_full;
  } else {
    AWARN << "veh mass is neither empty nor full! use default critical acc";
    critical_acc_using_negative_torque =
        FLAGS_ctrl_critical_acc_using_negative_torque_for_full;
  }
  ADEBUG << "critical_acc_using_negative_torque: "
         << critical_acc_using_negative_torque;

  double brake_acceleration_cmd = 0.0;
  if (config_.enable_negative_torque_dec()) {
    double veh_max_rng_tq = std::max(
        local_view.chassis_info->throttle_info().veh_max_rgn_tq(), -25000.0);
    ADEBUG << "config_.enable_negative_torque_dec(): "
           << config_.enable_negative_torque_dec()
           << ", veh_max_rng_tq: " << veh_max_rng_tq;

    ADEBUG << "wheel_torque_cmd: " << wheel_torque_cmd
           << " 0.98 * veh_max_rng_tq: " << 0.98 * veh_max_rng_tq;
    ADEBUG << "acceleration_cmd: " << acceleration_cmd;

    // 加减速切换逻辑
    if ((wheel_torque_cmd < 0.98 * veh_max_rng_tq && acceleration_cmd < -0.2) ||
        acceleration_cmd < critical_acc_using_negative_torque) {
      ++count_acc2dec_;
      count_dec2acc_ = 0;
    } else if (acceleration_cmd >= 0.0) {
      count_acc2dec_ = 0;
      ++count_dec2acc_;
    }
    ADEBUG << "FLAGS_ctrl_counter_threshold_before_using_ebs: "
           << FLAGS_ctrl_counter_threshold_before_using_ebs;
    const int theshold_switching_acc_dec =
        FLAGS_ctrl_counter_threshold_before_using_ebs;
    count_acc2dec_ =
        pnc::Clamp(count_acc2dec_, 0, 2 * theshold_switching_acc_dec);
    count_dec2acc_ =
        pnc::Clamp(count_dec2acc_, 0, 2 * theshold_switching_acc_dec);

    bool use_ebs_brake = false;
    if (count_dec2acc_ >= theshold_switching_acc_dec) {
      use_ebs_brake = false;
    } else if (count_acc2dec_ >= theshold_switching_acc_dec) {
      use_ebs_brake = true;
      ADEBUG << "count_acc2dec, use ebs brake";
    }

    // 低速减速度缓冲区
    if (pnc::TruckStateProvider::speed() <= 2.0) {
      if (acceleration_cmd < 0 && acceleration_cmd >= -0.4) {
        use_ebs_brake = false;
      }
    }

    // 跟停处理，需要ebs
    const double kStationError = -2.0;
    double station_error = injector_->station_error();
    if (pnc::TruckStateProvider::speed() <= 2.0 &&
        (station_error < kStationError || path_remain_ < kStationError)) {
      use_ebs_brake = true;
      ADEBUG << "station error, use ebs brake";
    }
    ADEBUG << "station_error, path_remain_: " << station_error << ", "
           << path_remain_;

    ADEBUG << "use_ebs_brake: " << use_ebs_brake;
    if (use_ebs_brake) {
      ADEBUG << "dec as using ebs: " << brake_acceleration_cmd;
      brake_acceleration_cmd = std::min(acceleration_cmd, 0.0);
      wheel_torque_cmd = 0.0;
    } else {
      brake_acceleration_cmd = 0.0;
    }

    // 低于10km/h，不能使用负扭矩
    if (pnc::TruckStateProvider::speed() <= 10 / 3.6) {
      brake_acceleration_cmd = std::min(acceleration_cmd, 0.0);
      wheel_torque_cmd = std::max(wheel_torque_cmd, 0.0);
    }

    ADEBUG << "brake_acceleration_cmd: " << brake_acceleration_cmd
           << ", wheel_torque_cmd: " << wheel_torque_cmd;

  } else {
    double dec_change_threshold =
        pnc::TruckStateProvider::speed() <= 62 / 3.6 ? -0.1 : -0.2;
    if (wheel_torque_cmd >= 500.0) {
      ++vehicle_acceleration_count_;
      vehicle_deceleration_count_ = 0;
    } else if (acceleration_cmd <= dec_change_threshold) {
      vehicle_acceleration_count_ = 0;
      ++vehicle_deceleration_count_;
    }

    const int control_command_switch_count = 5;
    vehicle_acceleration_count_ = pnc::Clamp(vehicle_acceleration_count_, 0,
                                             2 * control_command_switch_count);
    vehicle_deceleration_count_ = pnc::Clamp(vehicle_deceleration_count_, 0,
                                             2 * control_command_switch_count);

    int dec_change_count_threshold =
        pnc::TruckStateProvider::speed() <= 62 / 3.6 ? 1 : 5;
    if (vehicle_deceleration_count_ >= dec_change_count_threshold) {
      if (pnc::TruckStateProvider::speed() <= 62 / 3.6) {
        brake_acceleration_cmd = std::min(acceleration_cmd, -0.3);
      } else {
        brake_acceleration_cmd = std::min(acceleration_cmd, 0.0);
      }

      brake_acceleration_cmd = std::min(acceleration_cmd, 0.0);
      wheel_torque_cmd = 0;
    } else if (vehicle_acceleration_count_ >= control_command_switch_count) {
      brake_acceleration_cmd = 0.0;
    }
  }

  // add control decelerate rate limit
  if (!config_.enable_negative_torque_dec()) {
    brake_acceleration_cmd = pnc::Clamp(
        brake_acceleration_cmd,
        previous_brake_acceleration_cmd_ -
            config_.brake_acceleration_rate_limit() * 2 * FLAGS_control_period,
        previous_brake_acceleration_cmd_ +
            config_.brake_acceleration_rate_limit() * FLAGS_control_period);
  }

  // if vehicle not in gear D, set wheel torque to zero.
  ADEBUG << "real gear position: "
         << local_view.chassis_info->gear_info().gearbox_actual();
  if (local_view.chassis_info->gear_info().gearbox_actual() !=
      pnc::GearPosition::GEAR_D) {
    wheel_torque_cmd = 0.0;
  }

  // 12. wheel torque physics limit
  if (!config_.enable_negative_torque_dec()) {
    // 10. wheel torque rate limit
    wheel_torque_cmd = pnc::Clamp(
        wheel_torque_cmd,
        previous_wheel_torque_cmd_ -
            config_.wheel_torque_rate_limit() * 4 * FLAGS_control_period,
        previous_wheel_torque_cmd_ +
            config_.wheel_torque_rate_limit() * FLAGS_control_period);
    ADEBUG << "torque_cmd after rate limit: " << wheel_torque_cmd;

    // 11. wheel torque filter
    if (config_.enable_wheel_torque_filter()) {
      wheel_torque_cmd = wheel_torque_filter_.Filter(wheel_torque_cmd);
      ADEBUG << "torque_cmd after filter: " << wheel_torque_cmd;
    }

    wheel_torque_cmd =
        pnc::Clamp(wheel_torque_cmd, config_.wheel_torque_max_limit(),
                   config_.wheel_torque_min_limit());
    ADEBUG << "torque_cmd after physics limit: " << wheel_torque_cmd;
    if (brake_acceleration_cmd < -0.01) {
      wheel_torque_cmd = 0.0;
    }
  } else {
    wheel_torque_cmd = pnc::Clamp(
      wheel_torque_cmd,
      previous_wheel_torque_cmd_ -
          config_.wheel_torque_rate_limit() * 4 * FLAGS_control_period,
      previous_wheel_torque_cmd_ +
          config_.wheel_torque_rate_limit() * FLAGS_control_period);
    ADEBUG << "torque_cmd after rate limit else: " << wheel_torque_cmd;
    wheel_torque_cmd =
        std::min(wheel_torque_cmd, config_.wheel_torque_max_limit());
  }

  if (last_stop_flag_ == 1 && trajectory_message_->replan_reason() != "lane_break") {
    start_control_counter_ = 60;
  }

  if (start_control_counter_ > 1) {
    start_control_counter_ = start_control_counter_ - 1;
  }
  ADEBUG << "start_control_counter_: " << start_control_counter_;

  // 起步12000Nm，顿挫，冲击感
  // if (start_control_counter_ > 1 && pnc::TruckStateProvider::speed() < 10/3.6) {
  //   wheel_torque_cmd = 12000;
  //   wheel_torque_cmd = pnc::Clamp(
  //     wheel_torque_cmd,
  //     previous_wheel_torque_cmd_ - 12000 * FLAGS_control_period,
  //     previous_wheel_torque_cmd_ + 12000 * FLAGS_control_period);
  //   ADEBUG << "wheel_torque_cmd_start: " << wheel_torque_cmd;
  // }

  if (trajectory_message_->replan_reason() == "lane_break") {
    last_stop_flag_ = 1;
  } else {
    last_stop_flag_ = 0;
  }
  ADEBUG << "last_stop_flag_: " << last_stop_flag_;


  // 13. set control command for real vehicle
  if (local_view.hnp_status->status() != pnc::HNPStatus::HNP_CONTROL &&
      local_view.hnp_status->status() != pnc::HNPStatus::HNP_MRM_1) {
    wheel_torque_cmd =
        local_view.chassis_info->throttle_info().motor_torque_actual();
  }

  // 14. limit max_wheel_torque
  double veh_max_drv_tq =
      local_view.chassis_info->throttle_info().veh_max_drv_tq();
  double veh_max_rgn_tq =
      local_view.chassis_info->throttle_info().veh_max_rgn_tq();
  wheel_torque_cmd =
      pnc::Clamp(wheel_torque_cmd, veh_max_rgn_tq, veh_max_drv_tq);
  ADEBUG << "wheel_torque_cmd, veh_max_rgn_tq, veh_max_drv_tq: "
         << wheel_torque_cmd << ", " << veh_max_rgn_tq << ", "
         << veh_max_drv_tq;

  // if (path_remain_ > 5) {
  //   if (veh_mass > 12000 && veh_mass < 19500) {
  //     if (brake_acceleration_cmd > -0.180000 &&
  //         brake_acceleration_cmd < 0.000000) {
  //       brake_acceleration_cmd =
  //           brake_acceleration_cmd * FLAGS_ctrl_dec_scale_zeroth_for_empty;
  //       ADEBUG << "zeroth_for_empty: " << FLAGS_ctrl_dec_scale_zeroth_for_empty;
  //     } else if (brake_acceleration_cmd > -0.300000 &&
  //               brake_acceleration_cmd < -0.180000) {
  //       brake_acceleration_cmd =
  //           brake_acceleration_cmd * FLAGS_ctrl_dec_scale_first_for_empty;
  //       ADEBUG << "first_for_empty: " << FLAGS_ctrl_dec_scale_first_for_empty;
  //     } else if (brake_acceleration_cmd > -0.600000 &&
  //               brake_acceleration_cmd < -0.300000) {
  //       brake_acceleration_cmd =
  //           brake_acceleration_cmd * FLAGS_ctrl_dec_scale_second_for_empty;
  //       ADEBUG << "second_for_empty: " << FLAGS_ctrl_dec_scale_second_for_empty;
  //     } else if (brake_acceleration_cmd > -0.800000 &&
  //               brake_acceleration_cmd < -0.600000) {
  //       brake_acceleration_cmd =
  //           brake_acceleration_cmd * FLAGS_ctrl_dec_scale_third_for_empty;
  //       ADEBUG << "third_for_empty: " << FLAGS_ctrl_dec_scale_third_for_empty;
  //     } else if (brake_acceleration_cmd > -1.000000 &&
  //               brake_acceleration_cmd < -0.800000) {
  //       brake_acceleration_cmd =
  //           brake_acceleration_cmd * FLAGS_ctrl_dec_scale_fourth_for_empty;
  //       ADEBUG << "fourth_for_empty: " << FLAGS_ctrl_dec_scale_fourth_for_empty;
  //     } else if (brake_acceleration_cmd > -1.200000 &&
  //               brake_acceleration_cmd < -1.000000) {
  //       brake_acceleration_cmd =
  //           brake_acceleration_cmd * FLAGS_ctrl_dec_scale_fifth_for_empty;
  //       ADEBUG << "fifth_for_empty: " << FLAGS_ctrl_dec_scale_fifth_for_empty;
  //     } else if (brake_acceleration_cmd > -1.400000 &&
  //               brake_acceleration_cmd < -1.200000) {
  //       brake_acceleration_cmd =
  //           brake_acceleration_cmd * FLAGS_ctrl_dec_scale_sixth_for_empty;
  //       ADEBUG << "sixth_for_empty: " << FLAGS_ctrl_dec_scale_sixth_for_empty;
  //     } else if (brake_acceleration_cmd > -2.000000 &&
  //               brake_acceleration_cmd < -1.400000) {
  //       brake_acceleration_cmd =
  //           brake_acceleration_cmd * FLAGS_ctrl_dec_scale_seventh_for_empty;
  //       ADEBUG << "seventh_for_empty: " << FLAGS_ctrl_dec_scale_seventh_for_empty;
  //     } else if (brake_acceleration_cmd > -2.500000 &&
  //               brake_acceleration_cmd < -2.000000) {
  //       brake_acceleration_cmd =
  //           brake_acceleration_cmd * FLAGS_ctrl_dec_scale_eighth_for_empty;
  //       ADEBUG << "eighth_for_empty: " << FLAGS_ctrl_dec_scale_eighth_for_empty;
  //     } else if (brake_acceleration_cmd > -3.000000 &&
  //               brake_acceleration_cmd < -2.500000) {
  //       brake_acceleration_cmd =
  //           brake_acceleration_cmd * FLAGS_ctrl_dec_scale_ninth_for_empty;
  //       ADEBUG << "ninth_for_empty: " << FLAGS_ctrl_dec_scale_ninth_for_empty;
  //     } else if (brake_acceleration_cmd > -4.000000 &&
  //               brake_acceleration_cmd < -3.000000) {
  //       brake_acceleration_cmd =
  //           brake_acceleration_cmd * FLAGS_ctrl_dec_scale_tenth_for_empty;
  //       ADEBUG << "tenth_for_empty: " << FLAGS_ctrl_dec_scale_tenth_for_empty;
  //     } else {
  //       brake_acceleration_cmd =
  //           brake_acceleration_cmd * FLAGS_ctrl_dec_scale_eleventh_for_empty;
  //       ADEBUG << "eleventh_for_empty: "
  //             << FLAGS_ctrl_dec_scale_eleventh_for_empty;
  //     }
  //   }

  //   if (veh_mass > 33000) {
  //     if (brake_acceleration_cmd > -0.200000 &&
  //         brake_acceleration_cmd < 0.000000) {
  //       brake_acceleration_cmd =
  //           brake_acceleration_cmd * FLAGS_ctrl_dec_scale_zeroth_for_full;
  //       ADEBUG << "zeroth_for_full: " << FLAGS_ctrl_dec_scale_zeroth_for_full;
  //     } else if (brake_acceleration_cmd > -0.600000 &&
  //               brake_acceleration_cmd < -0.200000) {
  //       brake_acceleration_cmd =
  //           brake_acceleration_cmd * FLAGS_ctrl_dec_scale_first_for_full;
  //       ADEBUG << "first_for_full: " << FLAGS_ctrl_dec_scale_first_for_full;
  //     } else if (brake_acceleration_cmd > -0.800000 &&
  //               brake_acceleration_cmd < -0.600000) {
  //       brake_acceleration_cmd =
  //           brake_acceleration_cmd * FLAGS_ctrl_dec_scale_second_for_full;
  //       ADEBUG << "second_for_full: " << FLAGS_ctrl_dec_scale_second_for_full;
  //     } else if (brake_acceleration_cmd > -1.000000 &&
  //               brake_acceleration_cmd < -0.800000) {
  //       brake_acceleration_cmd =
  //           brake_acceleration_cmd * FLAGS_ctrl_dec_scale_third_for_full;
  //       ADEBUG << "third_for_full: " << FLAGS_ctrl_dec_scale_third_for_full;
  //     } else if (brake_acceleration_cmd > -1.30000 &&
  //               brake_acceleration_cmd < -1.000000) {
  //       brake_acceleration_cmd =
  //           brake_acceleration_cmd * FLAGS_ctrl_dec_scale_fourth_for_full;
  //       ADEBUG << "fourth_for_full: " << FLAGS_ctrl_dec_scale_fourth_for_full;
  //     } else if (brake_acceleration_cmd > -1.600000 &&
  //               brake_acceleration_cmd < -1.300000) {
  //       brake_acceleration_cmd =
  //           brake_acceleration_cmd * FLAGS_ctrl_dec_scale_fifth_for_full;
  //       ADEBUG << "fifth_for_full: " << FLAGS_ctrl_dec_scale_fifth_for_full;
  //     } else if (brake_acceleration_cmd > -2.000000 &&
  //               brake_acceleration_cmd < -1.600000) {
  //       brake_acceleration_cmd =
  //           brake_acceleration_cmd * FLAGS_ctrl_dec_scale_sixth_for_full;
  //       ADEBUG << "sixth_for_full: " << FLAGS_ctrl_dec_scale_sixth_for_full;
  //     } else if (brake_acceleration_cmd > -2.500000 &&
  //               brake_acceleration_cmd < -2.000000) {
  //       brake_acceleration_cmd =
  //           brake_acceleration_cmd * FLAGS_ctrl_dec_scale_seventh_for_full;
  //       ADEBUG << "seventh_for_full: " << FLAGS_ctrl_dec_scale_seventh_for_full;
  //     } else if (brake_acceleration_cmd > -3.000000 &&
  //               brake_acceleration_cmd < -2.500000) {
  //       brake_acceleration_cmd =
  //           brake_acceleration_cmd * FLAGS_ctrl_dec_scale_eighth_for_full;
  //       ADEBUG << "eighth_for_full: " << FLAGS_ctrl_dec_scale_eighth_for_full;
  //     } else if (brake_acceleration_cmd > -3.500000 &&
  //               brake_acceleration_cmd < -3.000000) {
  //       brake_acceleration_cmd =
  //           brake_acceleration_cmd * FLAGS_ctrl_dec_scale_ninth_for_full;
  //       ADEBUG << "ninth_for_full: " << FLAGS_ctrl_dec_scale_ninth_for_full;
  //     } else {
  //       brake_acceleration_cmd =
  //           brake_acceleration_cmd * FLAGS_ctrl_dec_scale_tenth_for_full;
  //       ADEBUG << "tenth_for_full: " << FLAGS_ctrl_dec_scale_tenth_for_full;
  //     }
  //   }
  // }

  brake_acceleration_cmd = pnc::Clamp(
    brake_acceleration_cmd,
    previous_brake_acceleration_cmd_ -
        config_.brake_acceleration_rate_limit() * 3 * FLAGS_control_period,
    previous_brake_acceleration_cmd_ +
        config_.brake_acceleration_rate_limit() * FLAGS_control_period);

  cmd->set_decelerate(brake_acceleration_cmd);
  cmd->set_wheel_torque(wheel_torque_cmd);

  previous_brake_acceleration_cmd_ = brake_acceleration_cmd;
  previous_wheel_torque_cmd_ = wheel_torque_cmd;

  ADEBUG << "wheel_torque_cmd: " << cmd->wheel_torque()
         << ", brake_acceleration_cmd: " << cmd->decelerate();

  cmd->set_speed(pnc::TruckStateProvider::speed());

  if (FLAGS_enable_simulation_mode) {
    double sim_acc = injector_->acceleration();
    sim_acc = pnc::Clamp(
        sim_acc,
        previous_sim_acc_ - config_.vehicle_jerk_limit() * FLAGS_control_period,
        previous_sim_acc_ +
            config_.vehicle_jerk_limit() * FLAGS_control_period);
    previous_sim_acc_ = sim_acc;
    cmd->set_acceleration(sim_acc);
    ADEBUG << "acceleration for simulation: " << cmd->acceleration();
  } else {
    cmd->set_acceleration(acceleration_cmd);
    ADEBUG << "acceleration for real vehicle test: " << cmd->acceleration();
  }

  // 14. set gear location
  CalculateGearPositionCommand(
      local_view.chassis_info->gear_info().gearbox_actual(), cmd);

  const double task_end_time = pnc::Time::NowInMilliSeconds();
  debug->set_cost_time(task_end_time - task_start_time);
  return true;
}

void WheelTorqueOptimizer::CalculateCommandByPathRemain(
    LongitudinalDebug *const debug, double *const acceleration_cmd) {
  // path remain calculation
  GetPathRemain(debug);

  if (full_stop_) {
    *acceleration_cmd = config_.standstill_acceleration();
    ADEBUG << "stop position reached, acc: "
           << config_.standstill_acceleration();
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
         std::fabs(path_remain_) < config_.max_path_length_when_stopped())) {
      ++enter_full_stop_count_;
    } else {
      enter_full_stop_count_ = 0;
    }
    if (enter_full_stop_count_ > config_.enter_full_stop_threshold() &&
        pnc::TruckStateProvider::speed() <= 1.0 / 3.6) {
      full_stop_ = true;
      enter_full_stop_count_ = 0;
    }
  }
}

void WheelTorqueOptimizer::GetPathRemain(LongitudinalDebug *const debug) {
  const int stop_index = trajectory_message_->trajectory_point_size() - 1;

  if (std::fabs(trajectory_message_->trajectory_point(stop_index).v()) < 0.1) {
    ADEBUG << "the point as parking point.";
  } else {
    ADEBUG << "the point by speed condition.";
  }

  double s_matched = injector_->s_matched();
  debug->set_path_remain(
      trajectory_message_->trajectory_point(stop_index).path_point().s() -
      s_matched);
  path_remain_ =
      trajectory_message_->trajectory_point(stop_index).path_point().s() -
      s_matched;
  ADEBUG << "stop_index: " << stop_index << " stop_location_s: "
         << trajectory_message_->trajectory_point(stop_index).path_point().s()
         << " s_matched: " << s_matched;
}

double WheelTorqueOptimizer::InverseLongitudinalModel(
    LongitudinalDebug* const debug, const LocalView& local_view,
    const double& acceleration_cmd) {
  const double vehicle_mass = injector_->vehicle_mass();  // 11446 22360 kg
  debug->set_vehicle_mass(vehicle_mass);

  double force_rolling_resistance =
      vehicle_mass * GRA_ACC * config_.rolling_coefficient();

  double force_air_resistance = 0.5 * config_.aero_coefficient() *
                                config_.frontal_area() * config_.air_density() *
                                pnc::TruckStateProvider::speed() *
                                pnc::TruckStateProvider::speed();
  ADEBUG << "force_rolling_resistance: " << force_rolling_resistance
         << ", force_air_resistance: " << force_air_resistance
         << "vehicle_mass: " << vehicle_mass;

  // slope calculation
  double force_grade_resistance = 0.0;
  if (config_.enable_slope_compensation()) {
    double vehicle_pitch_angle =
        pnc::Clamp(pnc::TruckStateProvider::pitch(), -0.05, 0.05);
    if (config_.enable_pitch_angle_filter()) {
      vehicle_pitch_angle = pitch_angle_filter_.Filter(vehicle_pitch_angle);
    }

    debug->set_vehicle_pitch_angle(vehicle_pitch_angle);
    // down hill, pitch angle is positive; uphill, pitch angle is negative
    force_grade_resistance =
        -0.5 * vehicle_mass * GRA_ACC * std::sin(vehicle_pitch_angle);
    if (std::isnan(force_grade_resistance)) {
      force_grade_resistance = 0.0;
      AERROR << "vehicle_pitch_angle: " << vehicle_pitch_angle
             << "is not a number.";
    }

    debug->set_force_grade_resistance(force_grade_resistance);
    ADEBUG << "vehicle_pitch_angle: " << vehicle_pitch_angle
           << ", force_grade_resistance: " << force_grade_resistance;
  }

  double force_resistance = 0.0;
  if (config_.enable_resistance_force_table()) {
    force_resistance = resistance_force_interpolation_->Interpolate(
        std::make_pair(pnc::TruckStateProvider::speed() * 3.6, vehicle_mass));
  } else {
    force_resistance = force_rolling_resistance + force_air_resistance +
                       force_grade_resistance;
  }

  // kalman filter
  double force_resistance_kalman = 0.0;
  if (!is_observer_initialized_) {
    acceleration_kalman_filter_.Reset(pnc::TruckStateProvider::speed());
    is_observer_initialized_ = true;
  } else {
    VectorXd in_velocity(1);
    VectorXd in_torque_divided_mass_radius(1);
    in_velocity << pnc::TruckStateProvider::speed();
    in_torque_divided_mass_radius
        << local_view.chassis_info->throttle_info().motor_torque_actual() /
               (injector_->vehicle_mass() *
                truck_param_.wheel_rolling_radius());
    double out_F_divided_m =
        acceleration_kalman_filter_.Update(in_velocity,
                                                in_torque_divided_mass_radius);
    force_resistance_kalman = out_F_divided_m * injector_->vehicle_mass();
    double force_resistance_kalman_limit = 1e6;
    force_resistance_kalman =
        pnc::Clamp(force_resistance_kalman, -force_resistance_kalman_limit,
                   force_resistance_kalman_limit);
  }
  ADEBUG << "force_resistance_kalman, force_resistance: "
         << force_resistance_kalman << " N" << ", " << force_resistance << "N";

  // output
  double force_inertial = vehicle_mass * acceleration_cmd;
  ADEBUG << "force_inertial: " << force_inertial;
  double wheel_torque =
      (force_resistance_kalman + force_inertial) * truck_param_.wheel_rolling_radius();


  return wheel_torque;
}

void WheelTorqueOptimizer::CalculateGearPositionCommand(
    const pnc::GearPosition &gear_position, ControlCommand *const cmd) {
  cmd->set_gear(pnc::GearPosition::GEAR_D);
  // ADEBUG << "gear_position: " << cmd->gear();

  if (gear_position != pnc::GearPosition::GEAR_D) {
    //------------------
  }
}

void WheelTorqueOptimizer::Reset() {
  ADEBUG << "previous_acceleration_cmd_: " << previous_acceleration_cmd_;
  previous_acceleration_cmd_ = 0.0;
  previous_brake_acceleration_cmd_ = 0.0;
  full_stop_ = false;
  InitKalmanFilter();
  acceleration_filter_.Reset();
  if (config_.enable_acceleration_mean_filter()) {
      acceleration_mean_filter_.Clear();
      ADEBUG << "clear acceleration_mean_filter_";
  }
}

}  // namespace control

}  // namespace deepway
