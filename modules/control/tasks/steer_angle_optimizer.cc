/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/steer_angle_optimizer.h"

#include <algorithm>

#include "common/control_gflags.h"

namespace deepway {
namespace control {

SteerAngleOptimizer::SteerAngleOptimizer(
    const pnc::TaskConfig& config,
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(config, injector) {}

SteerAngleOptimizer::~SteerAngleOptimizer() {}

bool SteerAngleOptimizer::Init(const pnc::TaskConfig& config) {
  config_ = config.steer_angle_optimizer_config();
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

  // zjc@20260721: Optimize steering limit by speed
  wheel_base_ = truck_param_.tractor_config().wheel_base();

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
    // buffer length 1000, speed 50 kph,steering wheel angle 28 deg,steering
    // wheel angle 14 deg
    steering_offset_estimator_ = std::make_shared<SteeringOffsetEstimator>(
        config_.steering_offset_buffer_length(),
        config_.steering_offset_speed_threshold(),
        config_.steering_offset_steer_threshold(),
        config_.steering_offset_max_limit());

    if (!steering_offset_estimator_->Init()) {
      AERROR << "steering_offset_estimator init failed! ";
      return false;
    }
  }

  return true;
}

bool SteerAngleOptimizer::LoadSteerLimitTable() {
  const auto& steer_scheduler = config_.steer_gain_scheduler();
  pnc::Interpolation1DLinear::DataType xy;
  for (const auto& scheduler : steer_scheduler.scheduler()) {
    xy.push_back(std::make_pair(
        scheduler.speed() / 3.6,
        scheduler.ratio() / steer_ratio_ / 180.0 * M_PI));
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
    xy1.push_back(std::make_pair(
        scheduler.speed() / 3.6,
        scheduler.ratio() / steer_ratio_ / 180.0 * M_PI));
  }
  steer_rate_limit_table_.reset(new pnc::Interpolation1DLinear);
  if (!steer_rate_limit_table_->Init(xy1)) {
    AERROR << "steer_angle_rate_limit_table_ Fail to load gain "
              "scheduler.";
    return false;
  }

  return true;
}

double SteerAngleOptimizer::ApplyStopVariableFilter(
    const double target_steer_angle, const double initial_steer_angle,
    const bool stop_flg, const bool use_stop_min_alpha) {
  const double transition_time_s =
      std::max(config_.stop_filter_transition_time_s(), FLAGS_control_period);
  const double stop_min_alpha =
      use_stop_min_alpha
          ? std::max(config_.stop_filter_min_alpha(),
                     config_.stop_filter_stop_min_alpha())
          : config_.stop_filter_min_alpha();
  const double stop_alpha_step =
      (config_.stop_filter_max_alpha() - stop_min_alpha) *
      FLAGS_control_period / transition_time_s;
  const double release_alpha_step =
      (config_.stop_filter_max_alpha() - config_.stop_filter_min_alpha()) *
      FLAGS_control_period / transition_time_s;

  if (!stop_filter_initialized_) {
    stop_filter_alpha_ = config_.stop_filter_min_alpha();
    stop_filter_steering_angle_ = initial_steer_angle;
    stop_filter_initialized_ = true;
  }

  if (stop_flg) {
    stop_filter_alpha_ = std::max(stop_min_alpha, stop_filter_alpha_);
    stop_filter_alpha_ =
        std::min(config_.stop_filter_max_alpha(),
                 stop_filter_alpha_ + stop_alpha_step);
  } else {
    stop_filter_alpha_ =
        std::max(config_.stop_filter_min_alpha(),
                 stop_filter_alpha_ - release_alpha_step);
  }

  stop_filter_steering_angle_ =
      stop_filter_alpha_ * stop_filter_steering_angle_ +
      (1.0 - stop_filter_alpha_) * target_steer_angle;
  return stop_filter_steering_angle_;
}

bool SteerAngleOptimizer::Execute(const LocalView& local_view,
                                  ControlCommand* const cmd) {
  const double task_start_time = pnc::Time::NowInMilliSeconds();

  // zjc@20260721: Add debug info 
  // visualization_debug
  auto* vis_debug = cmd->mutable_visualization_debug();
  nv_ptr_ = vis_debug->mutable_name_value1();
  if(nv_ptr_ == nullptr) {
    AERROR << "nv_ptr_ is nullptr!";
  }

  const double kRadToDeg = 180.0 / M_PI;
  const double kRadToSteerDeg = kRadToDeg * steer_ratio_;
  auto debug = cmd->mutable_debug()->mutable_lateral_debug();

  // 4项之和滤波后
  double steer_angle = injector_->steering();
  ADEBUG << "raw steer_angle: " << steer_angle * kRadToSteerDeg << " deg";

  double real_steering_angle = local_view.chassis_info->steer_info().steer_angle_actual();
  const double real_steer_angel_limit = real_steering_angle / steer_ratio_;  // wheel angle, rad
  debug->set_real_steer_wheel_angle(real_steer_angel_limit);

  // 当前控制器计算出的方向盘角度期望值与实际的差值（方向盘deg）
  const double steering_desired_diff_raw = (steer_angle - real_steer_angel_limit) * kRadToSteerDeg;
  if(nv_ptr_ != nullptr) {
    (*nv_ptr_)["steering_desired_diff_raw"] = steering_desired_diff_raw;
  }
  ADEBUG << "steering_desired_diff_raw" << steering_desired_diff_raw;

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
  if (config_.enable_leadlag_controller()) { // false
    steer_angle =
        leadlag_controller_.Control(steer_angle, FLAGS_control_period);
    ADEBUG << "steer_angle after leadlag: " << steer_angle;
  }

  // 2. limit steer angle by current vehicle speed
  // zjc@20260721: Optimize steering limit by speed
  // 配置文件中的 steer_gain_scheduler 是kph对应方向盘角度deg，在 steer_angle_limit_table_ 赋值时已转换为mps对应前轮弧度rad
  double steer_limited_by_speed =
      steer_angle_limit_table_->Interpolate(pnc::TruckStateProvider::speed());  // steer_gain_scheduler
  if(nv_ptr_ != nullptr) {
    (*nv_ptr_)["steer_bound_by_speed_raw"] = steer_limited_by_speed * kRadToSteerDeg;
  }
  ADEBUG << "steer_bound_by_speed_raw: " << steer_limited_by_speed * kRadToSteerDeg;
  
  const double steer_feedforward = wheel_base_ * std::fabs(
    cmd->debug().mpc_sl_debug().matched_position_point().path_point().kappa());
  if (steer_feedforward > 1.5 * steer_limited_by_speed) {
    steer_limited_by_speed *= 1.1;
  }
  
  steer_angle = pnc::Clamp(steer_angle, -1 * steer_limited_by_speed,
                           steer_limited_by_speed);
  ADEBUG << "steer_angle after limit by vehicle speed: " << steer_angle * kRadToSteerDeg;
  ADEBUG << "steer_bound_by_speed: " << steer_limited_by_speed * kRadToSteerDeg;
  if(nv_ptr_ != nullptr) {
    (*nv_ptr_)["steer_bound_by_speed"] = steer_limited_by_speed * kRadToSteerDeg;
    (*nv_ptr_)["steer_cmd_limited_by_speed"] = steer_angle * kRadToSteerDeg;
  }

  // 3. digital filter
  if (config_.enable_steer_angle_filter()) { // false
    steer_angle = steer_angle_filter_.Filter(steer_angle);
    ADEBUG << "steer_angle after filter: " << steer_angle;
  }

  // 4. if vehicle standstill, steering wheel not permited to turn
  // 判断第一次进入控制
  const auto hnp_status = local_view.hnp_status->status();
  const bool hnp_control_active =
      hnp_status == pnc::HNPStatus::HNP_CONTROL;
  const bool hnp_control_inactive =
      hnp_status == pnc::HNPStatus::HNP_OFF ||
      hnp_status == pnc::HNPStatus::HNP_REJECT ||
      hnp_status == pnc::HNPStatus::HNP_READY ||
      hnp_status == pnc::HNPStatus::HNP_FAILURE;
  if (hnp_control_inactive) {
    pre_steering_angle_ = real_steer_angel_limit;
    first_frame_ = true;
  } else if (hnp_control_active && first_frame_) {
    pre_steering_angle_ = real_steer_angel_limit;
    first_frame_ = false;
  }

  double trajectory_length = local_view.trajectory->total_path_length();
  if (trajectory_length <= 0.0 &&
      local_view.trajectory->trajectory_point_size() >= 2) {
    trajectory_length =
        local_view.trajectory->trajectory_point(
            local_view.trajectory->trajectory_point_size() - 1)
            .path_point()
            .s() -
        local_view.trajectory->trajectory_point(0).path_point().s();
  }
  const bool short_trajectory_flg =
      config_.short_trajectory_stop_threshold() > 0.0 &&
      trajectory_length < config_.short_trajectory_stop_threshold();

  bool stop_flg = (std::fabs(pnc::TruckStateProvider::speed()) <
          config_.steer_angle_not_move_threshold() &&
      (local_view.chassis_info->gear_info().gearbox_actual() ==
           pnc::GearPosition::GEAR_D ||
       local_view.chassis_info->gear_info().gearbox_actual() ==
           pnc::GearPosition::GEAR_R || 
       local_view.chassis_info->gear_info().gearbox_actual() ==
           pnc::GearPosition::GEAR_N)) ||
      short_trajectory_flg;
  const bool use_stop_min_alpha =
      stop_flg &&
      std::fabs(pnc::TruckStateProvider::speed()) * 3.6 <=
          config_.stop_filter_max_speed_kph();
  const double initial_steer_angle =
      !first_frame_ ? pre_steering_angle_ : real_steer_angel_limit;

  // zjc@20260818: After re-planning, the steering is no longer locked even stopping
  // zjc@20260821: After re-planning, release the low_speed steering lock when a large angle step is required
  const int RELEASE_STEERING_FRAMES = 100;
  const double KSteeringAngleError = 10.0;
  const bool is_replan = local_view.trajectory->is_replan();
  // const bool lane_break_replan = 
  //   (local_view.trajectory->replan_reason() == "lane_break");

  // 经过车速限制和滤波后的方向盘角度与实际方向盘角度的差值（方向盘deg）
  const double steering_desired_diff = (steer_angle - real_steer_angel_limit) * kRadToSteerDeg;

  if (is_replan && hnp_control_active && 
      std::fabs(pnc::TruckStateProvider::speed()) < 1.0) {
    release_steering_cnt_ = RELEASE_STEERING_FRAMES;
  }

  if (release_steering_cnt_ > 0) {
    release_steering_cnt_--;
    if (std::abs(steering_desired_diff) > KSteeringAngleError * 3.0) {
      is_need_to_release_steering_ = true;
    }
  }

  if (is_need_to_release_steering_) {
    if ( (std::abs(pnc::TruckStateProvider::speed()) * 3.6 >
          config_.stop_filter_max_speed_kph() &&
          pnc::TruckStateProvider::acceleration() > 0.05) ||
        std::abs(pnc::TruckStateProvider::speed()) > 1.0 ||
        std::abs(real_steering_angle_error_) < KSteeringAngleError) {
      is_need_to_release_steering_ = false;
      release_steering_cnt_ = 0;
    }
  } else {
    if (config_.enable_stop_variable_filter()) { // true
      const double stop_filter_target_angle =
          stop_flg ? initial_steer_angle : steer_angle;
      steer_angle = ApplyStopVariableFilter(
          stop_filter_target_angle, initial_steer_angle, stop_flg,
          use_stop_min_alpha);
    } else if (stop_flg) {
      steer_angle = initial_steer_angle;
    }
    if (stop_flg) {
      ADEBUG << "stop_flg triggered, vehicle_speed: "
            << pnc::TruckStateProvider::speed()
            << ", trajectory_length: " << trajectory_length;
      ADEBUG << "steer_angle in standstill: " << steer_angle;
    }
  }
  
  ADEBUG << "trajectory_length: " << trajectory_length;
  ADEBUG << "is_replan: " << is_replan;
  ADEBUG << "hnp_status: " << hnp_status;
  ADEBUG << "stop_flg: " << stop_flg;
  ADEBUG << "use_stop_min_alpha: " << use_stop_min_alpha;
  ADEBUG << "is_need_to_release_steering: " << is_need_to_release_steering_;
  ADEBUG << "real_steering_angle_error: " << real_steering_angle_error_;
  ADEBUG << "release_steering_cnt: " << release_steering_cnt_;
  ADEBUG << "steering_desired_diff: " << steering_desired_diff;
  ADEBUG << "vehicle_acceleration: " << pnc::TruckStateProvider::acceleration();
  ADEBUG << "steer_angle_limited_by_stop: " << steer_angle * kRadToSteerDeg;
  if(nv_ptr_ != nullptr) {
    (*nv_ptr_)["steer_angle_limited_by_stop"] = steer_angle * kRadToSteerDeg;
    (*nv_ptr_)["trajectory_length"] = trajectory_length;
    (*nv_ptr_)["is_replan"] = is_replan;
    (*nv_ptr_)["hnp_status"] = hnp_status;
    (*nv_ptr_)["stop_flg"] = stop_flg;
    (*nv_ptr_)["use_stop_min_alpha"] = use_stop_min_alpha;
    (*nv_ptr_)["is_need_to_release_steering"] = is_need_to_release_steering_;
    (*nv_ptr_)["real_steering_angle_error"] = real_steering_angle_error_;
    (*nv_ptr_)["release_steering_cnt"] = release_steering_cnt_;
    (*nv_ptr_)["steering_desired_diff"] = steering_desired_diff;
    (*nv_ptr_)["vehicle_acceleration"] = pnc::TruckStateProvider::acceleration();
  }
  // 4.5 steering offset compensation
  if (enable_steering_offset_ && pnc::TruckStateProvider::speed() >= 0.5) {
    // wheel speed info
    // 几何阿克曼模型计算的偏差
    steering_offset_estimator_->UpdateSteeringOffset(
        local_view.localization,
        local_view.chassis_info->steer_info().steer_angle_actual() /
            steer_ratio_);

    ADEBUG << "steering offset of steering wheel: "
           << steering_offset_estimator_->SteeringOffset() * kRadToSteerDeg
           << " deg.";
    if(nv_ptr_ != nullptr) {
      (*nv_ptr_)["steering_offset_used"] = 
        steering_offset_estimator_->SteeringOffset() * kRadToSteerDeg;
    }
    // method two
    double steer_zero_deg =
        steering_offset_estimator_->UpdateSteeringOffsetTwo(local_view, cmd);
    debug->set_steering_offset_two(steer_zero_deg * kRadToSteerDeg);
    if(nv_ptr_ != nullptr) {
      (*nv_ptr_)["steering_offset_another"] = steer_zero_deg * kRadToSteerDeg;
    }
    // TODO： steer_zero_deg 是轮胎零偏弧度吧？？此处判断错误
    if (std::fabs(steer_zero_deg) > (10.0 * kRadToSteerDeg)) {
      if (!is_eps_alarm_start_) {
        is_eps_alarm_start_ = true;
        eps_alarm_start_time_ = pnc::Time::NowInMilliSeconds();
      }
    } else {
      is_eps_alarm_start_ = false;
      eps_alarm_start_time_ = pnc::Time::NowInMilliSeconds();
    }

    bool time_check = false;
    bool curvature_check = false;
    bool speed_check = false;
    bool lateral_acc_check = false;

    // check duration larger than 300ms or not
    if (is_eps_alarm_start_) {
      if ((pnc::Time::NowInMilliSeconds() - eps_alarm_start_time_) >= 300.0) {
        AWARN << "eps zero deviation too large, longer than 300ms.";
        time_check = true;
      }
      if (std::fabs(cmd->debug()
                        .mpc_sl_debug()
                        .matched_position_point()
                        .path_point()
                        .kappa()) <= 1.5e-4) {
        AWARN << "eps zero deviation too large, kappa larger than 1.5e-4.";
        curvature_check = true;
      }

      if (pnc::TruckStateProvider::speed() >= 2.8) {
        AWARN << "eps zero deviation too large, speed larger than 10kph";
        speed_check = true;
      }
      // // 5.侧向加速度小于0.15m/s2
      // const double kLateralAccCheckValue = 0.15;
      // if (std::fabs(local_view_.chassis.acc_vehicle_y) <=
      //     kLateralAccCheckValue) {
      //   lateral_acc_check = true;
      // }

      if (time_check && curvature_check && speed_check && lateral_acc_check) {
        AERROR << "EPS zero deviation is too large !";
      }
    }

    // steer_angle += steering_offset_estimator_->SteeringOffset();

    debug->set_steering_offset(steering_offset_estimator_->SteeringOffset() *
                               kRadToSteerDeg);  // steering offset
    debug->set_steer_angle_after_offset(
        steer_angle + steering_offset_estimator_->SteeringOffset());  //
    if(!stop_flg){
      steer_angle += steering_offset_estimator_->SteeringOffset();
    }
  }
  ADEBUG << "steering_offset: " << steering_offset_estimator_->SteeringOffset() * kRadToSteerDeg;
  ADEBUG << "steer_angle_after_offset: " << steer_angle * kRadToSteerDeg;
  if(nv_ptr_ != nullptr) {
    (*nv_ptr_)["steer_angle_after_offset"] = steer_angle * kRadToSteerDeg;
  }
  // 5.  steering wheel rate limit
  // 配置文件中的 steer_rate_gain_scheduler 是kph对应方向盘deg/s，在 steer_rate_limit_table_ 赋值时已转换为mps对应前轮rad/s
  double steer_rate_limited_by_speed =
      steer_rate_limit_table_->Interpolate(pnc::TruckStateProvider::speed());   // steer_rate_gain_scheduler

  AINFO << "steer_rate_limited_by_speed_raw: " << steer_rate_limited_by_speed * kRadToSteerDeg;
  if(nv_ptr_ != nullptr) {
    (*nv_ptr_)["steer_rate_limited_by_speed_raw"] = steer_rate_limited_by_speed * kRadToSteerDeg;
  }

  // zjc@20261105 Steering rate limit during emergency braking
  bool is_emergency_braking = false;
  bool is_steer_rate_limit_by_braking = false;
  // double veh_decelerate = pnc::TruckStateProvider::acceleration(); // 定位
  double veh_decelerate = local_view.chassis_info->vehicle_speed_info().acceleration();
  double cmd_decelerate = cmd->decelerate();
  bool is_safety_control_aeb = false;
  double aeb_decelerate = 0.0;
  if (local_view.safety_guardian.get() != nullptr && local_view.safety_guardian->has_control()) {
    is_safety_control_aeb = local_view.safety_guardian->control().emergency_brake_required();
    if (is_safety_control_aeb && local_view.safety_guardian->control().decelerate_isvalid()) {
      aeb_decelerate = local_view.safety_guardian->control().decelerate();
    }
  }

  if (cmd_decelerate < -5.0) {
    cmd_emergency_braking_cnt_ += 5;
  } else if (cmd_decelerate < -4.0) {
    cmd_emergency_braking_cnt_ += 3;
  } else if (cmd_decelerate < -3.0) {
    cmd_emergency_braking_cnt_ += 1;
  } else {
    cmd_emergency_braking_cnt_ --;
  }
  cmd_emergency_braking_cnt_ = pnc::Clamp(cmd_emergency_braking_cnt_, 0, 50);
  if (aeb_decelerate < -5.0) {
    aeb_emergency_braking_cnt_ += 5;
  } else if (aeb_decelerate < -4.0) {
    aeb_emergency_braking_cnt_ += 3;
  } else if (aeb_decelerate < -3.0) {
    aeb_emergency_braking_cnt_ += 2;
  } else if (aeb_decelerate < -2.0) {
    aeb_emergency_braking_cnt_ += 1;
  } else {
    aeb_emergency_braking_cnt_ --;
  }
  aeb_emergency_braking_cnt_ = pnc::Clamp(aeb_emergency_braking_cnt_, 0, 50);

  if (veh_decelerate < -3.5 ||
      (veh_decelerate < -2.5 &&
        (aeb_emergency_braking_cnt_ > 5 ||    // 制动响应延迟
         cmd_emergency_braking_cnt_ > 5 ))) {
    is_emergency_braking = true;
  }
  if (is_emergency_braking && 
      // 只在直道且请求大转角时限制
      steer_angle * kRadToSteerDeg > 50.0 &&
      std::fabs(cmd->debug().mpc_sl_debug().matched_position_point().path_point().kappa()) < 0.003) {
    is_steer_rate_limit_by_braking = true;
    if (std::fabs(steering_desired_diff) < 10.0) {
      steer_rate_limited_by_speed = 10.0 / kRadToSteerDeg;
    } else if (std::fabs(steering_desired_diff) < 30.0) {
      steer_rate_limited_by_speed = 30.0 / kRadToSteerDeg;
    } else {
      steer_rate_limited_by_speed = 50.0 / kRadToSteerDeg;
    }
  }
  ADEBUG << "veh_decelerate: " << veh_decelerate;
  ADEBUG << "cmd_decelerate: " << cmd_decelerate;
  ADEBUG << "is_safety_control_aeb: " << is_safety_control_aeb;
  ADEBUG << "aeb_decelerate: " << aeb_decelerate;
  ADEBUG << "cmd_emergency_braking_cnt: " << cmd_emergency_braking_cnt_;
  ADEBUG << "aeb_emergency_braking_cnt: " << aeb_emergency_braking_cnt_;
  ADEBUG << "is_emergency_braking: " << is_emergency_braking;
  ADEBUG << "is_steer_rate_limit_by_braking: " << is_steer_rate_limit_by_braking;
  ADEBUG << "steer_rate_limited_by_braking: " << steer_rate_limited_by_speed * kRadToSteerDeg;
  if(nv_ptr_ != nullptr) {
    (*nv_ptr_)["is_emergency_braking"] = is_emergency_braking;
    (*nv_ptr_)["is_steer_rate_limit_by_braking"] = is_steer_rate_limit_by_braking;
    (*nv_ptr_)["cmd_emergency_braking_cnt"] = cmd_emergency_braking_cnt_;
    (*nv_ptr_)["aeb_emergency_braking_cnt"] = aeb_emergency_braking_cnt_;
    (*nv_ptr_)["steer_rate_limited_by_braking"] = steer_rate_limited_by_speed * kRadToSteerDeg;
  }

  if ((std::fabs(steering_desired_diff) > 25.0) &&
      std::fabs(cmd->debug()
                    .mpc_sl_debug()
                    .matched_position_point()
                    .path_point()
                    .kappa()) > 0.02) {
    steer_rate_limited_by_speed *= 2;
  }

  steer_angle = pnc::Clamp(
      steer_angle,
      pre_steering_angle_ - steer_rate_limited_by_speed * FLAGS_control_period,
      pre_steering_angle_ + steer_rate_limited_by_speed * FLAGS_control_period);
  ADEBUG << "steer_angle after rate limit: " << steer_angle * kRadToSteerDeg;
  ADEBUG << "steer_rate_limited_by_speed_used: " << steer_rate_limited_by_speed * kRadToSteerDeg;
  if(nv_ptr_ != nullptr) {
    (*nv_ptr_)["steer_rate_limited_by_speed_used"] = steer_rate_limited_by_speed * kRadToSteerDeg;
    (*nv_ptr_)["steer_angle_rate_limit"] = steer_angle * kRadToSteerDeg;
  }
  // // 5.5 clamp the steer angle based on chassis real steer angle
  // if ((std::fabs(real_steer_angel_limit - injector_->steering()) > 0.017 * 2) &&
  //     std::fabs(cmd->debug()
  //                   .mpc_sl_debug()
  //                   .matched_position_point()
  //                   .path_point()
  //                   .kappa()) > 0.02) {
  //   steer_angle = pnc::Clamp(
  //       steer_angle, real_steer_angel_limit - 3 * config_.real_steer_limit(),
  //       real_steer_angel_limit + 3 * config_.real_steer_limit());
  //   AINFO << "error1 : " << real_steer_angel_limit - injector_->steering();
  // } else {
  //   if (pnc::TruckStateProvider::speed() >= 0.5) {
  //     steer_angle = pnc::Clamp(
  //       steer_angle, real_steer_angel_limit - config_.real_steer_limit() * 1.5,
  //       real_steer_angel_limit + config_.real_steer_limit() * 1.5);
  //     AINFO << "error2 : " << real_steer_angel_limit - injector_->steering();
  //   }
  // }

  // 6. steering wheel physic limit
  steer_angle = pnc::Clamp(steer_angle, -1 * max_steer_degree_,
                           max_steer_degree_);  // rad
  ADEBUG << "steer_angle after physics limit: " << steer_angle * kRadToSteerDeg << " deg.";
  if(nv_ptr_ != nullptr) {
    (*nv_ptr_)["steer_angle_physics_limit"] = steer_angle * kRadToSteerDeg;
  }
  // if (local_view.hnp_status->status() != pnc::HNPStatus::HNP_CONTROL &&
  //     local_view.hnp_status->status() != pnc::HNPStatus::HNP_MRM_1) {
  //   steer_angle = real_steer_angel_limit;
  // }

  // zjc@20261014 Receive safety_guardian signal in Controller to replace safety_control
  // zjc@20260817: Add steering angle step limit when safety control exit
  const int SAFETY_EXIT_LIMIT_FRAMES = 2; // 安全模块退出后连续2帧限幅
  if (local_view.safety_guardian.get() != nullptr && local_view.safety_guardian->has_control()) {
    bool curr_emergency_steering = local_view.safety_guardian->control().emergency_steering_required();

    if (safety_exit_limit_frame_cnt_ > 0) {
        steer_angle = pnc::Clamp(steer_angle,
                                (prev_emergency_steering_angle_ - 95.0) / kRadToSteerDeg,
                                (prev_emergency_steering_angle_ + 95.0) / kRadToSteerDeg);
        safety_exit_limit_frame_cnt_--;
    }

    if (curr_emergency_steering) {
        prev_emergency_steering_angle_ = local_view.safety_guardian->control().steering();
        safety_exit_limit_frame_cnt_ = 0;
    } else if (prev_emergency_steering_required_) {
        safety_exit_limit_frame_cnt_ = SAFETY_EXIT_LIMIT_FRAMES;
    }

    ADEBUG << "safety_exit_limit_frame_cnt: " << safety_exit_limit_frame_cnt_;
    ADEBUG << "prev_emergency_steering_angle: " << prev_emergency_steering_angle_;
    ADEBUG << "prev_emergency_steering_required: " << prev_emergency_steering_required_;
    ADEBUG << "safety_control emergency_steering_required: " << curr_emergency_steering;
    ADEBUG << "safety_control steering: " << local_view.safety_guardian->control().steering();
    ADEBUG << "safety_control steering_rate: " << local_view.safety_guardian->control().steering_rate();
    ADEBUG << "steer_angle_after_safety_exit_limit: " << steer_angle * kRadToSteerDeg;
    if(nv_ptr_ != nullptr) {
      (*nv_ptr_)["steer_angle_after_safety_exit_limit"] = steer_angle * kRadToSteerDeg;
      (*nv_ptr_)["emergency_steering_required"] = 
        local_view.safety_guardian->control().emergency_steering_required();
      (*nv_ptr_)["safety_control_steering"] = local_view.safety_guardian->control().steering();
      (*nv_ptr_)["prev_emergency_steering_angle"] = prev_emergency_steering_angle_;
      (*nv_ptr_)["prev_emergency_steering_required"] = prev_emergency_steering_required_;
      (*nv_ptr_)["safety_exit_limit_frame_cnt"] = safety_exit_limit_frame_cnt_;
    }  

    prev_emergency_steering_required_ = curr_emergency_steering;
  }

  // 7. final steer command
  double steering_angle_command = steer_angle * kRadToSteerDeg;  // deg
  pre_steering_angle_ = steer_angle;

  ADEBUG << "steer_angle command before offset: " << steering_angle_command << " deg.";
  steering_angle_command += config_.angle_filter_cutoff_freq();  // used temporarily for vehicle steer
  // wheel offset, remove later

  real_steering_angle_error_ = steering_angle_command - (real_steer_angel_limit * kRadToSteerDeg);

  cmd->set_steering(steering_angle_command);
  if(nv_ptr_ != nullptr) {
    (*nv_ptr_)["steer_angle_out"] = steering_angle_command;
  }
  // for simulation
  if (FLAGS_enable_control_test) {
    cmd->set_steering(injector_->steering() * kRadToSteerDeg);
  }
  cmd->set_steering_rate(495.0);

  ADEBUG << "steer_angle command: " << cmd->steering() << " deg.";

  const double task_end_time = pnc::Time::NowInMilliSeconds();
  debug->set_cost_time(task_end_time - task_start_time);
  return true;
}

void SteerAngleOptimizer::Reset() {
  first_frame_ = true;
  stop_filter_initialized_ = false;
  stop_filter_alpha_ = 0.0;
  stop_filter_steering_angle_ = 0.0;
}

}  // namespace control

}  // namespace deepway
