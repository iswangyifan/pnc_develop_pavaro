/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/steering_offset_estimator.h"

#include <algorithm>
#include <numeric>

#include "common/control_gflags.h"
#include "common/math/math_utils.h"
#include "common/time/time.h"

namespace deepway {
namespace control {

SteeringOffsetEstimator::SteeringOffsetEstimator(const int average_num,
                                                 const double vel_thres,
                                                 const double steer_thres,
                                                 const double offset_limit)
    : average_num_(average_num),
      update_vel_threshold_(vel_thres),
      update_steer_threshold_(steer_thres),
      offset_limit_(offset_limit),
      steering_offset_storage_(average_num, 0.0) {}

bool SteeringOffsetEstimator::Init() {
  ay_filter_ = pnc::SecondOrderLowPassFilter(FLAGS_control_period, 6.0);
  yaw_rate_filter_ = pnc::SecondOrderLowPassFilter(FLAGS_control_period, 5.0);
  yaw_rate_filter1_ = pnc::SecondOrderLowPassFilter(FLAGS_control_period, 5.0);
  // yaw_rate model
  pnc::Interpolation1DLinear::DataType roll_gain_table{
      {0, 0.2}, {1, 0.2}, {2, 0.3}, {3, 0.35}, {4, 0.4}};
  roll_gain_interpolation_.reset(new pnc::Interpolation1DLinear);
  roll_gain_interpolation_->Init(roll_gain_table);

  pnc::Interpolation1DLinear::DataType roll_gain_v_table{
      {0, 0.0},   // 0kph
      {20, 0.2},  // 20kph
      {40, 0.6},  // 40kph
      {60, 1.0}   // 60kph
  };
  roll_gain_v_interpolation_.reset(new pnc::Interpolation1DLinear);
  roll_gain_v_interpolation_->Init(roll_gain_v_table);

  double cut_freq = 6.0;
  double damp_ratio = 0.707;
  pnc::ContinuousTimeSystem yaw_rate_dynamics;
  pnc::StateSpace yaw_rate_state_space;
  int n = 3;
  yaw_rate_state_space.A = Eigen::MatrixXd::Zero(n, n);
  yaw_rate_state_space.B = Eigen::MatrixXd::Zero(n, 1);
  yaw_rate_state_space.C = Eigen::MatrixXd::Identity(n, n);
  yaw_rate_state_space.D = Eigen::MatrixXd::Zero(n, 1);
  yaw_rate_state_space.A.block(0, 1, 2, 2).setIdentity();
  yaw_rate_state_space.A.row(2) << 0.0, -cut_freq * cut_freq,
      -2.0 * damp_ratio * cut_freq;
  yaw_rate_state_space.B(n - 1) = cut_freq * cut_freq;
  yaw_rate_dynamics.init_model(yaw_rate_state_space);
  yaw_rate_dynamics_ =
      std::make_shared<pnc::ContinuousTimeSystem>(yaw_rate_dynamics);

  return true;
}

// add more detailed algorithm for estimate steering offset
double SteeringOffsetEstimator::UpdateSteeringOffsetTwo(
    const LocalView& local_view, ControlCommand* const cmd) {
  run_count_++;
  if (run_count_ >= 100) {
    run_count_ = 100;
  }
  local_view_ = local_view;
  control_command_ = cmd;

  double timestamp_now = pnc::Time::NowInMilliSeconds();
  time_diff_s_ =
      std::max(std::min((timestamp_now - timestamp_last_) / (1e3), 1.0), 0.001);

  timestamp_last_ = timestamp_now;

  bool status = false;
  if (run_count_ >= 100) {
    status = EstimateYawRateModel();
  }

  if (status == true) {
    ADEBUG << "method two steering offset: "
           << (wheel_angle_offset_short_ + wheel_angle_offset_long_) *
                  steer_ratio_ * 57.3;
    // return (wheel_angle_offset_short_ + wheel_angle_offset_long_);
    return (wheel_angle_offset_long_);
  } else {
    return 0.0;
  }
}

bool SteeringOffsetEstimator::EstimateYawRateModel() {
  // 分为三步：
  // step1: 通过yawrate=0附近时，统计滑动窗口平均的方向盘转角偏移作为无模型的基准
  // input：chassis_steer_angle, output: steer_offset_base
  // step2: 通过yawrate的模型，计算长时间计算的基础偏差2
  // input: chassis_steer_angle-steer_offset_base, output:wheel_angle_offset_long_
  // step3: 通过yawrate的模型，计算段时间计算的偏差3
  double v_ego = pnc::TruckStateProvider::speed();
  double v_ego_kph = v_ego * 3.6;
  double steer_angle_deg =
      local_view_.chassis_info->steer_info().steer_angle_actual() / 24.85;
  // 对steer_angle_deg进行二阶延迟才能对应的上真实的横摆角速度
  double steer_angle_deg_delay = steer_angle_deg;
  static bool flag_init_yaw_rate_dynamics = false;
  if (flag_init_yaw_rate_dynamics == false) {
    Eigen::VectorXd init_states(3);
    init_states << 0.0, steer_angle_deg, 0.0;
    yaw_rate_dynamics_->init_states(init_states);
    flag_init_yaw_rate_dynamics = true;
  } else {
    Eigen::VectorXd command_sim =
        (Eigen::VectorXd(1) << steer_angle_deg).finished();
    yaw_rate_dynamics_->do_step(command_sim, time_diff_s_);
    auto& states = yaw_rate_dynamics_->get_states();
    steer_angle_deg_delay = states(1);
  }

  double roll_angle_deg = pnc::TruckStateProvider::roll() * 180 / M_PI;
  double roll_angle_add_offset = roll_angle_deg - 0.0;
  double gain_roll_base =
      roll_gain_interpolation_->Interpolate(std::fabs(roll_angle_add_offset));
  double gain_roll_v =
      roll_gain_v_interpolation_->Interpolate(std::fabs(v_ego_kph));
  double gain_roll = gain_roll_base * gain_roll_v;

  double yaw_rate_raw = local_view_.localization->angular_velocity().z();
  double yaw_rate = yaw_rate_filter_.Filter(yaw_rate_raw);
  yaw_rate_debug_ = yaw_rate;
  if (v_ego > 0.0001) {
    yaw_rate_sim_dynamic_debug_ =
        v_ego * steer_angle_deg_delay / (wheel_base_ + k_v_ * v_ego * v_ego);
    yaw_rate_sim_kinetic_debug_ = v_ego * steer_angle_deg_delay / wheel_base_;
  }
  uint16_t data_size_short = 50;  // 50*5*0.02=5s
  uint16_t data_size_long = 250;  // 250*10*0.02=50s

  double ay = 0.0;  // this value not exist
  // double ay = ay_filter_.Filter(local_view_->chassis.acc_vehicle_y);

  if (v_ego_kph > 10.0 && std::fabs(roll_angle_add_offset) < 3.0 &&
      std::fabs(ay) < 0.15) {
    static uint16_t run_index_long = 0;
    run_index_long++;
    static double wheel_angle_offset_temp_sum_long = 0.0;
    double wheel_angle_offset_rad = 0.0;
    if (use_dynamics_model_ == true) {
      wheel_angle_offset_rad =
          yaw_rate * (wheel_base_ + k_v_ * v_ego * v_ego) / v_ego -
          steer_angle_deg_delay;
    } else {
      wheel_angle_offset_rad =
          yaw_rate * wheel_base_ / v_ego - steer_angle_deg_delay;
    }
    wheel_angle_offset_temp_sum_long += wheel_angle_offset_rad;
    if (run_index_long >= 10) {
      wheel_angle_offset_rad =
          wheel_angle_offset_temp_sum_long / run_index_long;
      wheel_angle_offset_temp_sum_long = 0.0;
      run_index_long = 0;
      sum_wheel_angle_offset_long_ += wheel_angle_offset_rad;
      deque_wheel_angle_offset_long_.push_back(wheel_angle_offset_rad);
      while (deque_wheel_angle_offset_long_.size() > data_size_long) {
        double removed_data = deque_wheel_angle_offset_long_.front();
        deque_wheel_angle_offset_long_.pop_front();
        sum_wheel_angle_offset_long_ -= removed_data;
      }
    }
    if (deque_wheel_angle_offset_long_.size() > 10) {
      wheel_angle_offset_long_ =
          sum_wheel_angle_offset_long_ /
          (static_cast<double>(deque_wheel_angle_offset_long_.size()));
    }
  }

  // short time estimator
  double steer_angle_deg_rectify =
      steer_angle_deg_delay + wheel_angle_offset_long_;
  if (v_ego_kph > 10.0 && std::fabs(roll_angle_add_offset) < 3.0 &&
      std::fabs(steer_angle_deg_rectify) < 15.0 / 57.3 / 24.85) {
    static uint16_t run_index_short = 0;
    run_index_short++;
    static double wheel_angle_offset_temp_sum_short = 0.0;
    double wheel_angle_offset_rad = 0.0;
    if (use_dynamics_model_ == true) {
      wheel_angle_offset_rad =
          (yaw_rate - gain_roll * 9.8 * roll_angle_add_offset / 57.3 / v_ego) *
              (wheel_base_ + k_v_ * v_ego * v_ego) / v_ego -
          steer_angle_deg_rectify;
    } else {
      wheel_angle_offset_rad =
          yaw_rate * wheel_base_ / v_ego - steer_angle_deg_rectify;
    }
    wheel_angle_offset_temp_sum_short += wheel_angle_offset_rad;
    if (run_index_short >= 5) {
      wheel_angle_offset_rad =
          wheel_angle_offset_temp_sum_short / run_index_short;
      wheel_angle_offset_temp_sum_short = 0.0;
      run_index_short = 0;
      sum_wheel_angle_offset_short_ += wheel_angle_offset_rad;
      deque_wheel_angle_offset_short_.push_back(wheel_angle_offset_rad);
      while (deque_wheel_angle_offset_short_.size() > data_size_short) {
        double removed_data = deque_wheel_angle_offset_short_.front();
        deque_wheel_angle_offset_short_.pop_front();
        sum_wheel_angle_offset_short_ -= removed_data;
      }
    }
    if (static_cast<double>(deque_wheel_angle_offset_short_.size()) >
        data_size_short * 0.5) {
      wheel_angle_offset_short_ =
          sum_wheel_angle_offset_short_ /
          (static_cast<int>(deque_wheel_angle_offset_short_.size()));
    }
  }
  return true;
}

void SteeringOffsetEstimator::UpdateSteeringOffset(
    const std::shared_ptr<pnc::Localization> localization,
    const double steering) {
  const bool update_offset =
      (std::fabs(pnc::TruckStateProvider::speed()) > update_vel_threshold_ &&
       std::fabs(steering) < update_steer_threshold_);

  if (!update_offset) return;
  // blow value must correct enough, how to calculate estimated_steer_angle is
  // important. input signal add filter ?
  double yaw_rate_raw = localization->angular_velocity().z();
  double yaw_rate = yaw_rate_filter1_.Filter(yaw_rate_raw);
  ADEBUG << "filtered yaw rate: " << yaw_rate;
  
  const auto estimated_steer_angle =
  std::atan2(yaw_rate * wheel_base_, pnc::TruckStateProvider::speed());
  ADEBUG << "estimated_steer_angle by yaw rate: " << estimated_steer_angle;

  // calculate estimated_steer_angle by wheel speed
  const double wheel_distance = 2.090;
  double front_wheel_speed = 0.0;
  double rear_wheel_speed = 0.0;
  
  const auto estimated_steer_angle_11 =
  std::atan2((rear_wheel_speed - front_wheel_speed) * wheel_base_,
  rear_wheel_speed * wheel_distance);
  ADEBUG << "estimated_steer_angle by wheel speed: "
  << estimated_steer_angle_11;
  
  const auto steer_offset = steering - estimated_steer_angle;
  
  // if (std::fabs((estimated_steer_angle - steering_offset_) /
  //               std::max(0.0001, steering_offset_)) > 0.5) {
    //   AWARN << "estimated_steer_angle exceed average value. ";
    //   return;
    // }
  double v_ego = pnc::TruckStateProvider::speed();
  double v_ego_kph = v_ego * 3.6;
  double roll_angle_deg = pnc::TruckStateProvider::roll() * 180 / M_PI;
  if (v_ego_kph > 20.0 && std::fabs(roll_angle_deg) < 3.0 &&
  std::fabs(yaw_rate) < 0.005) {
    steering_offset_storage_.push_back(steer_offset);
    if (steering_offset_storage_.size() > average_num_) {
      steering_offset_storage_.pop_front();
    }
  }
    
  ADEBUG << "steering_offset_storage_.size(): "
  << steering_offset_storage_.size();
  
  // add more detailed algorithm
  
  steering_offset_ = std::accumulate(std::begin(steering_offset_storage_),
  std::end(steering_offset_storage_), 0.0) / average_num_;
}
  
double SteeringOffsetEstimator::SteeringOffset() const {
  return pnc::Clamp(steering_offset_, -offset_limit_, offset_limit_);
}

}  // namespace control
}  // namespace deepway
