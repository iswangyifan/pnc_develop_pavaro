/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

// PID_SteerAng_Control.cc
#include <algorithm>
#include <cmath>
#include "PID_SteerAng_Control.h"
#include "common/logger.h"
#include "common/safety_gflags.h"
#include "common/truck_state/truck_state_provider.h"

namespace deepway {
namespace safety {

void PIDSteerControl::Init(const SafetyConfig& config) {
    config_ = config;
}

void PIDSteerControl::Reset() {
  last_heading_error_rad_ = 0.0f;
  has_last_heading_error_ = false;
  last_filtered_heading_dot_ = 0.0f;
  has_last_filtered_heading_dot_ = false;
  last_steer_angle_deg_ = 0.0f;
  has_last_steer_angle_ = false;
  last_filtered_angle_deg_ = 0.0f;
  has_last_filtered_angle_ = false;
  dot_tf_hold_latched_ = false;
}

float PIDSteerControl::ComputeWithConstraints(const PlanningOutput& plan,
    const HostContext& host, float lat_error_m, float heading_err_rad,
    float ego_heading_rad, bool lat_clamped, float desired_lat_rate_mps,
    float desired_curvature, float task_period_s, float steering_offset_deg,
    float active_timer_s, float transition_time_s) {
  (void)plan;
  (void)ego_heading_rad;
  (void)desired_lat_rate_mps;
  float v = std::max(host.speed_mps, static_cast<float>(config_.kaes_min_vehicle_speed_mps()));

  // 横向位置误差 → 期望航向修正量（左正，右负）
  float PID_kaes_p_y = static_cast<float>(config_.kaes_p_y());
  float PID_kaes_p_h = static_cast<float>(config_.kaes_p_h());
  float vehicle_mass = static_cast<float>(pnc::TruckStateProvider::mass());
  if (FLAGS_aes_enable_mass_config) {
    if (vehicle_mass > 40000.0f) {        // 40t~49t 重载
      PID_kaes_p_y = PID_kaes_p_y * 1.83f;
      PID_kaes_p_h = PID_kaes_p_h * 1.0f;
    } else if (vehicle_mass > 25000.0f) { // 25t~40t 中载
      PID_kaes_p_y = PID_kaes_p_y * 1.745f;
      PID_kaes_p_h = PID_kaes_p_h * 1.0f;
    } else if (vehicle_mass > 15000.0f) { // 15t~25t 轻载
      PID_kaes_p_y = PID_kaes_p_y * 1.66f;
      PID_kaes_p_h = PID_kaes_p_h * 1.0f;
    }
      if (lat_clamped) PID_kaes_p_h = 2.0f;
  }
  AINFO << "eAES MotionControl: KPID: PID_kaes_p_y=" << PID_kaes_p_y
        << " , PID_kaes_p_h=" << PID_kaes_p_h
        << " , vehicle_mass=" << vehicle_mass;
  float heading_correction = PID_kaes_p_y * lat_error_m;
  heading_correction = std::max(-static_cast<float>(config_.kaes_max_desired_heading_rad()),
               std::min(heading_correction, static_cast<float>(config_.kaes_max_desired_heading_rad())));

  // 最终的期望航向 = 路径航向误差 + 横向修正
  float heading_error_orign = PID_kaes_p_h * heading_err_rad;
  
  float total_heading_error = static_cast<float>(config_.kaes_p_psi()) * (heading_error_orign + heading_correction);
  total_heading_error = math_utils_.NormalizeAngle(total_heading_error);
  AINFO << "eAES MotionControl: PID Constrained: heading_correction=" << heading_correction * RAD_TO_DEG_F
        << " , heading_error_orign=" << heading_error_orign * RAD_TO_DEG_F
        << " , total_heading_error=" << total_heading_error * RAD_TO_DEG_F;

  float heading_error_dot_raw = 0.0f;
  if (has_last_heading_error_ && task_period_s > 1e-6f) {
    heading_error_dot_raw =
        (total_heading_error - last_heading_error_rad_) / task_period_s;
  }

  last_heading_error_rad_ = total_heading_error;
  has_last_heading_error_ = true;

  if (!dot_tf_hold_latched_ &&
      transition_time_s > 1e-3f && active_timer_s >= transition_time_s) {
    dot_tf_hold_latched_ = true;
  }
  float dot_tf = static_cast<float>(config_.kaes_dot_tf());
  if (dot_tf_hold_latched_) {
    dot_tf = static_cast<float>(config_.kaes_dot_tf_hold());
  }
  if (dot_tf < 1e-4f) dot_tf = 1e-4f;

  // 不完全微分滤波（一阶低通）
  const float alpha = dot_tf / (dot_tf + task_period_s);
  float heading_error_dot = 0.0f;
  if (!has_last_filtered_heading_dot_) {
      heading_error_dot = heading_error_dot_raw;
      has_last_filtered_heading_dot_ = true;
  } else {
      heading_error_dot = alpha * last_filtered_heading_dot_ + (1.0f - alpha) * heading_error_dot_raw;
  }
  last_filtered_heading_dot_ = heading_error_dot;

  AINFO << "eAES MotionControl: PID Constrained: heading_error_dot_raw=" << heading_error_dot_raw * RAD_TO_DEG_F
        << " , heading_error_dot=" << heading_error_dot * RAD_TO_DEG_F * static_cast<float>(config_.kaes_d_psi())
        << " , dot_tf=" << dot_tf
        << " , dot_tf_hold_latched=" << dot_tf_hold_latched_;

  float desired_yaw_rate = total_heading_error + static_cast<float>(config_.kaes_d_psi()) * heading_error_dot;
  desired_yaw_rate = std::max(-static_cast<float>(config_.kaes_max_desired_yaw_rate_rps()),
               std::min(desired_yaw_rate, static_cast<float>(config_.kaes_max_desired_yaw_rate_rps())));

  float front_wheel_angle_fb = desired_yaw_rate * host.wheelbase_m / v;
  float front_wheel_angle_ff = 0.0f;
  if (config_.kaes_enable_ff()) {
    front_wheel_angle_ff = atan2f(host.wheelbase_m * desired_curvature, 1.0f);
  }
  float front_wheel_angle_total = front_wheel_angle_ff + front_wheel_angle_fb;
  AINFO << "eAES MotionControl: PID Constrained: front_wheel_angle_total=" << front_wheel_angle_total * RAD_TO_DEG_F
        << ", front_wheel_angle_ff=" << front_wheel_angle_ff * RAD_TO_DEG_F
        << ", front_wheel_angle_fb=" << front_wheel_angle_fb * RAD_TO_DEG_F
        << ", desired_yaw_rate=" << desired_yaw_rate
        << ", desired_curvature=" << desired_curvature;


  float raw_steer_angle = 
        front_wheel_angle_total * RAD_TO_DEG_F * static_cast<float>(config_.kaes_steering_ratio());
  float angle_SpeedBased_limited =
      ApplySpeedBasedLimit(raw_steer_angle, host.speed_mps);
  float angle_SteerRate_limited =
      ApplySteerRateLimit(angle_SpeedBased_limited, host, task_period_s,
                          steering_offset_deg);
  float angle_LateralAccel_limited = 
      ApplyLateralAccelLimit(angle_SteerRate_limited, host.speed_mps, host.wheelbase_m);
  last_steer_angle_deg_ = angle_LateralAccel_limited;
  has_last_steer_angle_ = true;
  if (!has_last_filtered_angle_) {
    last_filtered_angle_deg_ = angle_LateralAccel_limited;
    has_last_filtered_angle_ = true;
  } else {
    math_utils_.LowPassFilter(angle_LateralAccel_limited, last_filtered_angle_deg_,
                              static_cast<float>(config_.kaes_output_filter_tau_s()), task_period_s);
  }
  float limited_angle =
      ApplySpeedBasedLimit(last_filtered_angle_deg_, host.speed_mps);
  // 先加零偏，再按速度限一次，避免实发角超出速度转角表
  const float limited_angle_with_offset =
      ApplySpeedBasedLimit(limited_angle + steering_offset_deg, host.speed_mps);
  AINFO << "eAES MotionControl: PID Constrained: raw=" << raw_steer_angle
        << ", SpeedBased_limited=" << angle_SpeedBased_limited
        << ", SteerRate_limited=" << angle_SteerRate_limited
        << ", LateralAccel_limited=" << angle_LateralAccel_limited
        << ", filtered_angle=" << last_filtered_angle_deg_
        << ", limited_angle=" << limited_angle
        << ", steering_offset_deg=" << steering_offset_deg
        << ", limited_angle_with_offset=" << limited_angle_with_offset;

  return limited_angle_with_offset;
}

float PIDSteerControl::ApplySteerRateLimit(float desired_angle,
                                           const HostContext& host,
                                           float dt_s,
                                           float steering_offset_deg) {
  if (!has_last_steer_angle_) {
    // host 为 raw，内部限速用几何角（与 desired / 出口加 offset 前一致）
    last_steer_angle_deg_ = host.steer_angle_deg - steering_offset_deg;
    has_last_steer_angle_ = true;
  }
  if (dt_s <= 1e-6f) return desired_angle;

  float max_steer_rate = static_cast<float>(config_.kaes_max_steer_rate_dps());
  // if (FLAGS_aes_enable_mass_config) {
  //   float vehicle_mass = static_cast<float>(pnc::TruckStateProvider::mass());
  //   if (vehicle_mass > 40000.0f) {        // 40t~49t 重载
  //     max_steer_rate = std::min(max_steer_rate, 320.0f);
  //   } else if (vehicle_mass > 25000.0f) { // 25t~40t 中载
  //     max_steer_rate = std::min(max_steer_rate, 350.0f);
  //   } else if (vehicle_mass > 15000.0f) { // 15t~25t 轻载
  //     max_steer_rate = std::min(max_steer_rate, 380.0f);
  //   } 
  //   AINFO << "eAES MotionControl: KPID: max_steer_rate=" << max_steer_rate;
  // }
  float max_delta = max_steer_rate * dt_s;
  float delta = desired_angle - last_steer_angle_deg_;
  if (delta > max_delta) {
    return last_steer_angle_deg_ + max_delta;
  } else if (delta < -max_delta) {
    return last_steer_angle_deg_ - max_delta;
  }
  return desired_angle;
}

float PIDSteerControl::ApplySpeedBasedLimit(float desired_angle,
                                            float speed_mps) {
  float speed_kph = speed_mps * 3.6f;
  const auto& x_vals = config_.kaes_speed_steer_limit_x();
  const auto& y_vals = config_.kaes_speed_steer_limit_y();
  std::vector<float> x_float(x_vals.begin(), x_vals.end());
  std::vector<float> y_float(y_vals.begin(), y_vals.end());
  int table_size = static_cast<int>(x_float.size());
  float max_angle = math_utils_.LinearInterpolation(speed_kph, x_float.data(), y_float.data(), table_size);
  if (max_angle <= 0.0f) max_angle = 250.0f;  // fallback
  return std::max(-max_angle, std::min(desired_angle, max_angle));
}

float PIDSteerControl::ApplyLateralAccelLimit(float desired_angle,
                                              float speed_mps,
                                              float wheelbase) {
  if (speed_mps < static_cast<float>(config_.kaes_min_vehicle_speed_mps()) || fabsf(desired_angle) < 1e-3f) {
    return desired_angle;
  }
  float front_wheel_angle =
      desired_angle / static_cast<float>(config_.kaes_steering_ratio()) * DEG_TO_RAD_F;

  float ay_estimate =
      speed_mps * speed_mps * tanf(front_wheel_angle) / wheelbase;

  // Dynamically adjust max lateral acceleration based on vehicle mass
  float max_lat_accel = static_cast<float>(config_.kaes_max_lateral_accel_mps2());
  // if (FLAGS_aes_enable_mass_config) {
  //   float vehicle_mass = static_cast<float>(pnc::TruckStateProvider::mass());
  //   if (vehicle_mass > 40000.0f) {        // 40t~49t 重载
  //     max_lat_accel = std::min(max_lat_accel, 2.6f);
  //   } else if (vehicle_mass > 25000.0f) { // 25t~40t 中载
  //     max_lat_accel = std::min(max_lat_accel, 2.8f);
  //   } else if (vehicle_mass > 15000.0f) { // 15t~25t 轻载
  //     max_lat_accel = std::min(max_lat_accel, 3.0f);
  //   } 
  //   AINFO << "eAES MotionControl: KPID: vehicle_mass=" << vehicle_mass
  //          << " , max_lat_accel=" << max_lat_accel;
  // }

  if (fabsf(ay_estimate) <= max_lat_accel) {
    return desired_angle;
  }
  float ratio = max_lat_accel / fabsf(ay_estimate);
  float limited_angle = desired_angle * ratio;
  AINFO << "Lateral accel limit: ay_est=" << ay_estimate << ", ratio=" << ratio
        << ", angle reduced to " << limited_angle;
  return limited_angle;
}

}  // namespace safety
}  // namespace deepway