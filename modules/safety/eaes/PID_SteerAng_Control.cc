/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

// PID_SteerAng_Control.cc
#include "PID_SteerAng_Control.h"

#include <algorithm>
#include <cmath>

#include "common/logger.h"

namespace deepway {
namespace safety {

void PIDSteerControl::Reset() {
  desired_heading_rad_ = 0.0f;
  last_heading_error_rad_ = 0.0f;
  has_last_heading_error_ = false;
  last_steer_angle_deg_ = 0.0f;
  has_last_steer_angle_ = false;
  last_filtered_angle_deg_ = 0.0f;
  has_last_filtered_angle_ = false;
}

void PIDSteerControl::SetParams(const CalibrationParams& cal) {
  params_.kp_y = cal.kp_y;
  params_.max_desired_heading_rad = cal.max_desired_heading_rad;  
  params_.kp_psi = cal.kp_psi; 
  params_.kd_psi = cal.kd_psi; 
  params_.enable_ff = cal.enable_ff; 
  params_.steering_ratio = cal.steering_ratio; 
  params_.max_steer_angle_deg = cal.max_steer_angle_deg; 
  params_.min_vehicle_speed_mps = cal.min_vehicle_speed_mps; 
  params_.max_desired_yaw_rate_rps = cal.max_desired_yaw_rate_rps; 
  params_.max_steer_rate_dps = cal.max_steer_rate_dps; 
  params_.max_lateral_accel_mps2 = cal.max_lateral_accel_mps2;
  params_.speed_steer_limit_x[6] = cal.speed_steer_limit_x[6];
  params_.speed_steer_limit_y[6] = cal.speed_steer_limit_y[6];
  params_.speed_steer_limit_size = cal.speed_steer_limit_size;
  params_.output_filter_tau_s = cal.output_filter_tau_s; 
}

float PIDSteerControl::ComputeWithConstraints(
    const HostContext& host, float lat_error_m,
    float heading_err_rad, float desired_lat_rate_mps,
    float desired_curvature, float task_period_s) {
  (void)desired_lat_rate_mps;
  float v = std::max(host.speed_mps, params_.min_vehicle_speed_mps);

  // 横向位置误差 → 期望航向修正量（左正，右负）
  float heading_correction = params_.kp_y * lat_error_m;
  heading_correction = std::max(-params_.max_desired_heading_rad,
               std::min(heading_correction, params_.max_desired_heading_rad));
  AINFO << "eAES MotionControl: PID Constrained: heading_correction=" << heading_correction * RAD_TO_DEG_F;
  // 最终的期望航向 = 路径航向误差 + 横向修正
  float total_heading_error = heading_err_rad + heading_correction;
  total_heading_error = math_utils_.NormalizeAngle(total_heading_error);
  AINFO << "eAES MotionControl: PID Constrained: total_heading_error=" << total_heading_error * RAD_TO_DEG_F;

  float heading_error_dot = 0.0f;
  if (has_last_heading_error_ && task_period_s > 1e-6f) {
    heading_error_dot =
        (total_heading_error - last_heading_error_rad_) / task_period_s;
  }
  last_heading_error_rad_ = total_heading_error;
  has_last_heading_error_ = true;
  AINFO << "eAES MotionControl: PID Constrained: heading_error_dot=" << heading_error_dot * RAD_TO_DEG_F;

  float desired_yaw_rate = params_.kp_psi * total_heading_error + params_.kd_psi * heading_error_dot;
  desired_yaw_rate = std::max(-params_.max_desired_yaw_rate_rps,
               std::min(desired_yaw_rate, params_.max_desired_yaw_rate_rps));

  float front_wheel_angle_fb = desired_yaw_rate * host.wheelbase_m / v;
  float front_wheel_angle_ff = 0.0f;
  if (params_.enable_ff) {
    front_wheel_angle_ff = atan2f(host.wheelbase_m * desired_curvature, 1.0f);
  }
  float front_wheel_angle_total = front_wheel_angle_ff + front_wheel_angle_fb;
  AINFO << "eAES MotionControl: PID Constrained: front_wheel_angle_total=" << front_wheel_angle_total * RAD_TO_DEG_F
        << ", front_wheel_angle_ff=" << front_wheel_angle_ff * RAD_TO_DEG_F
        << ", front_wheel_angle_fb=" << front_wheel_angle_fb * RAD_TO_DEG_F
        << ", desired_yaw_rate=" << desired_yaw_rate
        << ", desired_curvature=" << desired_curvature;


  float raw_steer_angle = front_wheel_angle_total * RAD_TO_DEG_F * params_.steering_ratio;
  float angle_SteerRate_limited =
      ApplySteerRateLimit(raw_steer_angle, host, task_period_s);
  float angle_SpeedBased_limited =
      ApplySpeedBasedLimit(angle_SteerRate_limited, host.speed_mps);
  float angle_LateralAccel_limited = ApplyLateralAccelLimit(
      angle_SpeedBased_limited, host.speed_mps, host.wheelbase_m);
  float limited_angle = std::max(
      -params_.max_steer_angle_deg,
      std::min(angle_LateralAccel_limited, params_.max_steer_angle_deg));

  last_steer_angle_deg_ = limited_angle;
  has_last_steer_angle_ = true;

  if (!has_last_filtered_angle_) {
    last_filtered_angle_deg_ = limited_angle;
    has_last_filtered_angle_ = true;
  } else {
    math_utils_.LowPassFilter(limited_angle, last_filtered_angle_deg_,
                              params_.output_filter_tau_s, task_period_s);
  }

  AINFO << "eAES MotionControl: PID Constrained: raw=" << raw_steer_angle
        << ", SteerRate_limited=" << angle_SteerRate_limited
        << ", SpeedBased_limited=" << angle_SpeedBased_limited
        << ", LateralAccel_limited=" << angle_LateralAccel_limited
        << ", filtered_angle=" << last_filtered_angle_deg_;

  return last_filtered_angle_deg_;
}

float PIDSteerControl::ApplySteerRateLimit(float desired_angle,
                                           const HostContext& host,
                                           float dt_s) {
  if (!has_last_steer_angle_) {
    last_steer_angle_deg_ = host.steer_angle_deg;
    has_last_steer_angle_ = true;
  }
  if (dt_s <= 1e-6f) return desired_angle;
  float max_delta = params_.max_steer_rate_dps * dt_s;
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
  float max_angle = math_utils_.LinearInterpolation(
      speed_kph, params_.speed_steer_limit_x, params_.speed_steer_limit_y,
      params_.speed_steer_limit_size);
  if (max_angle <= 0.0f) max_angle = params_.max_steer_angle_deg;  // fallback
  return std::max(-max_angle, std::min(desired_angle, max_angle));
}

float PIDSteerControl::ApplyLateralAccelLimit(float desired_angle,
                                              float speed_mps,
                                              float wheelbase) {
  if (speed_mps < params_.min_vehicle_speed_mps || fabsf(desired_angle) < 1e-3f) {
    return desired_angle;
  }
  float front_wheel_angle =
      desired_angle / params_.steering_ratio * DEG_TO_RAD_F;
  float ay_estimate =
      speed_mps * speed_mps * tanf(front_wheel_angle) / wheelbase;
  if (fabsf(ay_estimate) <= params_.max_lateral_accel_mps2) {
    return desired_angle;
  }
  float ratio = params_.max_lateral_accel_mps2 / fabsf(ay_estimate);
  float limited_angle = desired_angle * ratio;
  AINFO << "Lateral accel limit: ay_est=" << ay_estimate << ", ratio=" << ratio
        << ", angle reduced to " << limited_angle;
  return limited_angle;
}

}  // namespace safety
}  // namespace deepway