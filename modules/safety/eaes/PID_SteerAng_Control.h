/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

// PID_SteerAng_Control.h
#ifndef SAFETY_EAES_PID_STEERANG_CONTROL_H
#define SAFETY_EAES_PID_STEERANG_CONTROL_H

#include "eaes/AES_Context.h"
#include "safety_config.pb.h"
#include "eaes/Tools.h"

namespace deepway {
namespace safety {

class PIDSteerControl {
 public:
  PIDSteerControl() = default;
  ~PIDSteerControl() = default;

  void Init(const SafetyConfig& config);

  void Reset();

  float ComputeWithConstraints(const PlanningOutput& plan,const HostContext& host, float lat_error_m,
                               float heading_err_rad, float ego_heading_rad, bool lat_clamped,
                               float desired_lat_rate_mps, float desired_curvature, float task_period_s,
                               float steering_offset_deg, float active_timer_s,
                               float transition_time_s);

 private:
  float ApplySteerRateLimit(float desired_angle, const HostContext& host,
                            float dt_s, float steering_offset_deg);
  float ApplySpeedBasedLimit(float desired_angle, float speed_mps);
  float ApplyLateralAccelLimit(float desired_angle, float speed_mps,
                               float wheelbase);

  SafetyConfig config_;
  MathUtils math_utils_; 
  float last_heading_error_rad_ = 0.0f;
  bool has_last_heading_error_ = false;
  float last_filtered_heading_dot_ = 0.0f;
  bool has_last_filtered_heading_dot_ = false;
  float last_steer_angle_deg_ = 0.0f;
  bool has_last_steer_angle_ = false;
  float last_filtered_angle_deg_ = 0.0f;
  bool has_last_filtered_angle_ = false;
  bool dot_tf_hold_latched_ = false;  // 后段大滤波已锁存，不再回到 kaes_dot_tf
};

}  // namespace safety
}  // namespace deepway

#endif  // SAFETY_EAES_PID_STEERANG_CONTROL_H