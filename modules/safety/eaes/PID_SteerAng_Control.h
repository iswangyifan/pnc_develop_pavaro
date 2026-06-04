/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

// PID_SteerAng_Control.h
#ifndef SAFETY_EAES_PID_STEERANG_CONTROL_H
#define SAFETY_EAES_PID_STEERANG_CONTROL_H

#include "eaes/AES_Context.h"
#include "eaes/BusDefines.h"
#include "eaes/Tools.h"

namespace deepway {
namespace safety {

struct PIDSteerParams {
  float kp_y = 0.5f;  
  float max_desired_heading_rad = 0.4f;  
  float kp_psi = 1.2f; 
  float kd_psi = 0.3f; 
  bool enable_ff = true; 
  float steering_ratio = 24.85f; 
  float max_steer_angle_deg = 300.0f; 
  float min_vehicle_speed_mps = 0.5f; 
  float max_desired_yaw_rate_rps = 0.6f; 
  float max_steer_rate_dps = 300.0f; 
  float max_lateral_accel_mps2 = 3.0f;
  float speed_steer_limit_x[6] = {0.0f, 30.0f, 60.0f, 90.0f, 120.0f, 150.0f};
  float speed_steer_limit_y[6] = {450.0f, 375.0f, 270.0f,
                                  180.0f, 120.0f, 90.0f};
  int speed_steer_limit_size = 6;
  float output_filter_tau_s = 0.05f; 
};

class PIDSteerControl {
 public:
  PIDSteerControl() = default;
  ~PIDSteerControl() = default;

  void Reset();

  void SetParams(const PIDSteerParams& params);

  float ComputeWithConstraints(const HostContext& host, float lat_error_m,
                               float heading_error_rad,
                               float actual_heading_rad,
                               float desired_lat_rate_mps,
                               float desired_hdg,
                               float desired_curvature, float task_period_s);

 private:
  float ApplySteerRateLimit(float desired_angle, const HostContext& host,
                            float dt_s);
  float ApplySpeedBasedLimit(float desired_angle, float speed_mps);
  float ApplyLateralAccelLimit(float desired_angle, float speed_mps,
                               float wheelbase);

  PIDSteerParams params_; 
  float desired_heading_rad_ = 0.0f; 
  float last_heading_error_rad_ = 0.0f; 
  bool has_last_heading_error_ =
      false; 
  float last_steer_angle_deg_ = 0.0f;
  bool has_last_steer_angle_ = false;
  float last_filtered_angle_deg_ = 0.0f;
  bool has_last_filtered_angle_ = false;

  MathUtils math_utils_; 
};

}  // namespace safety
}  // namespace deepway

#endif  // SAFETY_EAES_PID_STEERANG_CONTROL_H