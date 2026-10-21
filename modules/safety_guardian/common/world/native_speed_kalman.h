/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#ifndef SAFETY_GUARDIAN_COMMON_WORLD_NATIVE_SPEED_KALMAN_H_
#define SAFETY_GUARDIAN_COMMON_WORLD_NATIVE_SPEED_KALMAN_H_

#include <string>

namespace deepway {
namespace safety_guardian {

struct NativeSpeedKalmanOptions {
  double jerk_std_mps3 = 3.0;
  double measurement_std_mps = 0.3;
  double initial_accel_std_mps2 = 4.0;
  double accel_limit_mps2 = 8.0;
  double min_dt_sec = 0.001;
  double max_gap_sec = 0.5;
  double innovation_gate_sigma = 6.0;
  double innovation_gate_mps = 3.0;
  // Inflate measurement variance for an isolated large residual. Three successive
  // residuals in the same direction restore normal gain for a real maneuver.
  double innovation_soft_gate_sigma = 2.0;
};

// Internal validity and sampling metadata are not serialized as diagnostics.
struct NativeSpeedKalmanResult {
  bool valid = false;
  bool new_sample = false;
  std::string status = "unavailable";
  double accel_mps2 = 0.0;
};

struct NativeSpeedKalmanState {
  bool initialized = false;
  double timestamp_sec = 0.0;
  double last_accepted_sec = 0.0;
  double speed = 0.0;
  double accel = 0.0;
  double p_vv = 0.0;
  double p_va = 0.0;
  double p_aa = 0.0;
  int innovation_streak = 0;
  NativeSpeedKalmanResult last_result;
};

bool ValidateNativeSpeedKalmanOptions(const NativeSpeedKalmanOptions& options);
NativeSpeedKalmanResult UpdateNativeSpeedKalman(
    double native_vx, double native_vy, double measurement_time_sec,
    const NativeSpeedKalmanOptions& options, NativeSpeedKalmanState* state);

}  // namespace safety_guardian
}  // namespace deepway
#endif
